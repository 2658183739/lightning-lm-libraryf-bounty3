"""Compare immutable diagnostic runs. No map, saved poses or on-robot inputs are modified."""
import argparse
import csv
import gzip
import json
from pathlib import Path

import numpy as np


def raw(folder, case):
    with gzip.open(folder / (case + "-0.gz"), "rt") as stream:
        poses = np.array([list(map(float, row.split()[2:10])) for row in stream
                          if row.startswith("Odometry sample ")])
    if (len(poses) < 2 or not np.isfinite(poses).all() or poses.shape[1] != 8 or
            np.any(np.diff(poses[:, 0]) <= 0) or np.any(np.linalg.norm(poses[:, 4:], axis=1) < 1e-8)):
        raise ValueError(f"Invalid odometry in {folder}/{case}")
    return poses


def match(x, y):
    j = np.searchsorted(y[:, 0], x[:, 0]).clip(1, len(y) - 1)
    j -= abs(y[j - 1, 0] - x[:, 0]) < abs(y[j, 0] - x[:, 0])
    i = np.where(abs(y[j, 0] - x[:, 0]) <= .0002)[0]
    if not len(i) or len(set(j[i])) != len(i):
        raise ValueError("Missing or duplicated odometry alignment")
    return i, j[i]


def rotation(poses):
    q = poses[:, 4:8]
    q = q / np.linalg.norm(q, axis=1)[:, None]
    x, y, z, w = q.T
    up = np.column_stack([2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)])
    yaw = np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return q, up, yaw


def differences(x, ref, late):
    q, up, yaw = rotation(x)
    qr, ur, yr = rotation(ref)
    tilt = np.rad2deg(2*np.arcsin(np.minimum(1., .5*np.linalg.norm(up-ur, axis=1))))
    # Axis-angle distance on SO(3), invariant to either quaternion changing sign.
    diff = np.minimum(np.linalg.norm(q-qr, axis=1), np.linalg.norm(q+qr, axis=1))
    angle = np.rad2deg(4*np.arcsin(np.minimum(1., .5*diff)))
    dy = np.rad2deg(abs(np.angle(np.exp(1j*(yaw-yr)))))
    z = x[:, 3] - ref[:, 3]
    return dict(tilt_mean=tilt.mean(), tilt_late=tilt[late].mean(), tilt_p99=np.percentile(tilt, 99),
                tilt_max=tilt.max(), yaw_late=dy[late].mean(), yaw_max=dy.max(),
                z_late=abs(z[late]).mean(), z_max=abs(z).max(), z_end=z[-1],
                so3_late=angle[late].mean(), so3_max=angle.max())


def compare(old, new):
    clean = raw(old / "gate", "clean")
    if not np.array_equal(clean, raw(new / "gate", "clean")):
        raise ValueError("No common full-input trajectory")
    rows = []
    for panel in ("gate", "shift", "extra", "fresh", "holdout", "unseen-rc"):
        base = old / ("unseen-m2" if panel == "unseen-rc" else panel)
        for p in sorted((new / panel).glob("imu6*-0.json")):
            case = p.name[:-7]
            m1, m2 = (json.loads(f.read_text()) for f in (base / p.name, p))
            for key in ("mask", "sequence", "lidar_inputs", "imu_inputs"):
                if m1[key] != m2[key]:
                    raise ValueError(f"{case} changed input {key}")
            a, b = raw(base, case), raw(p.parent, case)
            i, j = match(a, b)
            u, v = match(a[i], clean)
            a, b, ref = a[i[u]], b[j[u]], clean[v]
            late = (ref[:, 0] - clean[0, 0]) > 240.
            if not late.any() or np.any(abs(b[:, 0] - ref[:, 0]) > .0002):
                raise ValueError(f"{case} invalid shared window")
            row = dict(panel=panel, test=case, n=len(ref), n_late=int(late.sum()))
            for side, x in (("old", a), ("new", b)):
                row.update({side+"_"+k: round(w, 7) for k, w in differences(x, ref, late).items()})
            rows.append(row)
    if len(rows) != 21 or len({r["test"] for r in rows}) != 21:
        raise ValueError("Incomplete IMU test set")
    return rows


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("old", type=Path)
    cli.add_argument("new", type=Path)
    cli.add_argument("output", type=Path)
    args = cli.parse_args()
    records = compare(args.old, args.new)
    with args.output.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)
