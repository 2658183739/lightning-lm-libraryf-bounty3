"""Separate raw end pose, exported endpoint and continuous-run comparison.

The two local registrations share a recording and a heading initialization.
They are corroborating checks, not a trajectory label or a live pose prior.
"""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from panels import logs, validate_inputs
from segment_check import witness_at


def evaluate(roots, folds):
    unmasked = [logs(root / "gate", "clean") for root in roots]
    validate_inputs(*unmasked)
    clean = unmasked[0][1]
    if not np.array_equal(clean, unmasked[1][1]):
        raise ValueError("unmasked raw trajectories differ")
    motion = Rotation.from_quat(clean[-2:, 4:8])
    timeline = Slerp(clean[-2:, 0], motion)
    keys = sorted(f.stem.split("-")[0] for f in (roots[0]/"long").glob("loss*-*.json"))
    if len(keys) != 10 or len(set(keys)) != 10:
        raise ValueError("expected ten gaps")
    for key in ["clean", *keys]:
        cases = unmasked if key == "clean" else [logs(root/"long", key) for root in roots]
        validate_inputs(*cases)
        for version, (meta, raw, published, saved, _) in zip(("v180", "v181"), cases):
            t = raw[-1, 0]
            if not (np.isfinite(raw[-1]).all() and abs(np.linalg.norm(raw[-1, 4:8])-1) < 1e-5):
                raise ValueError("bad raw pose")
            if abs(t - published[-1, 0]) > .0002:
                raise ValueError("raw and published end on different frames")
            for fold in folds:
                xyz = witness_at(clean, t, fold)
                rot = Rotation.from_quat(fold[8:12]) * motion[-1].inv() * timeline(t)
                actual = Rotation.from_quat(raw[-1, 4:8])
                h, k = [r.as_matrix()[:, 0] for r in (actual, rot)]
                if min(np.linalg.norm(h[:2]), np.linalg.norm(k[:2])) < .1:
                    raise ValueError("undefined yaw")
                yaw = np.arctan2(h[1]*k[0] - h[0]*k[1], h[:2] @ k[:2])
                d = raw[-1, 1:4] - xyz
                row = dict(test=key, version=version, sequence=meta["sequence"],
                           fold=int(fold[0]), exported=int(meta["exported"]),
                           terminal_offset_s=t-clean[-1, 0], raw_xy_m=np.linalg.norm(d[:2]),
                           raw_z_m=d[2], raw_norm_m=np.linalg.norm(d), raw_yaw_deg=np.degrees(yaw),
                           raw_angle_deg=np.degrees((rot.inv()*actual).magnitude()),
                           saved_offset_s="", saved_norm_m="")
                if saved is not None:
                    ts = saved[-1, 0]
                    s = saved[-1, 1:4] - witness_at(clean, ts, fold)
                    row.update(saved_offset_s=ts-clean[-1, 0], saved_norm_m=np.linalg.norm(s))
                yield {k: round(float(v), 7) if isinstance(v, (np.floating, float)) else v
                       for k, v in row.items()}


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("run with checks enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("previous", "candidate", "witness", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    folds = np.loadtxt(args.witness, delimiter=",", skiprows=1, ndmin=2)
    if (folds.shape != (2, 18) or not np.isfinite(folds).all() or list(folds[:, 0]) != [0, 1]
            or not (folds[:, -1] > folds[:, -3:-1].max(axis=1)).all()):
        raise ValueError("expected two finite, corroborating registrations")
    rows = list(evaluate([args.previous, args.candidate], folds))
    with args.output.open("x", newline="") as f:
        writer = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
