"""Private submap orientation drift relative to continuous LIO, without crossing resets."""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from tracks import lines, paired


def align(reference, stamps):
    t = reference[:, 0]
    if not np.all(np.diff(t) > 0) or not np.isfinite(reference).all():
        raise ValueError("invalid reference clock or pose")
    j = np.clip(t.searchsorted(stamps), 1, len(t)-1)
    near = np.where(abs(stamps - t[j-1]) <= abs(stamps - t[j]), j-1, j)
    exact = abs(t[near]-stamps) <= .005
    valid = exact | ((t[j]-t[j-1] <= .220) & (stamps >= t[0]) & (stamps <= t[-1]))
    if not valid.any():
        raise ValueError("no clean reference within timing limits")
    at = np.where(exact, t[near], stamps)[valid]
    return valid, Slerp(t, Rotation.from_quat(reference[:, 4:8]))(at)


def heading(rot):
    forward = rot.as_matrix()[:, :, 0]
    if (np.linalg.norm(forward[:, :2], axis=1) < .1).any():
        raise ValueError("heading undefined for near-vertical forward vector")
    return np.arctan2(forward[:, 1], forward[:, 0])


def errors(query, reference):
    # One orientation at the beginning only. No end correction or trajectory fit.
    corrected = reference[0] * query[0].inv() * query
    delta = heading(corrected) - heading(reference)
    return np.rad2deg(np.arctan2(np.sin(delta), np.cos(delta)))


def measure(old, new, clean):
    seq = paired(old, new)
    q = lines(new, "RecoveryTurn ", 1, 7).reshape(-1, 6)
    a, b = (lines(p, "RecoveryCheck local ", 2, 8).reshape(-1, 6) for p in (old, new))
    if not len(q) and not len(b):
        # Fast consensus can skip private tracking. There is no yaw measurement.
        yield dict(test=new.name.split('-')[0], sequence=seq,
                   xyz_and_ticks_equal=int(np.array_equal(a, b)), segment=0,
                   samples=0, matched=0, duration_s="", yaw_rms_deg="",
                   yaw_peak_deg="", yaw_end_deg="", yaw_step50_peak_deg="")
        return
    if (not np.array_equal(b[:, :2], q[:, :2]) or not np.isfinite(q).all() or
            not len(q) or q[0, 1] != 0 or (np.diff(q[:, 0]) <= 0).any() or
            not np.allclose(np.linalg.norm(q[:, 2:], axis=1), 1, atol=1e-6, rtol=0)):
        raise ValueError(f"invalid orientation probe in {new}")
    segments = np.cumsum(q[:, 1] == 0)
    ok, truth = align(clean, q[:, 0])
    measured = Rotation.from_quat(q[ok, 2:])
    for index in np.unique(segments):
        group = np.flatnonzero(segments[ok] == index)
        samples = int((segments == index).sum())
        row = dict(test=new.name.split('-')[0], sequence=seq,
                   xyz_and_ticks_equal=int(np.array_equal(a, b)),
                   segment=int(index), samples=samples, matched=len(group),
                   duration_s="", yaw_rms_deg="", yaw_peak_deg="", yaw_end_deg="", yaw_step50_peak_deg="")
        if len(group) >= 3:
            valid = q[ok][group]
            yaw = errors(measured[group], truth[group])
            at = {n: y for n, y in zip(valid[:, 1], yaw)}
            if len(at) != len(yaw):
                raise ValueError("duplicate local frame id")
            step = [abs((y - at[n-50]+180) % 360 - 180) for n, y in at.items() if n-50 in at]
            row.update(duration_s=round(valid[-1, 0]-valid[0, 0], 6),
                       yaw_rms_deg=round(np.mean(yaw**2)**.5, 6),
                       yaw_peak_deg=round(np.max(abs(yaw)), 6),
                       yaw_end_deg=round(yaw[-1], 6),
                       yaw_step50_peak_deg=round(max(step), 6) if step else "")
        yield row


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for key in ("reference", "old", "new", "out"):
        cli.add_argument(key, type=Path)
    args = cli.parse_args()
    clean = lines(args.reference, "Odometry sample ", 2, 10)
    files = sorted(args.new.glob("loss*-0.gz"))
    if len(files) != 10:
        raise ValueError("expect ten paired long outages")
    rows = [row for f in files for row in measure(args.old/f.name, f, clean)]
    with args.out.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
