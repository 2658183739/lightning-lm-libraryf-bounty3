"""Audit raw odometry against an independent scan alignment and the internal IMU trace.

A small disagreement with the IMU trace alone is insufficient evidence of correctness.
Do not treat either comparison as ground truth.
"""
import argparse
import csv
import gzip
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from segment_check import witness_at


def load(path, prefix):
    with gzip.open(path, "rt", errors="replace") as f:
        trace = np.array([[float(x) for x in line.split(prefix)[1].split()] for line in f if prefix in line])
    if len(trace) < 2 or not np.isfinite(trace).all() or np.any(np.diff(trace[:, 0]) <= 0):
        raise ValueError(f"bad {prefix} trace {path}")
    return trace


def stats(tag, path, clean, folds):
    g = load(path, "Odometry sample ")
    h = load(path, "Gravity odometry ")
    up = h[0, 9:12]
    if abs(np.linalg.norm(up)-1.) > .001:
        raise ValueError("invalid initial vertical")
    t = g[-1, 0]
    j = np.searchsorted(g[:, 0], h[:, 0])
    if j.max() >= len(g) or np.max(abs(g[j, 0]-h[:, 0])) > .0002:
        raise ValueError("raw and gravity samples do not agree on timestamps")
    diff = (g[j, 1:4]-g[j[0], 1:4]) @ up - (h[:, 3]-h[0, 3])
    row = dict(trial=tag, case=path.name[:-5], raw=len(g), published=len(h),
               last_s=t, raw_dz_m=g[-1, 3]-g[0, 3], gravity_dz_m=h[-1, 3]-h[0, 3],
               raw_minus_gravity_m=diff[-1], peak_m=np.max(abs(diff)), rms_m=np.sqrt(np.mean(diff**2)),
               peak_s=h[np.argmax(abs(diff)), 0]-g[0, 0])
    for k, fold in enumerate(folds):
        delta = g[-1, 1:4]-witness_at(clean, t, fold)
        motion = Rotation.from_quat(clean[-2:, 4:8])
        goal = Rotation.from_quat(fold[8:12])*motion[-1].inv()*Slerp(clean[-2:, 0], motion)(t)
        row[f"xy{k}_m"] = np.linalg.norm(delta[:2])
        row[f"z{k}_m"] = delta[2]
        row[f"angle{k}_deg"] = np.degrees((Rotation.from_quat(g[-1, 4:8])*goal.inv()).magnitude())
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("clean", type=Path)
    ap.add_argument("witness", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("trials", nargs="+", help="name=clean-folder[,loss-folder]")
    ap.add_argument("--stress", nargs="+", default=[], metavar="name=folder",
                    help="three-scenario ablations only (clean, drop6, imu6)")
    args = ap.parse_args()
    clean = load(args.clean, "Odometry sample ")
    folds = np.loadtxt(args.witness, delimiter=",", skiprows=1, ndmin=2)
    if len(folds) != 2 or not np.isfinite(folds).all():
        raise ValueError("check endpoint witnesses")
    rows = []
    full = ("clean", "drop2", "drop6", "imu2", "imu6", "lidar2", "lidar6")
    groups = [(x, full) for x in args.trials]
    groups += [(x, ("clean", "drop6", "imu6")) for x in args.stress]
    if len({x.split("=", 1)[0] for x, _ in groups}) != len(groups):
        raise ValueError("duplicate trial tag")
    for trial, cases in groups:
        tag, paths = trial.split("=", 1)
        dirs = paths.split(",")
        for case in cases:
            path = Path(dirs[0] if case == "clean" else dirs[-1])/f"{case}-0.gz"
            rows.append(stats(tag, path, clean, folds))
    with args.output.open("w", newline="") as f:
        out = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
        out.writeheader()
        out.writerows(rows)


if __name__ == "__main__":
    main()
