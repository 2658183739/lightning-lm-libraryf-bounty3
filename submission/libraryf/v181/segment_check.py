"""Diagnose saved-map shape within each observed interval, without bridging an outage."""
import argparse
import csv
from pathlib import Path

import numpy as np

from scipy.spatial.transform import Rotation

from panels import logs, saved


def aligned(trace, target):
    t = trace[:, 0]
    s = target[:, 0]
    if not (np.all(np.diff(t) > 0) and np.all(np.diff(s) > 0)):
        raise ValueError("nonmonotone trace")
    j = np.searchsorted(s, t).clip(1, len(s)-1)
    k = np.where(abs(s[j]-t) < abs(s[j-1]-t), j, j-1)
    exact = abs(s[k]-t) <= .0002
    valid = exact | ((t >= s[0]) & (t <= s[-1]) & (s[j] - s[j-1] <= .220))
    ref = np.stack([np.interp(t, s, a) for a in target.T[1:4]], axis=1)
    ref[exact] = target[k[exact], 1:4]
    return valid, ref


def shape(a, b):
    x = a-a.mean(axis=0)
    y = b-b.mean(axis=0)
    u, _, v = np.linalg.svd(x.T @ y)
    u[:, -1] *= np.sign(np.linalg.det(u @ v))
    residual = np.linalg.norm(x @ (u @ v) - y, axis=1)
    return np.mean(residual ** 2) ** .5, residual.max()


def chords(t, a, b, window):
    j = np.searchsorted(t, t + window)
    i = np.flatnonzero(j < len(t))
    i = i[t[j[i]] - t[i] <= window + .22]
    if not len(i):
        return 0, ""
    def lengths(p):
        return np.linalg.norm(p[j[i]]-p[i], axis=1)
    return len(i), abs(lengths(a)-lengths(b)).max()


def witness_at(poses, stamp, fold):
    """Transport the LiDAR fit through at most one clean scan, in its own orientation."""
    if abs(poses[-1, 0]-fold[1]) > .0002 or not poses[-2, 0] <= stamp <= poses[-1, 0]:
        raise ValueError("endpoint is outside the common final scan")
    if poses[-1, 0] - poses[-2, 0] > .220:
        raise ValueError("missing terminal motion")
    delta = np.array([np.interp(stamp, poses[-2:, 0], a) - a[-1] for a in poses[-2:, 1:4].T])
    axis = Rotation.from_quat(fold[8:12]) * Rotation.from_quat(poses[-1, 4:8]).inv()
    return fold[5:8] + axis.apply(delta)


def measure(root, version, key, witness):
    _, raw, _, trace, lines = logs(root / "long", key)
    if trace is None:
        return
    _, clean_pose, _, clean, _ = logs(root / "gate", "clean")
    hold, trigger, span = next(l.split()[2:5] for l in lines if l.startswith("History hold "))
    if trigger != "gap" or float(span) <= 20:
        raise ValueError(key)
    post = trace[:, 0] >= float(hold) - .0002
    if np.any((~post) & (trace[:, 0] > float(hold) - float(span) + .005)):
        raise ValueError("trace extends into gap")
    for name, part in [("before", trace[~post]), ("after", trace[post])]:
        if len(part) < 3:
            raise ValueError("not enough frames in " + name)
        row = dict(version=version, test=key, segment=name, frames=len(part),
                   duration_s=part[-1, 0]-part[0, 0], max_step_s=np.diff(part[:, 0]).max())
        for label, target in [("clean", clean), ("own_front", raw)]:
            ok, y = aligned(part, target)
            x, y = part[ok, 1:4], y[ok]
            if len(x) < 3:
                raise ValueError("not enough matches")
            distances = np.linalg.norm(x-y, axis=1)
            rmse, peak = shape(x, y)
            row.update({label+"_n":len(x), label+"_peak_m":distances.max(),
                        label+"_end_m":distances[-1], label+"_shape_rmse_m":rmse,
                        label+"_shape_max_m":peak})
            for sec in (1, 5, 30):
                count, delta = chords(part[ok, 0], x, y, sec)
                prefix = f"{label}_chord{sec}"
                row[prefix+"_n"], row[prefix+"_max_m"] = count, delta
        for fold, p in enumerate(witness):
            if name == "after":
                row["terminal_offset_s"] = part[-1, 0] - p[1]
                goal = witness_at(clean_pose, part[-1, 0], p)
                row[f"endpoint{fold}_m"] = np.linalg.norm(part[-1, 1:4] - goal)
        yield row


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    for argument in ("before", "after", "witness", "output"):
        ap.add_argument(argument, type=Path)
    args = ap.parse_args()
    ends = np.loadtxt(args.witness, skiprows=1, delimiter=",", ndmin=2)
    if len(ends) != 2 or not np.isfinite(ends).all():
        raise ValueError("check endpoint witnesses")
    rows = [row for base, version in [(args.before, "v180"), (args.after, "v181")]
            for key in sorted(q.stem.split("-")[0] for q in (base/"long").glob("loss*-*.json"))
            for row in measure(base, version, key, ends)]
    with args.output.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for r in rows for k in r)),
                                lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
