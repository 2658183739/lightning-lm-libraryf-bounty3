"""Independent, matched-time private SLAM diagnostics. Use unfiltered log probes only."""
import argparse
import csv
import gzip
import json
from pathlib import Path

import numpy as np


def lines(path, prefix, start, end):
    with gzip.open(path, "rt") as stream:
        return np.asarray([s.split()[start:end] for s in stream if s.startswith(prefix)], float)


def paired(path, other):
    def meta(p):
        return json.loads(p.with_suffix(".json").read_text())
    a, b = meta(path), meta(other)
    for k in ("sequence", "mask", "config", "exe", "lidar_inputs", "imu_inputs", "omitted"):
        if a[k] != b[k]:
            raise ValueError(f"Unpaired {k} in {path}")
    return a["sequence"]


def distances(points):
    return np.linalg.norm(points, axis=1)


def measure(rows, target):
    # Never cross the end of a coordinate system. The caller splits both
    # tracks at either estimator's reset. All diagnostics have identical times.
    pos = rows[:, 3:6]
    origin = abs(distances(pos-pos[0]) - distances(target-target[0]))
    lookup = {int(n): k for k, n in enumerate(rows[:, 1])}
    if len(lookup) != len(rows):
        raise ValueError("duplicate track number")
    roll = []
    for n, k in lookup.items():
        if n-50 in lookup:
            j = lookup[n-50]
            roll.append(abs(np.linalg.norm(pos[k]-pos[j]) - np.linalg.norm(target[k]-target[j])))
    x = pos - pos.mean(0)
    y = target - target.mean(0)
    u, _, v = np.linalg.svd(x.T @ y)
    u[:, -1] *= np.sign(np.linalg.det(u @ v))
    rigid = distances(x @ u @ v-y)
    return origin, roll, rigid


def internal_distances(rows, target):
    """All within-segment chords, not just those that share the first point.

    The pair errors are correlated. Accumulate counts and squared errors
    without keeping a quadratic distance matrix or treating pairs as trials.
    """
    sums = np.zeros((2, 2))
    pos = rows[:, 3:6]
    for j in range(len(rows)-1):
        delta = distances(pos[j+1:] - pos[j]) - distances(target[j+1:] - target[j])
        cut = np.searchsorted(rows[j+1:, 0], rows[j, 0] + 30.)
        for bucket, errors in enumerate((delta[:cut], delta[cut:])):
            sums[bucket] += len(errors), errors @ errors
    return sums


def row(old, new, clean):
    key = old.name.split("-")[0]
    info = dict(test=key, sequence=paired(old, new))
    a, b = (lines(path, "RecoveryCheck local ", 2, 8).reshape(-1, 6) for path in (old, new))
    for label, track in [("old", a), ("new", b)]:
        info[label+"_points"] = len(track)
        info[label+"_grids"] = int(sum(track[:, 1] == 0))
        info[label+"_lib"] = json.loads((old if label == "old" else new).with_suffix(".json").read_text())["library"]
        if len(track) and (track[0, 1] != 0 or np.any(np.diff(track[:, 0]) <= 0)):
            raise ValueError("Probe timestamps or first track id invalid")
    t, ka, kb = np.intersect1d(a[:, 0], b[:, 0], return_indices=True)
    j = np.clip(np.searchsorted(clean[:, 0], t), 1, len(clean)-1)
    nearest = np.where(abs(t-clean[j-1, 0]) <= abs(t-clean[j, 0]), j-1, j)
    snap = abs(t-clean[nearest, 0]) <= .005
    valid = (snap
             | ((clean[j, 0]-clean[j-1, 0] <= .220) & (t >= clean[0, 0]) & (t <= clean[-1, 0])))
    t = np.where(snap, clean[nearest, 0], t)
    t, ka, kb = t[valid], ka[valid], kb[valid]
    ref = np.stack([np.interp(t, clean[:, 0], x) for x in clean[:, 1:4].T], axis=1)
    ids = lambda track, k: np.cumsum(track[:, 1] == 0)[k]
    cuts = np.flatnonzero((np.diff(ids(a, ka)) != 0) | (np.diff(ids(b, kb)) != 0)) + 1
    groups = [g for g in np.split(np.arange(len(t)), cuts) if len(g) >= 3]
    info["segments"] = len(groups)
    info["paired"] = sum(map(len, groups))
    for label, track in [("old", a[ka]), ("new", b[kb])]:
        results = [measure(track[g], ref[g]) for g in groups]
        totals = np.zeros((2, 2))
        for g in groups:
            totals += internal_distances(track[g], ref[g])
        for band, (num, sq) in zip(("under30", "from30"), totals):
            info[label+"_"+band+"_pairs"] = int(num)
            info[label+"_"+band+"_rmse"] = round(float(np.sqrt(sq/num)), 6) if num else ""
        origin, slide, rigid = (np.concatenate(xs) for xs in zip(*results)) if groups else ([], [], [])
        for name, metric in [
            ("origin_max", max(origin, default=None)),
            ("roll_count", len(slide)), ("roll_max", max(slide, default=None)),
            ("roll_p95", np.percentile(slide, 95) if len(slide) else None),
            ("shape_rmse", np.mean(np.square(rigid))**.5 if len(rigid) else None),
            ("shape_max", max(rigid, default=None))
        ]:
            info[label+"_"+name] = round(float(metric), 6) if metric is not None else ""
    return info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path, help="unmasked clean-0.gz")
    parser.add_argument("candidate", type=Path)
    parser.add_argument("csv", type=Path)
    parser.add_argument("baseline", type=Path, nargs="+")
    args = parser.parse_args()
    clean = lines(args.reference, "Odometry sample ", 2, 6)
    if not len(clean) or not np.all(np.diff(clean[:, 0]) > 0):
        raise ValueError("Expected a monotonic clean reference")
    results = []
    for p in sorted(args.candidate.glob("loss*-0.gz")):
        q, = [d/p.name for d in args.baseline if (d/p.name).is_file()]
        results.append(row(q, p, clean))
    if len(results) != 10:
        raise ValueError("Expected ten long-gap pairs")
    with args.csv.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(results[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(results)


if __name__ == "__main__":
    main()
