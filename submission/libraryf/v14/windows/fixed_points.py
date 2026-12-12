"""Freeze raw membership using first three reference trajectories (LibraryF)."""
import argparse
import json
from pathlib import Path
import numpy as np
from evaluate_common_cells import in_anchor_frame, quantiles
from evaluate_fixed_libraryf_regions import Bag, Trajectory


def median_cells(xyz):
    # xyz: reference and candidate versions, same return indices. The mean geometry only defines membership.
    mid = xyz[:3].mean(axis=0)
    if not len(mid):
        return {}
    xy = np.floor(mid[:, :2] / 0.5).astype(np.int64)
    order = np.lexsort((mid[:, 2], xy[:, 1], xy[:, 0]))
    xy, z = xy[order], mid[order, 2]
    bounds = np.r_[0, 1 + np.flatnonzero(np.any(np.diff(xy, axis=0), axis=1)), len(z)]
    start, end = bounds[:-1], bounds[1:]
    valid = end - start >= 3
    start, end = start[valid], end[valid]

    def q(f):
        a = start + f * (end - start - 1)
        l, h = np.floor(a).astype(int), np.ceil(a).astype(int)
        return z[l] + (z[h] - z[l]) * (a - l)

    valid = q(.90) - q(.10) <= .15
    return {tuple(xy[a]): np.median(xyz[:, order[a:b], 2], axis=1)
            for a, b in zip(start[valid], end[valid])}


def evaluate(bag, ts, pair):
    clouds = []
    for i in pair:
        xyz = np.stack([in_anchor_frame(t, i, pair[0], bag) for t in ts])
        zm = np.mean([t.world(bag.time[i], np.zeros((1, 3)))[0, 2] -
                      t.world(bag.time[pair[0]], np.zeros((1, 3)))[0, 2] for t in ts[:3]])
        height = xyz[:3, :, 2].mean(axis=0) - zm
        low = (height >= -2.0) & (height <= -.15) & (np.linalg.norm(bag.points(i), axis=1) <= 12.)
        clouds.append(dict(all=median_cells(xyz), low=median_cells(xyz[:, low])))
    out = {}
    for kind in ('all', 'low'):
        a, b = [c[kind] for c in clouds]
        keys = sorted(a.keys() & b.keys())
        if len(keys) >= 20:
            out[kind] = np.abs(np.array([a[k] - b[k] for k in keys]))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    for k in ('bag', 'control', 'candidate', 'output'):
        ap.add_argument(k, type=Path)
    args = ap.parse_args()
    ts = [Trajectory(r) for r in [args.control, args.candidate]]
    bag = Bag(args.bag)
    pairs = json.loads(Path(__file__).with_name('fixed-regions.json').read_text())['fixed_scan_pairs']['upper_curve']
    lookup = {int(v): i for i, v in enumerate(bag.ids)}
    indices = [tuple(lookup[r] for r in pair) for pair in pairs]
    original, seen = set(sum(indices, ())), set()
    result = {}
    for dt in (0., -1.5, -1., -.5, .5, 1., 1.5):
        stats = {kind: [] for kind in ['all', 'low']}
        for pair in indices:
            idx = tuple(int(bag.nearest(bag.time[i]+dt)) for i in pair) if dt else pair
            if idx in seen or (dt and original.intersection(idx)):
                continue
            if any(abs(bag.time[j] - bag.time[i] - dt) > .1 for i, j in zip(pair, idx)):
                continue
            if not all(t.covers(bag.time[i]) for t in ts for i in idx):
                continue
            seen.add(idx)
            for kind, vals in evaluate(bag, ts, idx).items():
                stats[kind].append(([int(bag.ids[i]) for i in idx], vals))

        def describe(v):
            return {k: quantiles(x.tolist()) for k, x in zip(['control', 'candidate'], v.T)}

        result[str(dt)] = {}
        for kind, rows in stats.items():
            pooled = describe(np.concatenate([v for _, v in rows])) if rows else {}
            details = [dict(rows=r, **describe(v)) for r, v in rows]
            improved = sum(p['candidate']['p90_m'] < p['control']['p90_m'] for p in details)
            result[str(dt)][kind] = dict(pooled=pooled, pairs=details, improved=improved, used=len(rows))
            print(dt, kind, improved, len(rows), [(x['cells'], round(100*x['p90_m'], 4)) for x in pooled.values()])
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()
