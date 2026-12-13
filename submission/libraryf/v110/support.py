"""Evaluate both directions of the frozen 100 LibraryF scan pairs."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluate_fixed_libraryf_regions import Bag, Trajectory


def in_range(points):
    distance = np.linalg.norm(points, axis=1)
    return points[(distance >= 2) & (distance <= 25)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ['bag', 'reference', 'candidate', 'output']:
        parser.add_argument(arg, type=Path)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    pairs = json.loads(Path(__file__).with_name('pairs.json').read_text())
    if len(pairs) != 100 or len({tuple(pair['rowids']) for pair in pairs}) != 100:
        raise ValueError('expected 100 different scan pairs')
    bag = Bag(args.bag)
    lookup = {int(v): i for i, v in enumerate(bag.ids)}
    trajs = {tag: Trajectory(getattr(args, tag)) for tag in ['reference', 'candidate']}
    thresholds = [.10, .25, .50]
    rows = []
    for pair in pairs:
        ids = [lookup[k] for k in pair['rowids']]
        points = [in_range(bag.points(i)) for i in ids]
        if any(len(p) == 0 for p in points):
            raise ValueError(f'no in-range returns for {pair}')
        trees = [cKDTree(p) for p in points]
        support = {}
        for tag, tr in trajs.items():
            rates = []
            for a, b in [(0, 1), (1, 0)]:
                ta, tb = bag.time[ids[a]], bag.time[ids[b]]
                delta = tr.world(ta, points[a]) - tr.world(tb, np.zeros((1, 3)))
                query = tr.rotation(tb).inv().apply(delta)
                dist = trees[b].query(query, distance_upper_bound=.501)[0]
                rates.append([float(np.mean(dist < h)) for h in thresholds])
            support[tag] = np.mean(rates, axis=0).tolist()
        rows.append(dict(**pair, n=list(map(len, points)), support=support))
    summary = {}
    for tag in trajs:
        x = np.array([r['support'][tag] for r in rows])
        summary[tag] = dict(median=np.median(x, axis=0).tolist(), mean=x.mean(axis=0).tolist())
    result = dict(pairs=rows, thresholds_m=thresholds, summary=summary)
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
