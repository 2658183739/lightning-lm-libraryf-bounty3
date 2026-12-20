"""Compare fixed raw revisit pairs on shared cells in the first scan's horizontal frame."""

import argparse
import json
from pathlib import Path

import numpy as np

from evaluate_fixed_libraryf_regions import Bag, Trajectory, flat_cells


def in_anchor_frame(trajectory, index, anchor, bag):
    stamp = bag.time[index]
    anchor_stamp = bag.time[anchor]
    xyz = trajectory.world(stamp, bag.points(index))
    origin = trajectory.world(anchor_stamp, np.zeros((1, 3)))[0]
    horizontal = trajectory.rotation(anchor_stamp).as_matrix()[:2, 0]
    horizontal /= np.linalg.norm(horizontal)
    axes = np.array([horizontal, [-horizontal[1], horizontal[0]]])
    xyz -= origin
    xyz[:, :2] = xyz[:, :2] @ axes.T
    return xyz


def pair_errors(trajectory, pair, bag):
    a, b = pair
    if not all(trajectory.covers(bag.time[i]) for i in pair):
        return {}
    first = flat_cells(in_anchor_frame(trajectory, a, a, bag))
    second = flat_cells(in_anchor_frame(trajectory, b, a, bag))
    return {cell: abs(first[cell] - second[cell]) for cell in first.keys() & second.keys()}


def quantiles(errors):
    if not errors:
        return dict(cells=0, p50_m=None, p90_m=None, p95_m=None)
    p50, p90, p95 = np.quantile(errors, [0.50, 0.90, 0.95]).tolist()
    return dict(cells=len(errors), p50_m=p50, p90_m=p90, p95_m=p95)


def evaluate_region(rows, bag, runs, reference):
    row_indices = {row: i for i, row in enumerate(bag.ids)}
    errors = {name: [pair_errors(run, [row_indices[row] for row in pair], bag) for pair in rows]
              for name, run in runs.items()}
    output = {}
    for name, pairs in errors.items():
        valid = [pairs[i] for i in range(len(rows)) if len(pairs[i]) >= 20]
        common = [(i, sorted(cells.keys() & errors[reference][i].keys())) for i, cells in enumerate(pairs)]
        shared = [(i, keys) for i, keys in common if len(keys) >= 20]
        output[name] = {
            "pairs_available": len(rows),
            "pairs_with_20_cells": len(valid),
            "all_supported": quantiles([value for pair in valid for value in pair.values()]),
            "shared_pairs_with_20_cells": len(shared),
            "shared_candidate": quantiles([pairs[i][key] for i, keys in shared for key in keys]),
            "shared_reference": quantiles([errors[reference][i][key] for i, keys in shared for key in keys]),
            "details": [{"rows": pair, "cells": len(pairs[i]), "shared_cells": len(common[i][1])}
                        for i, pair in enumerate(rows)],
        }
    # Compute direct comparisons as well as comparisons with the control. Each
    # row uses exactly the cells supported by both replayed trajectories.
    for name, pairs in errors.items():
        comparisons = {}
        for other, other_pairs in errors.items():
            if other in (name, reference):
                continue
            mutual = []
            comparison_by_pair = []
            for i, pair in enumerate(pairs):
                shared = sorted(pair.keys() & other_pairs[i].keys())
                if len(shared) >= 20:
                    mutual.append((i, shared))
                    candidate_p90 = np.quantile([pair[key] for key in shared], 0.90)
                    other_p90 = np.quantile([other_pairs[i][key] for key in shared], 0.90)
                    comparison_by_pair.append({
                        "rows": rows[i], "cells": len(shared),
                        "candidate_p90_m": float(candidate_p90), "comparison_p90_m": float(other_p90),
                    })
            comparisons[other] = {
                "pairs_with_20_cells": len(mutual),
                "candidate": quantiles([pairs[i][key] for i, keys in mutual for key in keys]),
                "comparison": quantiles([other_pairs[i][key] for i, keys in mutual for key in keys]),
                "by_pair": comparison_by_pair,
            }
        output[name]["pairwise"] = comparisons
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", required=True, type=Path)
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--reference", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("runs", type=Path, nargs="+")
    args = parser.parse_args()
    rows = json.loads(args.plan.read_text())["fixed_scan_pairs"]
    bag = Bag(args.bag)
    reference = args.reference.name
    runs = {path.name: Trajectory(path) for path in (args.reference, *args.runs)}
    report = {region: evaluate_region(pairs, bag, runs, reference) for region, pairs in rows.items()}
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print(args.output)


if __name__ == "__main__":
    main()
