"""Replay-level wall and cross-pass height audit. Takes any set of result folders."""
import argparse
import json
from pathlib import Path

import numpy as np

from evaluate_fixed_libraryf_regions import Bag, Trajectory, height_report, line_anchors, wall_report
from evaluate_native_walls import measure
from evaluate_common_cells import quantiles
from pcd_io import read_pcd_xyz
from fixed_points import evaluate


def with_corners(row):
    errors = row.get("angle_deviations_deg", row.get("angle_deviation_deg", {}))
    angles = [errors[key] for key in ("north-east", "east-south", "south-west", "west-north") if key in errors]
    if len(angles) == 4:
        row["corner_max_deg"] = max(angles)
        row["corner_rms_deg"] = float(np.sqrt(np.mean(np.square(angles))))
    return row


def height_scores(traj, bag, pairs):
    summary = height_report(traj, bag, [(0., a, b) for a, b in pairs])[0]
    vals = []
    for pair in summary["pairs"]:
        pair.pop("reference_pose_xy_distance_m", None)
        if pair["p90_m"] is not None:
            vals.append(pair["p90_m"])
    if vals:
        summary["median_pair_p90_m"] = float(np.median(vals))
        summary["worst_pair_p90_m"] = float(np.max(vals))
    return summary


def shared_points(bag, ts, pairs):
    grouped = {"all": [], "low": []}
    for i, j in pairs:
        if not all(t.covers(bag.time[i]) and t.covers(bag.time[j]) for t in ts.values()):
            continue
        for key, vals in evaluate(bag, list(ts.values()), (i, j)).items():
            grouped[key].append(([int(bag.ids[i]),int(bag.ids[j])], vals))

    def describe(rows):
        return {k: quantiles(vals.tolist()) for k, vals in zip(ts, rows.T)}

    result = {}
    for key, items in grouped.items():
        pooled = describe(np.concatenate([v for _, v in items])) if items else {}
        details = [dict(rows=ids, metrics=describe(vals)) for ids, vals in items]
        result[key] = dict(used=len(items), pooled=pooled, pairs=details)
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("bag", type=Path)
    ap.add_argument("baseline", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("runs", nargs="+", type=Path, help="One unique folder name per method")
    a = ap.parse_args()
    paths = {"baseline": a.baseline, **{run.name: run for run in a.runs}}
    if len(paths) != len(a.runs)+1:
        ap.error("duplicate run names")
    bag = Bag(a.bag)
    traj = {key: Trajectory(path) for key, path in paths.items()}
    ref = traj["baseline"]
    plan = json.loads(Path(__file__).with_name("fixed-regions.json").read_text())["fixed_scan_pairs"]
    lookup = {int(v): i for i, v in enumerate(bag.ids)}
    pairs = [tuple(lookup[x] for x in row) for row in plan["upper_curve"]]
    anchors = line_anchors(read_pcd_xyz(a.baseline / "map/global.pcd"))
    raw = wall_report(ref, traj, bag, anchors, ref.time[0], ref.time[-1])
    result = {}
    for key, path in paths.items():
        native = with_corners(measure(path / "map/global.pcd", None))
        fixed = with_corners(raw[key])
        height = height_scores(traj[key], bag, pairs)
        result[key] = dict(keyframes=len(traj[key].time), native=native, raw=fixed, height=height)
        print(key, len(traj[key].time), *[(s.get("max_angle_deviation_deg"), s.get("longest_over_shortest_side")) for s in (native,fixed)],
              height["pairs_with_20_cells"], height["pooled_p90_m"], flush=True)
    joint = {key: tr for key, tr in traj.items() if key != "baseline"}
    shared = shared_points(bag, joint, pairs)
    print("fixed returns", shared["all"]["pooled"], flush=True)
    a.out.write_text(json.dumps(dict(runs=result, shared=shared), indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
