"""Verify v1.8 replay integrity and strictly compare the frozen 106 rows."""
import argparse
import math
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from v16 import scorecard
from v16.verify import load, require, verify as verify_coverage


def verify(work):
    verify_coverage(work, version=18)
    prev = HERE.parent / "v17"
    motion = load(work / "motion18.json")
    require(motion["odom_sha256"] == load(prev / "motion17.json")["odom_sha256"],
            "Odometry changed relative to v1.7")
    pair = load(work / "head-to-head.json")
    old = load(prev / "head-to-head.json")
    for kind in ("all", "low"):
        def evidence(data):
            return [(p["offset_s"], p["rowids"], p["cells"], p["pr6_m"])
                    for p in data[kind]["pairs"]]
        require(evidence(pair) == evidence(old), "Changed PR #6 pairs or reference values")
    layers = load(work / "layers.json")
    native = load(work / "tiles.json")["ref18"]["global.pcd"]
    hashes = layers["trajectory_sha256"]
    require(len(hashes) == 2 and hashes[0] == hashes[1] and re.fullmatch("[0-9a-f]{64}", hashes[0]),
            "Repeated localization is missing or inconsistent")
    require(layers["sample_times_sha256"] == motion["sample_times_sha256"]
            and layers["tracking"]["samples"] == motion["samples"]
            and layers["tracking"]["max_m"] == motion["translation_m"]["max"],
            "Inconsistent tracking sample set")
    require(native["points"] == layers["native_points"] < layers["dense_points"]
            and native["sha256"] == layers["native_sha256"] != layers["dense_sha256"]
            and re.fullmatch("[0-9a-f]{64}", layers["dense_sha256"]),
            "Inconsistent map layers")
    for original, retained in (("occupied_metre_cells", "retained_metre_cells"),
                               ("near_ground_points", "retained_near_ground")):
        require(0 < layers[original] == layers[retained] <= native["points"],
                "Incomplete coverage: " + original)
    fixed = dict(scorecard.rows(prev, version=17))
    rows = list(scorecard.rows(work, version=18))
    require(len(fixed) == len(rows) == 106 and set(dict(rows)) == set(fixed),
            "Changed comparison plan")
    losses = []
    dense = layers["dense_native"]
    dense_losses = []
    native_fit = load(work / "ref18.json")["runs"]["ref18"]["native"]
    for fit in (dense, native_fit):
        for side in ("north", "south", "east", "west"):
            wall = fit["walls"][side]
            require(wall["supported"] is True and wall["pcd_points"] > 0,
                    "Unsupported wall: " + side)
    for key, values in rows:
        require(values[:2] == fixed[key][::2], "Changed PR #6 or v1.7 reference: " + key)
        require(all(math.isfinite(x) and x >= 0 for x in values), "Invalid value: " + key)
        if values[2] >= values[0]:
            losses.append(key)
        other = values[2]
        if key.startswith("native/"):
            metric = key.split("/")[1]
            if metric.endswith("_rms_cm"):
                other = dense["walls"][metric.split("_")[0]]["in_sample_rms_m"] * 100
            else:
                other = dense[metric]
        require(math.isfinite(other) and other >= 0, "Invalid dense control: " + key)
        if other >= values[0]:
            dense_losses.append(key)
    print(f"Full-density control: {len(rows) - len(dense_losses)}/{len(rows)} lower."
          f" Tied or higher: {', '.join(dense_losses) or 'none'}")
    print(f"Strictly lower than PR #6: {len(rows) - len(losses)}/{len(rows)} frozen aggregate rows")
    require(not losses, "Tied or higher: " + ", ".join(losses))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", type=Path, nargs="?", default=HERE)
    parser.add_argument("--table", action="store_true", help="Print all comparisons, including regressions")
    args = parser.parse_args()
    if args.table:
        scorecard.report(args.work, version=18)
    else:
        verify(args.work)
