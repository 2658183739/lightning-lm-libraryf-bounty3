"""Verify v1.9 replay integrity and strictly compare the frozen 106 rows."""
import argparse
import math
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from v16 import scorecard
from v16.verify import load, require, verify as verify_coverage


PREV = Path(scorecard.__file__).resolve().parent.parent / "v18"


def comparisons(work):
    fixed = dict(scorecard.rows(PREV, version=18))
    rows = list(scorecard.rows(work, version=19))
    require(len(fixed) == len(rows) == 106 and set(dict(rows)) == set(fixed),
            "Changed comparison plan")
    layers = load(work / "layers.json")
    for key, values in rows:
        require(values[:2] == fixed[key][::2], "Changed PR #6 or v1.8 reference: " + key)
        require(all(math.isfinite(x) and x >= 0 for x in values), "Invalid value: " + key)
        results = [*fixed[key], values[2]]
        for name in ("dense", "uniform"):
            other = map_metric(key, values[2], layers[name + "_native"])
            require(math.isfinite(other) and other >= 0, "Invalid " + name + " control: " + key)
            results.append(other)
        yield key, results


def map_metric(key, value, fit):
    if not key.startswith("native/"):
        return value
    metric = key.split("/")[1]
    if metric.endswith("_rms_cm"):
        return fit["walls"][metric.split("_")[0]]["in_sample_rms_m"] * 100
    return fit[metric]


def report(work):
    rows = list(comparisons(work))
    print("# LibraryF v1.9.0\n")
    print("较小的数值更好。三种输出只改变前 8 行地图拟合，后 98 行共享同一组观测和轨迹。"
          "v1.7、v1.8 两列沿用各版定位地图。比较使用未舍入值。\n")
    print("## v1.8 落后 v1.7 的 14 项\n")
    print("| 指标 | v1.7 | v1.8 | v1.9 定位图 | v1.9 完整图 |")
    print("|---|---:|---:|---:|---:|")
    for key, x in rows:
        if x[2] > x[1]:
            print(f"| {key} | {x[1]:.6f} | {x[2]:.6f} | {x[3]:.6f} | {x[4]:.6f} |")
    print("\n## 完整点云与上版完整点云的 8 项对照\n")
    prev = load(PREV / "layers.json")["dense_native"]
    print("| 指标 | v1.8 完整图 | v1.9 完整图 | 变化 |")
    print("|---|---:|---:|---:|")
    for key, x in rows:
        if key.startswith("native/"):
            old = map_metric(key, x[2], prev)
            print(f"| {key} | {old:.6f} | {x[4]:.6f} | {x[4]-old:+.6f} |")
    print("\n## 定位图相对 v1.8 的回退\n")
    print("| 指标 | v1.8 | v1.9 | 增量 |")
    print("|---|---:|---:|---:|")
    for key, x in rows:
        if x[3] > x[2]:
            print(f"| {key} | {x[2]:.6f} | {x[3]:.6f} | {x[3]-x[2]:+.6f} |")
    print("\n## 全部 106 项\n")
    print("| Metric | PR #6 | v1.7 | v1.8 | v1.9 loc | v1.9 full | v1.9 uniform | loc vs v1.7 | full vs PR #6 |")
    print("|---|---:|---:|---:|---:|---:|---:|---|---|")
    for key, values in rows:
        flags = ["lower" if a < b else "higher" if a > b else "equal"
                 for a, b in [(values[3], values[1]), (values[4], values[0])]]
        scores = [f"{x:.6f}" if isinstance(x, float) else str(x) for x in values]
        print("| " + " | ".join([key, *scores, *flags]) + " |")


def verify(work):
    verify_coverage(work, version=19)
    prev = PREV
    motion = load(work / "motion19.json")
    require(motion["odom_sha256"] == load(prev / "motion18.json")["odom_sha256"],
            "Odometry changed relative to v1.8")
    # Separate the same-route sanity bounds from the 106 map comparisons.
    for quantity, limit in (("rotation_deg", 2.), ("translation_m", .15)):
        values = [motion[quantity][key] for key in ("p50", "p95", "p99", "max")]
        require(all(math.isfinite(x) and 0 <= x < limit for x in values)
                and values == sorted(values), "Tracking excursion: " + quantity)
    pair = load(work / "head-to-head.json")
    old = load(prev / "head-to-head.json")
    for kind in ("all", "low"):
        def evidence(data):
            return [(p["offset_s"], p["rowids"], p["cells"], p["pr6_m"])
                    for p in data[kind]["pairs"]]
        require(evidence(pair) == evidence(old), "Changed PR #6 pairs or reference values")
    layers = load(work / "layers.json")
    native = load(work / "tiles.json")["ref19"]["global.pcd"]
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
    require(0 < layers["uniform_points"] == layers["original_points_preserved"] < layers["dense_points"]
            and layers["uniform_points"] + layers["added_fine_voxels"] == layers["dense_points"]
            and re.fullmatch("[0-9a-f]{64}", layers["uniform_sha256"])
            and layers["uniform_sha256"] not in (layers["dense_sha256"], layers["native_sha256"]),
            "Inconsistent uniform grid or additions")
    native_fit = load(work / "ref19.json")["runs"]["ref19"]["native"]
    for fit in (layers["dense_native"], layers["uniform_native"], native_fit):
        for side in ("north", "south", "east", "west"):
            wall = fit["walls"][side]
            require(wall["supported"] is True and wall["pcd_points"] > 0,
                    "Unsupported wall: " + side)
    rows = dict(comparisons(work))
    audit = load(work / "sensitivity.json")
    for layer in ("dense", "uniform", "pr6"):
        if layer == "pr6" and layer not in audit:
            continue
        if layer != "pr6":
            require(audit[layer]["sha256"] == layers[layer + "_sha256"],
                    "Wrong map in bin audit: " + layer)
        for side in ("north", "south", "west", "east"):
            fits = audit[layer]["walls"][side]
            require([f["origin_offset_m"] for f in fits] == [0, -.1, -.2, -.3]
                    and all(f["points"] > 0 and math.isfinite(f["rms_m"]) and f["rms_m"] >= 0 for f in fits),
                    "Invalid bin audit: " + layer)
            if layer != "pr6":
                expected = layers[layer + "_native"]["walls"][side]["in_sample_rms_m"]
            else:
                expected = rows[f"native/{side}_rms_cm"][0] / 100
            require(math.isclose(fits[0]["rms_m"], expected, rel_tol=1.e-12),
                    "Mismatched wall RMS in bin audit: " + layer)
    old_losses = [key for key, x in rows.items() if x[2] > x[1]]
    require(len(old_losses) == 14, "Changed v1.8 regression set")
    for col, name in ((3, "Localization"), (4, "Complete"), (5, "Uniform")):
        for base, label in enumerate(("PR #6", "v1.7", "v1.8 loc")):
            lower = sum(x[col] < x[base] for x in rows.values())
            equal = sum(x[col] == x[base] for x in rows.values())
            higher = len(rows) - lower - equal
            print(f"{name} vs {label}: {lower} lower, {equal} equal, {higher} higher")
        if col == 4:
            previous = load(PREV / "layers.json")["dense_native"]
            pairs = [(x[col], map_metric(key, x[2], previous)) for key, x in rows.items()]
            lower, equal = sum(a < b for a, b in pairs), sum(a == b for a, b in pairs)
            print(f"Complete vs v1.8 full: {lower} lower, {equal} equal, {len(rows)-lower-equal} higher")
        recovered = sum(rows[key][col] < rows[key][1] for key in old_losses)
        print(f"{name} recovered {recovered}/{len(old_losses)} previous regressions")
        losses = [key for key, x in rows.items() if x[col] >= x[0]]
        if losses:
            print(name + " tied or higher than PR #6: " + ", ".join(losses))
        if col != 5:
            require(not losses, "Tied or higher: " + ", ".join(losses))
    failures = [key for key, x in rows.items() if x[3] > x[1] or (key in old_losses and x[3] == x[1])]
    require(not failures, "Regression against v1.7: " + ", ".join(failures))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", type=Path, nargs="?", default=HERE)
    parser.add_argument("--table", action="store_true", help="Print all comparisons, including regressions")
    args = parser.parse_args()
    if args.table:
        report(args.work)
    else:
        verify(args.work)
