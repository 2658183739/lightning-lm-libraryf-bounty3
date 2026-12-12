"""Check the v1.7 replay and its v1.6 controls, or print the unfiltered scorecard."""
import argparse
from collections import Counter
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from v16 import scorecard
from v16.verify import load, require, verify as verify_coverage


def tracking_report(work, prev):
    """Print both typical and worst discrepancies, even if a run regresses."""
    baseline = work if (work / "previous.json").is_file() else prev
    runs = [("v1.6", baseline, "previous" if baseline == work else "16")]
    if (work / "prior.json").is_file():
        runs.extend([("new map only", work, "prior"), ("new tracker only", work, "guardold")])
    runs.append(("v1.7", work, "17"))
    print("Tracking (cm except angle): near P95/max, corrected LIO P50/P95/P99/max, angle P95/max (deg)")
    for title, folder, key in runs:
        suffix = key if key.isdecimal() else "-" + key
        p = load(folder / (f"paired{key}.json" if key.isdecimal() else f"{key}-pair.json"))
        m = load(folder / f"motion{suffix}.json")
        q = p["within_3ms"]
        require(q["n"] == 351 and p["interpolated"]["n"] == m["samples"] == 5187
                and 0 <= q["median_m"] <= q["p95_m"] <= q["max_m"] < math.inf,
                "Invalid tracking summary for " + title)
        stats = [q["p95_m"], q["max_m"]]
        for signal in ("translation_m", "rotation_deg"):
            values = [m[signal][k] for k in ("p50", "p95", "p99", "max")]
            require(values == sorted(values) and all(0 <= n < math.inf for n in values),
                    "Invalid " + signal + " for " + title)
            stats.extend(values if signal == "translation_m" else values[1::2])
        print(title, " ".join(f"{x * 100 if i < 6 else x:.4f}" for i, x in enumerate(stats)))


def check_bins(work, prev):
    report = load(work / "wall-bins.json")
    require(set(report) == {"ref16", "ref17"}, "Missing wall controls")
    for name, walls in report.items():
        require(set(walls) == {"north", "east", "south", "west"}, "Incomplete wall diagnostics")
        for key, rows in walls.items():
            require([r["origin_offset_m"] for r in rows] == [0, -.1, -.2, -.3]
                    and all(r["points"] >= 100 and 0 <= r["rms_m"] < math.inf
                            and math.isfinite(r["center_m"]) and 0 <= r["angle_deg"] <= 180
                            for r in rows), "Invalid histogram offsets or fits")
            if name == "ref17" or not (work / "previous.json").exists():
                source = (work if name == "ref17" else prev) / (name + ".json")
                fit = load(source)["runs"][name]["native"]["walls"][key]
                require(rows[0]["points"] == fit["pcd_points"]
                        and math.isclose(rows[0]["rms_m"], fit["in_sample_rms_m"], abs_tol=1e-9),
                        "Zero-shift fit differs from primary score")


def check_windows(work, prev):
    report = load(work / "tracking-windows.json")
    baseline = work / "motion-previous.json"
    data = {"previous": baseline if baseline.exists() else prev / "motion16.json",
            "current": work / "motion17.json", "prior": work / "motion-prior.json",
            "guardold": work / "motion-guardold.json"}
    require(report["bin_width_s"] == 30 and set(report["arms"]) == set(data), "Invalid tracking plan")
    plan = None
    for name, path in data.items():
        motion = load(path)
        arm = report["arms"][name]
        total, windows = arm["total"], arm["windows"]
        bins = [(w["start_s"], w["samples"]) for w in windows]
        if plan is None:
            plan = bins
        require(plan == bins and all(s == 30 * i and n > 0 for i, (s, n) in enumerate(bins))
                and report["sample_times_sha256"] == motion["sample_times_sha256"]
                and report["odom_sha256"] == motion["odom_sha256"]
                and all(total[k] == sum(w[k] for w in windows) for k in ("samples", "over_5cm", "over_10cm"))
                and total["samples"] == motion["samples"] and max(w["max_m"] for w in windows) == total["max_m"]
                and all(math.isclose(total[k + "_m"], motion["translation_m"][k], abs_tol=1e-9)
                        for k in ("p95", "max")), "Tracking windows disagree with " + name)
        for w in [total] + windows:
            require(0 <= w["p95_m"] <= w["max_m"] <= total["max_m"]
                    and 0 <= w["over_10cm"] <= w["over_5cm"] <= w["samples"]
                    and 0 <= w["longest_over_10cm"] <= w["longest_over_5cm"]
                    and all(0 <= w[f"longest_over_{c}cm"] <= w[f"over_{c}cm"]
                            and (w[f"longest_over_{c}cm"] > 0) == (w["max_m"] > c / 100)
                            for c in (5, 10)), "Invalid tail statistics for " + name)
        print(name, "over 5 cm / 10 cm", total["over_5cm"], total["over_10cm"])


def verify(work):
    verify_coverage(work, version=17)
    prev = HERE.parent / "v16"
    prior = load(prev / "head-to-head.json")
    current = load(work / "head-to-head.json")
    for kind in ("all", "low"):
        def records(block):
            return [(x["offset_s"], x["rowids"], x["cells"], x["pr6_m"])
                    for x in block[kind]["pairs"]]

        require(records(current) == records(prior), "Different PR #6 pairs or values")
        deltas = [a["candidate_m"] - b["candidate_m"]
                  for a, b in zip(current[kind]["pairs"], prior[kind]["pairs"])]
        print(kind, "pair P90 vs v1.6, lower / equal / higher",
              sum(d < 0 for d in deltas), sum(d == 0 for d in deltas), sum(d > 0 for d in deltas))
    require(load(work / "motion17.json")["odom_sha256"] == load(prev / "motion16.json")["odom_sha256"],
            "The mapping experiment must use identical odometry")
    # Optional crossed replays must use the same timestamps, odometry and map per arm.
    arm_files = [work / f"{name}{suffix}.json" for name in ("prior", "guardold")
                 for suffix in ("", "-pair")]
    arm_files += [work / f"motion-{name}.json" for name in ("prior", "guardold")]
    if (any(p.exists() for p in arm_files) or (work / "previous.json").exists()
            or (work / "tracking-windows.json").exists() or (work / "wall-bins.json").exists()):
        require(all(p.is_file() for p in arm_files), "Incomplete crossed replays")
        previous = work / "previous.json" if (work / "previous.json").is_file() else prev / "loc16.json"
        arms = [("prior", work / "loc17.json"), ("guardold", previous)]
        if (work / "previous.json").is_file():
            arms.append(("previous", work / "guardold.json"))
        for name, expected in arms:
            loc = load(work / (name + ".json"))
            paired = load(work / (name + "-pair.json"))
            motion = load(work / ("motion-" + name + ".json"))
            require(loc["map_sha256"] == load(expected)["map_sha256"]
                    and loc["exit"] == loc["dr_fallback_events"] == 0
                    and loc["map_files_unchanged"] and loc["times_strictly_increasing"]
                    and loc["rows"] == 5216 and loc["in_map_window"] == 5187
                    and loc["outside_window"] == paired["outside_graph_window"] == 29
                    and paired["within_3ms"]["n"] == 351 and motion["samples"] == 5187
                    and motion["odom_sha256"] == load(work / "motion17.json")["odom_sha256"]
                    and motion["sample_times_sha256"] == paired["sample_times_sha256"]
                    == load(work / "paired17.json")["sample_times_sha256"],
                    "Control mismatch in " + name)
            print(name, "near-node max (m)", paired["within_3ms"]["max_m"])
        check_windows(work, prev)
        check_bins(work, prev)
    tracking_report(work, prev)
    counts = [Counter(), Counter()]
    values = list(scorecard.rows(work, version=17))
    require(len(values) == 106, "Missing comparison rows")
    for metric, row in values:
        require(all(0 <= x < float("inf") for x in row), "Invalid metric " + metric)
        for index, ref in enumerate(row[:2]):
            counts[index]["lower" if row[-1] < ref else "higher" if row[-1] > ref else "equal"] += 1
    print("106 correlated rows vs PR #6 and v1.6", *counts)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", nargs="?", type=Path, default=HERE)
    parser.add_argument("--table", action="store_true", help="Write Markdown to stdout")
    args = parser.parse_args()
    if args.table:
        scorecard.report(args.work, version=17)
    else:
        verify(args.work)
