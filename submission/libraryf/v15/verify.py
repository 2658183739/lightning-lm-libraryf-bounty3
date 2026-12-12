"""Validate comparison coverage and run integrity. This does not certify map accuracy."""
import argparse
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def require(ok, message):
    if not ok:
        raise ValueError(message)


def verify(work):
    ref = load(HERE.parent / "v14/ref9-win.json")
    tracking = load(work / "paired15.json")
    previous = load(HERE / "paired14.json")
    loc = load(work / "loc15.json")
    info = load(work / "replay-info.json")
    tiles = load(work / "tiles.json")
    require(tracking["sample_times_sha256"] == previous["sample_times_sha256"] and
            tracking["interpolated"]["n"] == previous["interpolated"]["n"] == 5187 and
            tracking["graph_nodes"] == 718, "Localization time coverage changed")
    require(loc["exit"] == 0 and loc["map_files_unchanged"] and loc["times_strictly_increasing"]
            and loc["map_sha256"]["global.pcd"] == tiles["ref15"]["global.pcd"]["sha256"],
            "Invalid localization result or map changed")
    require(info["imu"]["samples"] == 213167 and info["imu"]["gaps_over_100ms"] == 1,
            "Unexpected IMU input")
    require(all(i["exit"] == i["abnormal_dt"] == 0 for i in info["runs"].values()),
            "One or more runs failed or stopped IMU integration")
    modes = {"ref15", "half15", "drop0", "drop1"}
    require(info["runs"]["drop0"]["config_sha256"] == info["runs"]["drop1"]["config_sha256"],
            "Sparse inputs must use identical configurations")
    if (work / "stair15-audit.json").is_file():
        modes.add("stair15")
        segments = load(work / "stair-segments.json")
        for lag in (5, 10, 20):
            require(len(segments[str(lag)]) == 4 and
                    all(x["n"] == 162 - lag for x in segments[str(lag)].values()),
                    "Incomplete stair segments")
    require(set(tiles) == modes and set(info["runs"]) == modes | {"loc15"}, "Incomplete reports")
    offsets = [key for key in ref if "support" in ref[key]]
    require(len(offsets) == 7, "Incomplete window plan")
    for mode in sorted(modes):
        audit = load(work / (mode + "-audit.json"))
        require(audit["nonincreasing_odom"] == audit["loop_back_errors"] == 0 and
                "errors 0" in audit["final_console"], "Timing or runtime error in " + mode)
        require(len(tiles[mode]) >= 2 and
                all(i["points"] > 0 and i["bytes"] > 0 for i in tiles[mode].values()),
                "Empty map or missing tile in " + mode)
        if mode == "stair15":
            require(audit["near_field"] and audit["odom_updates"] == 162,
                    "Staircase motion model or coverage changed")
            print(mode, "path (m)", audit["path_m"], "max step (m)", audit["max_step_m"])
            continue
        run = load(work / (mode + ".json"))["runs"][mode]
        for kind in ("native", "raw"):
            walls = run[kind]
            require(set(walls["walls"]) == {"north", "south", "east", "west"} and
                    all(walls.get(key) is not None and math.isfinite(walls[key])
                        for key in ("max_angle_deviation_deg", "corner_max_deg", "longest_over_shortest_side")),
                    f"Missing wall fits for {mode} {kind}")
        expected = {"ref15": 10903, "half15": 5451, "drop0": 5544, "drop1": 5546}
        require(audit["odom_updates"] == expected[mode] and len(audit["export_counts"]) == 1
                and int(audit["export_counts"][0][1]) == run["keyframes"],
                "Mapping or index coverage changed for " + mode)
        extra = info["runs"][mode]
        require(len(extra["bridged_s"]) == int(mode == "drop0") and
                all(.1 < value <= .2 for value in extra["bridged_s"]),
                "Unexpected IMU gap handling for " + mode)
        if mode.startswith("drop"):
            require(extra["input_phase_kept_seen"] == [[int(mode[-1]), 5549, 11098]],
                    "Wrong input phase or counts for " + mode)
        else:
            require(audit["raw_reversals"] == audit["accepted"] == 191 and
                    audit["fused_scans"] == [191] and audit["rejected_or_unbracketed"] == 0,
                    "Late scan recovery changed for " + mode)
        windows = load(work / (mode + "-win.json"))
        require(set(windows) == set(ref), "Missing windows in " + mode)
        for dt, block in ref.items():
            require(windows[dt].get("support") == block.get("support"),
                    f"Pairs or support changed in {mode} at {dt}")
            for kind in ("all", "low"):
                for tag in ("control-v1", "pr6", "mapping"):
                    for key, value in block[kind][tag].items():
                        if key != "best_pair_count":
                            require(windows[dt][kind][tag][key] == value,
                                    f"Reference changed at {mode} {dt} {kind} {tag} {key}")
        pooled = windows["pooled"]["all"][mode]
        require((pooled["pairs"], pooled["cells"]) == (100, 16745), "Incomplete pooled data")
        require(all(math.isfinite(windows[k]["all"][mode]["p90_m"]) for k in windows),
                "Non-finite height scores for " + mode)
        wins = sum(windows[k]["all"][mode]["p90_m"] < windows[k]["all"]["pr6"]["p90_m"]
                   for k in offsets)
        print(f"{mode}: P90 {100 * pooled['p90_m']:.2f} cm, lower than PR #6 at {wins}/7 offsets")
    print("Coverage and run checks passed. Accuracy requires separate review.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("work", nargs="?", type=Path, default=HERE)
    verify(p.parse_args().work)
