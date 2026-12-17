#!/usr/bin/env python3
"""Audit one finished --console=plain run. A clean log cannot prove map accuracy."""
import argparse
import csv
from datetime import datetime
import gzip
import json
import math
from pathlib import Path
import re
import sys

from libraryf_runtime import check_map


def transport(path):
    """Compare actual ROS pose and TF output, allowing arrival in either order."""
    prev = {}
    rows = {"pose": 0, "tf": 0}
    pending = {"pose": {}, "tf": {}}
    stalls = {key: [0, 0, 0] for key in rows}
    paired = bad = 0
    peaks = {key: 0 for key in rows}
    norm = wall = stamp = 0.
    with path.open(newline="") as f:
        reader = csv.reader(f)
        if next(reader, []) != "stream wall_ns stamp_ns frame child x y z qx qy qz qw".split():
            raise ValueError("Invalid observer header")
        for group, wn, sn, frame, child, *values in reader:
            if group not in rows:
                raise ValueError("Unexpected stream " + group)
            wn, sn = int(wn), int(sn)
            v = tuple(map(float, values))
            if (len(v) != 7 or not all(map(math.isfinite, v))
                    or frame != "map" or child != ("base_link" if group == "tf" else "")):
                raise ValueError("Invalid frame or pose in observer log")
            norm = max(norm, abs(math.sqrt(sum(a*a for a in v[3:])) - 1))
            if group in prev:
                a, b = prev[group]
                if sn <= b or wn < a:
                    bad += 1
                for i, ns in enumerate((100000000, 250000000, 500000000)):
                    stalls[group][i] += int(wn - a > ns)
                peaks[group] = max(peaks[group], (wn-a)*1e-9)
                wall = max(wall, peaks[group])
                stamp = max(stamp, (sn-b)*1e-9)
            prev[group] = (wn, sn)
            rows[group] += 1
            other = pending["tf" if group == "pose" else "pose"]
            if sn in other:
                paired += 1
                if other.pop(sn) != v:
                    bad += 1
            else:
                pending[group][sn] = v
    return dict(rows, paired=paired, bad=bad, max_norm_error=norm, max_stamp_gap_s=stamp,
                max_wall_gap_s=wall, stream_max_wall_gap_s=peaks, gaps_over_100_250_500_ms=stalls,
                clean=bad == 0 and norm <= .001
                and rows["pose"] == rows["tf"] == paired and paired > 1)


def trajectory(path):
    previous = None
    first = None
    rows, gap, step, norm_error = 0, 0., 0., 0.
    with path.open() as stream:
        for line in stream:
            if line.startswith("#") or not line.strip():
                continue
            pose = list(map(float, line.split()))
            if len(pose) != 8 or not all(map(math.isfinite, pose)):
                raise ValueError("Invalid TUM row at pose %d" % (rows + 1))
            norm_error = max(norm_error, abs(math.sqrt(sum(x*x for x in pose[4:])) - 1.))
            if norm_error > .001:
                raise ValueError("Non-unit quaternion at pose %d" % (rows + 1))
            if first is None:
                first = pose[0]
            if previous is not None:
                if pose[0] <= previous[0]:
                    raise ValueError("Non-increasing pose timestamps at pose %d" % (rows + 1))
                gap = max(gap, pose[0] - previous[0])
                step = max(step, math.dist(pose[1:4], previous[1:4]))
            previous = pose
            rows += 1
    if rows < 2:
        raise ValueError("Need at least two poses to test continuity")
    return dict(rows=rows, first_stamp_s=first, max_gap_s=gap, max_step_m=step,
                max_quat_norm_error=norm_error)


def read_console(path):
    text = path.read_text(errors="replace").replace("\r", "\n")
    starts = re.findall(r"^Detailed log: (.+)$", text, re.M)
    if len(starts) != 1:
        raise ValueError("Expected a single log from --console=plain")
    lines = [x for x in text.splitlines() if x.startswith("Lightning-LM | ")]
    if not lines or " online | stopped | " not in lines[-1]:
        raise ValueError("Missing final stopped status")
    last = lines[-1]
    values = re.search(r"received (\d+)/(\d+) \| LIO updates (\d+).*?warnings (\d+) \| errors (\d+)", last)
    if not values:
        raise ValueError("Missing sensor or health counters")
    data = dict(zip(("lidar", "imu", "updates", "warnings", "errors"), map(int, values.groups())))
    if "Mapping online" in last:
        data.update(mode="slam", keyframes=int(last.split("keyframes ")[1].split()[0]))
    elif "Localization online" in last:
        accepted, attempts = map(int, last.split("matches ")[1].split()[0].split("/"))
        data.update(mode="localize", accepted=accepted, attempts=attempts)
    else:
        raise ValueError("Unrecognized online mode")
    return data, Path(starts[0])


def read_details(directory):
    matches = sorted(directory.glob("details.*"))
    if not matches or not all(file.is_file() and file.stat().st_size for file in matches):
        raise ValueError("No details.* log in " + str(directory))
    start = None
    counters = dict(first_init_log_s=None, tile_hits=0, prepared_targets=0,
                    peak_messages=None, peak_bytes=None, buffered=0, checked=0, supported_scans=0, unbracketed=0,
                    history_checked=0, history_supported=0, first_cloud_s=None,
                    rejected=0, ndt_rejections=0, proposals=0, proposals_refined=0,
                    ndt_before_init=0, ndt_after_init=0, overflow_events=0, queue_drops_logged=0,
                    imu_bridges=0, dr_events=0, jumps=0, error_lines=0)
    initialized = False
    for file in matches:
        opener = gzip.open if file.suffix == ".gz" else open
        with opener(file, "rt", errors="replace") as stream:
            for line in stream:
                if re.match(r"^[EF]\d{4} ", line):
                    counters["error_lines"] += 1
                if "Tile prefetch used id=" in line:
                    counters["tile_hits"] += 1
                if "Prepared target used, tiles=" in line:
                    counters["prepared_targets"] += 1
                if "Preview samples: " in line:
                    peaks = re.search(r"peak_messages=(\d+) peak_bytes=(\d+)", line)
                    if peaks:
                        counters["peak_messages"], counters["peak_bytes"] = map(int, peaks.groups())
                if counters["first_init_log_s"] is None and (
                        (start is None and "get cloud at " in line) or "localization init success, confidence" in line):
                    stamp = re.match(r"^[IWEF]\d{4} (\d\d:\d\d:\d\d\.\d+)", line)
                    if stamp:
                        instant = datetime.strptime(stamp[1], "%H:%M:%S.%f")
                        if "get cloud at " in line:
                            start = instant
                        elif start is not None:
                            counters["first_init_log_s"] = round((instant - start).total_seconds() % 86400, 4)
                if counters["first_cloud_s"] is None and "get cloud at " in line:
                    stamp = re.search(r"get cloud at ([0-9.]+), latest imu:", line)
                    if stamp:
                        counters["first_cloud_s"] = float(stamp[1])
                if "localization init success, confidence" in line:
                    initialized = True
                if "Global proposal rank=" in line:
                    counters["proposals"] += 1
                    counters["proposals_refined"] += int(" refined=1" in line)
                if "Late lidar buffered " in line:
                    counters["buffered"] += 1
                elif "Late lidar checked " in line:
                    counters["checked"] += 1
                    counters["supported_scans"] += int(" accepted 1 " in line)
                    if " history 1" in line:
                        counters["history_checked"] += 1
                        counters["history_supported"] += int(" accepted 1 " in line)
                elif "Late lidar unbracketed" in line:
                    counters["unbracketed"] += 1
                elif "Late lidar rejected" in line:
                    counters["rejected"] += 1
                elif "NDT match rejected" in line:
                    counters["ndt_rejections"] += 1
                    counters["ndt_after_init" if initialized else "ndt_before_init"] += 1
                elif "queue overflow" in line:
                    counters["overflow_events"] += 1
                    drop = re.search(r"dropped (\d+)", line)
                    if drop:
                        counters["queue_drops_logged"] += int(drop[1])
                elif "Bridging bounded IMU gap" in line:
                    counters["imu_bridges"] += 1
                elif "退化状态" in line:
                    counters["dr_events"] += 1
                elif "jump to target" in line:
                    counters["jumps"] += 1
    return counters


def audit(console, details=None, expected=None, map_path=None, tum=None, global_init=False,
          max_gap=None, outputs=None, max_wall_gap=None, max_startup=None):
    data, location = read_console(console)
    info = read_details(details or location)
    data["details"] = info
    fails, review = [], []
    if min(data["lidar"], data["imu"], data["updates"]) <= 0:
        fails.append("no usable sensor updates")
    if expected is not None and list(expected) != [data["lidar"], data["imu"]]:
        fails.append("sensor counts differ from the reference")
    if data["errors"] or info["error_lines"] or info["overflow_events"]:
        fails.append("runtime error or queue loss")
    if (data["warnings"] or info["unbracketed"] or info["rejected"] or info["dr_events"]
            or info["jumps"] or info["ndt_rejections"] or info["imu_bridges"]
            or info["buffered"] != info["checked"] or info["checked"] != info["supported_scans"]):
        review.append("review timing, matching and fallback warnings in details.*")
    if data["mode"] == "slam" and not data["keyframes"]:
        fails.append("no mapping keyframes")
    if map_path is None:
        fails.append("supply the saved or loaded map with --map")
    else:
        try:
            data["tiles"] = check_map(map_path, global_init)
        except (OSError, ValueError, KeyError, IndexError) as exc:
            fails.append("map: " + str(exc))
    if max_wall_gap is not None and outputs is None:
        fails.append("wall time check requires --outputs")
    if max_gap is not None and tum is None:
        fails.append("TUM time check requires --trajectory")
    if max_startup is not None and (tum is None or info["first_cloud_s"] is None):
        fails.append("startup check requires --trajectory and a logged first cloud")
    if data["mode"] == "localize":
        if not data["accepted"]:
            fails.append("no accepted localization matches")
        if data["accepted"] > data["attempts"]:
            fails.append("inconsistent match counts")
        elif data["accepted"] < data["attempts"]:
            review.append("not all localization attempts were accepted")
        if tum is None:
            fails.append("supply --trajectory for localization")
        else:
            try:
                data["trajectory"] = trajectory(tum)
                if info["first_cloud_s"] is not None:
                    # Both stamps are in sensor time. Wall time is measured separately.
                    delay = data["trajectory"]["first_stamp_s"] - info["first_cloud_s"]
                    data["first_fix_sensor_s"] = round(delay, 4)
                    if delay < -0.0001:
                        fails.append("first pose predates the first logged cloud")
                    if max_startup is not None and delay > max_startup:
                        fails.append("first pose exceeds the requested sensor time limit")
                if data["trajectory"]["rows"] != data["accepted"]:
                    fails.append("trajectory row count differs from accepted matches")
                if max_gap is not None and data["trajectory"]["max_gap_s"] > max_gap:
                    fails.append("trajectory exceeds the requested time gap")
            except (OSError, ValueError) as exc:
                fails.append("trajectory: " + str(exc))
        if outputs is not None:
            try:
                data["transport"] = transport(outputs)
                if max_wall_gap is not None and data["transport"]["max_wall_gap_s"] > max_wall_gap:
                    fails.append("observed output interval exceeds the requested wall time gap")
                if max_wall_gap is None and data["transport"]["max_wall_gap_s"] > .5:
                    review.append("observer gap over 500 ms, check map refresh and CPU load")
                if not data["transport"]["clean"]:
                    fails.append("pose / TF pairing or consistency")
            except (OSError, ValueError, csv.Error) as exc:
                fails.append("observer: " + str(exc))
        else:
            review.append("pose and TF not checked, provide --outputs")
    elif outputs is not None or tum is not None:
        fails.append("supplied localization evidence for a mapping run")
    return dict(data, failures=fails, review=review,
                status="FAIL" if fails else "REVIEW" if review else "CLEAN")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("console", type=Path)
    p.add_argument("--details", type=Path, help="directory with details.* if logs moved")
    p.add_argument("--expected", nargs=2, type=int, metavar=("LIDAR", "IMU"))
    p.add_argument("--map", type=Path, required=True, dest="map_path")
    p.add_argument("--global-init", action="store_true", help="require a nonempty places.bin")
    p.add_argument("--trajectory", type=Path, dest="tum")
    p.add_argument("--outputs", type=Path, help="CSV from libraryf_observe.py")
    p.add_argument("--max-gap", type=float, help="optional local TUM check, seconds")
    p.add_argument("--max-startup", type=float, help="first logged cloud to first TUM pose, sensor seconds")
    p.add_argument("--max-wall-gap", type=float, help="optional observer inter-arrival limit in seconds")
    p.add_argument("--source-bag", type=Path, help="audit replay *.ns traces in current directory")
    args = p.parse_args()
    source_bag = vars(args).pop("source_bag")
    if args.max_startup is not None and (not math.isfinite(args.max_startup) or args.max_startup <= 0):
        p.error("--max-startup must be finite and positive")
    if args.max_wall_gap is not None and (not math.isfinite(args.max_wall_gap) or args.max_wall_gap <= 0):
        p.error("--max-wall-gap must be finite and positive")
    if args.max_gap is not None and (not math.isfinite(args.max_gap) or args.max_gap <= 0):
        p.error("--max-gap must be finite and positive")
    try:
        report = audit(**vars(args))
    except (OSError, ValueError, IndexError) as exc:
        report = dict(status="FAIL", failures=[str(exc)])
    if source_bag:
        from libraryf_streams import attach
        attach(report, source_bag, Path.cwd())
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return {"CLEAN": 0, "FAIL": 1, "REVIEW": 2}[report["status"]]


if __name__ == "__main__":
    sys.exit(main())
