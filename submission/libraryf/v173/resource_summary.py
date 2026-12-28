#!/usr/bin/env python3
"""Compare the first 14 Library F / M20 replays in two review or official trees.

python -B resource_summary.py OLD NEW --out NEW_DIRECTORY
python -B resource_summary.py OLD OLD --check-only

Rows are keyed by recording, suite and run. B minus A, percentages relative
to A. Peak memory and quantiles are per-run statistics. Their medians do not
estimate a pooled quantile. Online CPU means use 1-second playback bins (100%
is one core), whereas sampled_cpu_s is the last /proc sample before exit in
the offline single suite. The remaining four offline tests have no CPU table.
Pose metrics measure gaps between ROS callbacks on the observer's monotonic
clock, not end-to-end latency. Wall-log gaps can include clock adjustments.
"""
import argparse
import csv
import json
import math
import re
from pathlib import Path
from statistics import median


SUITES = {
    "workstation": "offline-4 drop2-4 drop6-4 online-1 online-4",
    "single": "offline-1 drop2-1 drop6-1 imu2-1 imu6-1 lidar2-1 lidar6-1",
    "library": "offline-4", "library-live": "online-4",
}
ALL = [("LibraryF" if s.startswith("library") else "M20", s, r)
       for s, names in SUITES.items() for r in names.split()]
ONLINE = [k for k in ALL if k[2].startswith("online-")]
SINGLE = [k for k in ALL if k[1] == "single"]
GROUPS = {"all": ALL, "single": SINGLE, "online": ONLINE,
          "M20_offline4": [k for k in ALL if k[1] == "workstation" and k not in ONLINE],
          "LibraryF": [k for k in ALL if k[0] == "LibraryF"]}

COMMON = "seconds hwm_mib raw_samples gravity_samples overflow_events lidar_before_callback_loss imu_before_callback_loss lidar_evicted imu_evicted".split()
LIVE = """active_cpu_seconds active_cpu_mean_cores_percent active_cpu_peak_cores_percent
active_cpu_seconds_ge_95 active_cpu_longest_ge_95_s active_cpu_largest_sampling_gap_s
player_p99_ms player_max_ms lidar_wait_max_ms imu_wait_max_ms
raw_log_intervals_n raw_log_intervals_valid raw_log_intervals_nonpositive
raw_log_intervals_over_500ms raw_log_intervals_p99_ms raw_log_intervals_max_ms""".split()
POSE = """delivered missing extra invalid nonpositive_monotonic nonpositive_sensor
monotonic_p50_ms monotonic_p95_ms monotonic_p99_ms monotonic_max_ms
p99_excess_ms max_excess_ms over_500ms over_1000ms empty""".split()
TIMING = "late_checked late_accepted wall_log_p99_ms wall_log_max_ms".split()
SCOPES = {m: ALL for m in COMMON}
SCOPES.update({m: SINGLE for m in ("sampled_cpu_s", "sample_span_s", "cpu_samples")})
SCOPES.update({m: ONLINE for m in LIVE + TIMING + ["pose_" + p for p in POSE] + ["pose_intervals"]})
WEIGHTS = {"active_cpu_mean_cores_percent": "active_cpu_seconds",
           "busy_ge95_pct": "active_cpu_seconds", "late_accepted_pct": "late_checked",
           "pose_over500_pct": "pose_intervals", "pose_over1000_pct": "pose_intervals"}
SCOPES.update({m: ONLINE for m in WEIGHTS})
SUM = set(COMMON[2:] + TIMING[:2] + ["cpu_samples", "active_cpu_seconds", "active_cpu_seconds_ge_95",
          "pose_intervals"] + [m for m in LIVE if m.startswith("raw_log_") and not m.endswith("_ms")]
          + ["pose_" + m for m in POSE if not m.endswith("_ms")])


def require(ok, context):
    if not ok:
        raise ValueError(str(context))


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        require(reader.fieldnames and len(set(reader.fieldnames)) == len(reader.fieldnames), path)
        for r in reader:
            require(None not in r and None not in r.values(), (path, reader.line_num))
            yield r


def index(data, columns, expected, label):
    result = {}
    for r in data:
        k = tuple(r[c] for c in columns)
        require(k not in result, (label, "duplicate", k))
        result[k] = r
    require(set(result) == set(expected), (label, "unexpected/missing keys", set(result) ^ set(expected)))
    return result


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def number(value, field):
    x = float(value)
    require(math.isfinite(x), (field, value))
    if field in SUM:
        require(x >= 0 and x.is_integer(), (field, value))
        return int(x)
    return x


def conditions(r, key, folder):
    rec, suite, run = key
    host, meta = folder.parent / "host.json", folder / "run.json"
    if host.exists():
        h = read_json(host)
        require(h["library"] == r["library"], host)
        r["host"] = "/".join(str(h[x]) for x in ("machine", "ubuntu", "ros", "kernel", "cpus"))
    else:
        r["notes"].append("no_host_json")
    if meta.exists():
        data = read_json(meta)
        require(data["source"]["revision"] == r["revision"] and data["config_sha256"] == r["config"]
                and data["input_counts"] == [int(r["lidar_input"]), int(r["imu_input"])]
                and all("+".join(map(str, data[a])) == r[b] for a, b in
                        (("cpus", "cpus"), ("player_cpus", "player")))
                and data["exit"] == data.get("player_exit", 0) == 0, meta)
        r["bag_sha"] = data["original_sha256"]
        r["mode"] = str((data["case"], data["loop_closing"], "--rviz" in data["command"]))
    else:
        r["notes"].append("no_run_json")
    cpus = "6" if suite == "single" else "8+9+10+11" if suite == "library" else (
        "0" if run == "online-1" else "0+1+2+3")
    player = {"online-1": "1+2", "online-4": "4+5"}.get(run, "")
    if (r["cpus"], r["player"]) != (cpus, player):
        r["notes"].append("nonstandard_affinity")
    case = run.split("-")[0]
    panel = {"offline": "clean", "online": "clean", "drop2": "drop2", "drop6": "drop6"}
    require(r["panel_match"] == (panel.get(case, "") if rec == "M20" else ""), (key, "panel"))
    require(r["config"] and r["seconds"] > 0 and r["hwm_mib"] > 0, key)
    for s in ("lidar", "imu"):
        n = int(r[s + "_input"])
        require(n > 0, (key, s))
        if any(int(r[s + "_" + c]) != n for c in (["published"] if key in ONLINE else []) + ["received", "worker"]):
            r["notes"].append(s + "_count_mismatch")


def delivery(r, path):
    if not path.exists():
        r["notes"].append("no_pose_delivery")
        return
    d = read_json(path)
    require(d["topic"] == "/lightning_slam/gravity_pose" and d["logged"] == r["gravity_samples"]
            and d["delivered"] - d["extra"] == d["logged"] - d["missing"]
            and 0 <= d["invalid"] <= d["delivered"] and 0 <= d["missing"] <= d["logged"]
            and int(d["play_s"]) == r["active_cpu_seconds"], path)
    for name in POSE:
        r["pose_" + name] = number(d[name], "pose_" + name)
    n = r["pose_intervals"] = r["pose_delivered"] - 1
    require(n > 0 and 0 <= d["over_1000ms"] <= d["over_500ms"] <= n
            and max(d["nonpositive_sensor"], d["nonpositive_monotonic"]) <= n, path)
    for t in (500, 1000):
        r["pose_over%d_pct" % t] = 100 * d["over_%dms" % t] / n
    if d["max_publishers"] != 1 or any(d[m] for m in POSE[1:6] + ["empty"]):
        r["notes"].append("check_pose_delivery")


def check_timing(root, data):
    # Ignore repeat4. Three markers repeat the same late-lidar counters.
    path = root / "timing.csv"
    if not path.exists():
        path = root / "timing-repeat.csv"
    if path.exists():
        traces = {}
        for t in rows(path):
            if t["suite"] == "repeat4":
                continue
            k = t["suite"], t["case"]
            trace = traces.setdefault(k, {})
            require(t["marker"] not in trace, (path, k, "duplicate marker"))
            trace[t["marker"]] = t
        require(set(traces) == {k[1:] for k in ONLINE}, path)
        for k in ONLINE:
            r, trace = data[k], traces[k[1:]]
            t = trace["Odometry sample"]
            require(len({(v["late_checked"], v["late_accepted"]) for v in trace.values()}) == 1
                    and int(t["n"]) == r["raw_samples"]
                    and int(t["over500"]) == r["raw_log_intervals_over_500ms"]
                    and int(t["log_dt_nonpositive"]) == r["raw_log_intervals_nonpositive"], (k, path))
            for c in ("late_checked", "late_accepted"):
                r[c] = number(t[c], c)
            require(r["late_accepted"] <= r["late_checked"], (k, path))
            if r["late_checked"]:
                r["late_accepted_pct"] = 100 * r["late_accepted"] / r["late_checked"]
            for c in ("p99_ms", "max_ms"):
                r["wall_log_" + c] = number(t[c], c)
    else:
        for k in ONLINE:
            data[k]["notes"].append("no_timing_csv")
    base = root / "timebase.csv"
    if base.exists():
        pairs = index((v for v in rows(base) if v["suite"] != "repeat4"),
                      ("suite", "run"), [k[1:] for k in ONLINE], base)
        for k in ONLINE:
            t = pairs[k[1:]]
            require(int(t["paired"]) == data[k]["gravity_samples"] and
                    0 <= int(t["max_pair_delta_ns"]) <= 2000, (k, base))
    else:
        for k in ONLINE:
            data[k]["notes"].append("no_timebase_csv")


def load(path):
    p = Path(path)
    if p.is_dir():
        p = p / "replays.csv" if (p / "replays.csv").exists() else p / "tables" / "replays.csv"
    root = p.parent.parent if p.parent.name == "tables" else p.parent
    cert = root / "cert" if (root / "cert").is_dir() else root
    data = index(rows(p), ("recording", "suite", "run"), ALL, p)
    first = data[ALL[0]]
    for field in ("revision", "library"):
        require(first[field] and all(r[field] == first[field] for r in data.values()), (p, field))
    rev = re.search(r"v1\.(\d+)\.", first["revision"])
    cpu = root / ("cpu1%s.csv" % rev[1] if rev else "cpu.csv")
    samples = index(rows(cpu), ("run",), [(k[2],) for k in SINGLE], cpu) if cpu.exists() else {}
    for k, r in data.items():
        folder = cert / k[1] / k[2]
        r["notes"] = []
        for m, scope in SCOPES.items():
            if k not in scope:
                r.pop(m, None)
        for m in COMMON + (LIVE if k in ONLINE else []):
            r[m] = number(r[m], m)
        conditions(r, k, folder)
        if k in SINGLE:
            if not samples:
                r["notes"].append("no_single_cpu_csv")
                continue
            s = samples[k[2],]
            r["cpu_samples"] = number(s["samples"], "cpu_samples")
            r["sampled_cpu_s"] = number(s["last_cpu_s"], "sampled_cpu_s")
            r["sample_span_s"] = number(s["span_s"], "sample_span_s")
            require(s["mapped_lib"] == r["library"] and r["cpu_samples"] >= 2
                    and r["sampled_cpu_s"] >= 0 and r["sample_span_s"] > 0, (k, cpu))
            if abs(number(s["peak_mib"], "peak_mib") - r["hwm_mib"]) > .002:
                r["notes"].append("sample_peak_differs_from_hwm")
        if k in ONLINE:
            n, sec = r["raw_log_intervals_n"], r["active_cpu_seconds"]
            busy = r["active_cpu_seconds_ge_95"]
            require(n == r["raw_samples"] - 1 == r["raw_log_intervals_valid"] + r["raw_log_intervals_nonpositive"]
                    and r["raw_log_intervals_over_500ms"] <= r["raw_log_intervals_valid"]
                    and sec > 0 and 0 <= r["active_cpu_longest_ge_95_s"] <= busy <= sec, (k, p))
            r["busy_ge95_pct"] = 100 * busy / sec
            if r["active_cpu_largest_sampling_gap_s"] > 1:
                r["notes"].append("cpu_sample_gap_gt1s")
            delivery(r, folder / "delivery.json")
    check_timing(root, data)
    return data


def compare(a, b):
    paired, groups, eligible = [], [], set()
    fields = "revision library config cpus player lidar_input imu_input host bag_sha mode flags review_flags".split()
    for k in ALL:
        x, y = a[k], b[k]
        changed = [f for f in fields[3:10] if x.get(f) != y.get(f)]
        notes = ["%s_%s" % (label, n) for label, r in (("a", x), ("b", y)) for n in r["notes"]]
        if x["config"] != y["config"]:
            if k in ONLINE:
                notes.append("online_config_hash_diff_verify_runtime_paths")
            else:
                changed.append("config")
        if x["raw_samples"] != y["raw_samples"] or x["gravity_samples"] != y["gravity_samples"]:
            notes.append("output_counts_changed")
        if not changed:
            eligible.add(k)
        p = dict(zip(("recording", "suite", "run"), k))
        p.update(comparable=int(not changed), excluded_by="+".join(changed), warnings="+".join(notes))
        for m in fields + list(SCOPES):
            p[m + "_a"], p[m + "_b"] = x.get(m), y.get(m)
            if m in SCOPES:
                p[m + "_delta"] = y[m] - x[m] if not changed and m in x and m in y else None
        paired.append(p)
    for name, keys in GROUPS.items():
        for m, scope in SCOPES.items():
            expected = [k for k in keys if k in scope]
            if not expected:
                continue
            valid = [k for k in expected if k in eligible and m in a[k] and m in b[k]]
            weight = WEIGHTS.get(m)
            method = "weighted_by_" + weight if weight else "sum" if m in SUM else "median"
            entry = dict(group=name, metric=m, method=method, expected_pairs=len(expected),
                         comparable_pairs=sum(k in eligible for k in expected), used_pairs=len(valid))
            for label, table in (("a", a), ("b", b)):
                values = [table[k][m] for k in valid]
                weights = [table[k][weight] if weight else 1 for k in valid]
                den = entry["den_" + label] = sum(weights)
                if weight:
                    value = sum(v*w for v, w in zip(values, weights)) / den if den else None
                else:
                    value = (sum if m in SUM else median)(values) if values else None
                entry[label] = value
                entry["max_" + label] = max(values, default=None)
            diffs = [b[k][m] - a[k][m] for k in valid]
            delta = entry["b"] - entry["a"] if valid else None
            entry.update(delta=delta, delta_pct=100*delta/entry["a"] if entry["a"] else None,
                         median_pair_delta=median(diffs) if diffs else None,
                         min_pair_delta=min(diffs, default=None), max_pair_delta=max(diffs, default=None))
            groups.append(entry)
    return paired, groups


def write(path, result):
    with path.open("x", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(result[0]), lineterminator="\n")
        w.writeheader()
        for r in result:
            w.writerow({k: round(v, 8) if isinstance(v, float) else v for k, v in r.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path, help="New directory for resource_pairs.csv and resource_groups.csv")
    mode.add_argument("--check-only", action="store_true", help="Check inputs and print coverage without writing")
    args = parser.parse_args()
    try:
        paired, groups = compare(load(args.baseline), load(args.candidate))
        first = paired[0]
        print(first["revision_a"], "->", first["revision_b"], "comparable", sum(p["comparable"] for p in paired), "/14")
        if first["library_a"] == first["library_b"]:
            print("WARNING same library hash on both sides")
        for p in paired:
            if p["excluded_by"] or p["warnings"]:
                print("WARNING", p["suite"], p["run"], "exclude=" + p["excluded_by"], p["warnings"])
        for r in groups:
            if r["group"] == "all" and r["metric"] in (
                    "hwm_mib", "sampled_cpu_s", "active_cpu_mean_cores_percent",
                    "pose_monotonic_p99_ms", "pose_monotonic_max_ms", "late_accepted_pct"):
                print(r["metric"], r["method"], "%d/%d" % (r["used_pairs"], r["expected_pairs"]),
                      r["a"], "->", r["b"], "den", r["den_a"], r["den_b"])
        if args.out:
            args.out.mkdir(parents=True, exist_ok=False)
            write(args.out / "resource_pairs.csv", paired)
            write(args.out / "resource_groups.csv", groups)
    except (OSError, KeyError, ValueError, TypeError, csv.Error) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
