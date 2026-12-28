#!/usr/bin/env python3
"""Pair bench173.py measurements without loading binaries or running ROS.

python -B paired_resources.py --mode parallel --out concurrent_stats ABBA [swapped]
python -B paired_resources.py --mode serial --out serial_stats ABBA [swapped]

Each positional directory contains inputs.csv and runs.csv. The first round
defines A (reference) and B (candidate). In an optional second round the two
panel arguments MUST have been exchanged. Order is inferred from the recorded
panel paths and binary hashes, never from the directory names. Times and CPU
numbers are checked within each round. The input format has no host identifier.

pairs.csv compares slots 1/2 and 3/4 separately for each test and CPU.
summary.csv reports means, percent change of means and the range of signed
paired differences. Every delta is B minus A. Higher counts are regressions,
opposed counts have sign opposite to the aggregate delta (zero has no sign).
Peak MiB is per process, never summed across processes. Overlap is the shared
three-process interval divided by each process's elapsed time, blank in serial.
Use --allow-pose-change only to compare different algorithms. Poses must still
repeat exactly within each version. Inputs, frames and CPU groups must match.
"""
import argparse
import csv
import math
from pathlib import Path
import re
from statistics import mean


CASES = ("drop6", "imu6", "clean")
RUNS = ("1-A", "2-B", "3-B", "4-A")
PROGRAM = "runner test config masks shape exe runtime loopback bag".split()
VERSION = "library src relock".split()
METRICS = ("cpu_s", "wall_s", "peak_mib")
INPUT = ["version", "panel", "cwd", "cpus", "domain"] + VERSION + PROGRAM
SAMPLE = ("run test cpu domain scheduling pid cpu_process_s peak_kib elapsed start_ns "
          "end_ns pose_sha256 omp_num omp_limit frames omitted mask sequence config exe").split() + VERSION


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read(path, fields, count):
    with path.open(encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        header = reader.fieldnames or []
        missing = set(fields) - set(header)
        require(not missing and len(header) == len(set(header)),
                f"{path}: duplicate columns or missing {sorted(missing)}")
        rows = list(reader)
    require(len(rows) == count, f"{path}: expected {count} rows, found {len(rows)}")
    for i, row in enumerate(rows, 2):
        require(None not in row and None not in row.values(), f"{path}:{i}: malformed row")
    return rows


def same(a, b, keys, label):
    for key in keys:
        require(a[key] == b[key], f"{label}: mismatch in {key}")


def digests(row, keys, label):
    for key in keys:
        require(re.fullmatch("[0-9a-f]{64}", row[key]), f"{label}: invalid {key} digest")


def load_round(folder, mode, first=None):
    entries = read(folder / "inputs.csv", INPUT, 2)
    versions = {r["version"]: r for r in entries}
    require(set(versions) == {"A", "B"}, f"{folder}: expected inputs A and B")
    a, b = versions["A"], versions["B"]
    require(a["library"] != b["library"] and a["panel"] != b["panel"],
            f"{folder}: expected distinct versions")
    same(a, b, PROGRAM + ["cwd", "cpus", "domain"], folder)
    for name, entry in versions.items():
        require(entry["panel"] and entry["cwd"], f"{folder}: missing panel or cwd")
        digests(entry, VERSION + PROGRAM, folder)
        if first:
            expected = first["B" if name == "A" else "A"]
            same(entry, expected, VERSION + PROGRAM + ["panel", "cwd", "cpus"],
                 f"{folder} input {name} must match swapped first-round version")
    cpus = [int(s) for s in a["cpus"].split(",")]
    base = int(a["domain"])
    parallel = mode == "parallel"
    require(len(set(cpus)) == len(cpus) == (3 if parallel else 1) and min(cpus) >= 0,
            f"{folder}: wrong CPU group for {mode}")
    require(0 <= base <= 230, f"{folder}: invalid ROS domain")
    fields = SAMPLE + (["overlap_s", "fraction"] if parallel else [])
    raw = read(folder / "runs.csv", fields, 12)
    samples = {(r["run"], r["test"]): r for r in raw}
    require(set(samples) == {(run, test) for run in RUNS for test in CASES},
            f"{folder}: duplicate, missing or unexpected runs")
    actual = {v["library"]: key for key, v in (first or versions).items()}
    previous_end = 0
    for run in RUNS:
        batch = [samples[run, test] for test in CASES]
        for i, row in enumerate(batch):
            label = f"{folder}/{run}/{row['test']}"
            same(row, versions[run[-1]], VERSION + ["config", "exe"], label)
            row["version"] = actual[row["library"]]
            require(int(row["cpu"]) == cpus[i % len(cpus)] and int(row["domain"]) == base + i,
                    f"{label}: changed CPU or ROS domain")
            require(row["scheduling"] == "profile" and row["omp_num"] == row["omp_limit"] == "1",
                    f"{label}: changed scheduling or threads")
            digests(row, ["pose_sha256", "sequence"], label)
            if row["test"] == "clean":
                require(row["mask"] == "" and int(row["omitted"]) == 0, f"{label}: masked clean")
            else:
                digests(row, ["mask"], label)
                require(int(row["omitted"]) > 0, f"{label}: missing omissions")
            require(int(row["frames"]) > 5 and int(row["pid"]) > 0, f"{label}: invalid frames or PID")
            start, end = int(row["start_ns"]), int(row["end_ns"])
            row.update(start=start, end=end, cpu_s=float(row["cpu_process_s"]),
                       wall_s=float(row["elapsed"]), peak_mib=int(row["peak_kib"]) / 1024)
            require(all(math.isfinite(row[k]) and row[k] > 0 for k in METRICS)
                    and previous_end <= start < end
                    and abs((end-start)/1e9 - row["wall_s"]) <= 0.00000051,
                    f"{label}: inconsistent timing or invalid resource value")
        if parallel:
            overlap = (min(r["end"] for r in batch) - max(r["start"] for r in batch)) / 1e9
            require(overlap > 0 and len({r["pid"] for r in batch}) == 3,
                    f"{folder}/{run}: missing three-way overlap or repeated PID")
            for r in batch:
                frac = overlap / r["wall_s"]
                require(abs(float(r["overlap_s"])-overlap) <= 0.00000051
                        and abs(float(r["fraction"])-frac) <= 0.00000051,
                        f"{folder}/{run}: invalid overlap")
                r["overlap"] = round(frac, 6)
        else:
            order = batch if run in RUNS[:2] else batch[::-1]
            require(all(x["end"] <= y["start"] for x, y in zip(order, order[1:])),
                    f"{folder}/{run}: serial order or overlap mismatch")
            for r in batch:
                require(not r.get("fraction") and not r.get("overlap_s"),
                        f"{folder}/{run}: unexpected serial overlap fields")
                r["overlap"] = ""
        previous_end = max(r["end"] for r in batch)
    return versions, samples


def analyze(folders, mode, allow_pose_change=False):
    require(len(folders) in (1, 2), "supply one ABBA round and optionally one swapped round")
    versions, first = load_round(folders[0], mode)
    rounds = [first]
    if len(folders) == 2:
        rounds.append(load_round(folders[1], mode, versions)[1])
    pairs, summary = [], []
    for test in CASES:
        rows = [samples[run, test] for samples in rounds for run in RUNS]
        ref = rows[0]
        for r in rows:
            same(r, ref, ("cpu", "frames", "mask", "omitted", "sequence"), test)
        for name in ("A", "B"):
            require(len({r["pose_sha256"] for r in rows if r["version"] == name}) == 1,
                    f"{test}: nonrepeatable poses within version {name}")
        equal = ref["pose_sha256"] == rows[1]["pose_sha256"]
        require(equal or allow_pose_change, f"{test}: different poses across versions")
        common = dict(mode=mode, test=test, cpu=ref["cpu"], cpu_group=versions["A"]["cpus"],
                      frames=ref["frames"], poses_equal=int(equal),
                      panel_a=versions["A"]["panel"], panel_b=versions["B"]["panel"],
                      library_a=ref["library"], library_b=rows[1]["library"])
        group = []
        for i in range(0, len(rows), 2):
            x, y = rows[i:i+2]
            a, b = sorted((x, y), key=lambda r: r["version"])
            require(a["version"] + b["version"] == "AB", f"{test}: unpaired versions")
            pair = dict(**common, round=i//4+1, pair=i//2+1, order=x["version"] + y["version"],
                        run_a=a["run"], run_b=b["run"], domain=a["domain"],
                        mask=a["mask"], omitted=a["omitted"], sequence=a["sequence"],
                        pose_a=a["pose_sha256"], pose_b=b["pose_sha256"],
                        overlap_a=a["overlap"], overlap_b=b["overlap"])
            for k in METRICS:
                pair[k+"_a"], pair[k+"_b"] = a[k], b[k]
                pair[k+"_delta"] = round(b[k] - a[k], 9)
                pair[k+"_pct"] = round(100 * (b[k]/a[k]-1), 6)
            group.append(pair)
        pairs.extend(group)
        s = dict(**common, rounds=len(rounds), pairs=len(group),
                 ab_pairs=sum(p["order"] == "AB" for p in group),
                 ba_pairs=sum(p["order"] == "BA" for p in group))
        for side in ("a", "b"):
            v = [p["overlap_"+side] for p in group]
            s["overlap_mean_"+side] = round(mean(v), 6) if mode == "parallel" else ""
            s["overlap_min_"+side] = min(v) if mode == "parallel" else ""
        for k in METRICS:
            a, b = (mean(p[k+"_"+side] for p in group) for side in ("a", "b"))
            d = [p[k+"_delta"] for p in group]
            delta = round(mean(d), 9)
            s[k+"_mean_a"], s[k+"_mean_b"] = round(a, 9), round(b, 9)
            s[k+"_delta"], s[k+"_pct"] = delta, round(100 * (b/a-1), 6)
            s[k+"_delta_min"], s[k+"_delta_max"] = min(d), max(d)
            s[k+"_higher_n"] = sum(v > 0 for v in d)
            s[k+"_lower_n"] = sum(v < 0 for v in d)
            s[k+"_opposed_n"] = sum(v * delta < 0 for v in d)
        summary.append(s)
    return pairs, summary


def main():
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("rounds", type=Path, nargs="+", metavar="ROUND")
    cli.add_argument("--mode", required=True, choices=("parallel", "serial"))
    cli.add_argument("--out", type=Path, required=True, help="new output directory")
    cli.add_argument("--allow-pose-change", action="store_true", help="allow repeatable cross-version pose changes")
    args = cli.parse_args()
    try:
        tables = analyze(args.rounds, args.mode, args.allow_pose_change)
        args.out.mkdir(parents=True, exist_ok=False)
        for name, rows in zip(("pairs.csv", "summary.csv"), tables):
            with (args.out/name).open("x", encoding="utf-8", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
                writer.writeheader()
                writer.writerows(rows)
        print(f"{args.mode}: {len(tables[0])} pairs, {len(tables[1])} tests in {args.out}")
    except (ValueError, OSError, csv.Error, OverflowError) as exc:
        cli.error(str(exc))


if __name__ == "__main__":
    main()
