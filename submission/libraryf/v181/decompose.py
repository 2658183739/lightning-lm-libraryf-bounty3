#!/usr/bin/env python3
"""Independent comparison on an uninterrupted route. No fit or endpoint alignment."""
import argparse
import bisect
import csv
import gzip
import json
import math
from pathlib import Path

from inspect_height import inspect, logged, poses, project, rotate, route_guard


def decompose(run):
    route = route_guard.load_route(run)
    levels = list(logged(run / "details.gz", []))
    if any(v[-1] for v in levels):
        raise ValueError("this control requires a single height anchor")
    projection = project(route, poses(run, route), levels)
    raw, up = [], []
    with gzip.open(run / "details.gz", "rt", errors="replace") as f:
        for line in f:
            if "Odometry sample " in line:
                r = list(map(float, line.split("Odometry sample ", 1)[1].split()))
                raw.append(r[:4])
            if "Gravity odometry " in line:
                r = list(map(float, line.split("Gravity odometry ", 1)[1].split()))
                up.append(r[-3:])
    route_guard.validate(raw)
    if len(up) != len(levels):
        raise ValueError("incomplete gravity log")

    def align(src, dst):
        times = [p[0] for p in src]
        for p in dst:
            j = bisect.bisect_left(times, p[0] - route_guard.TOL)
            if j == len(times) or abs(times[j] - p[0]) > route_guard.TOL:
                raise ValueError("missing paired sample")
            yield j

    def cumulative(path, directions):
        total = 0.
        yield total
        for k in range(1, len(path)):
            d = [a-b for a,b in zip(path[k][1:], path[k-1][1:])]
            total += math.fsum(x*y for x,y in zip(d, directions[k]))
            yield total

    raw = [raw[j] for j in align(raw, levels)]
    keys = list(align(levels, route))
    continuous = list(cumulative(raw, up))
    sparse = list(cumulative([raw[j] for j in keys], [up[j] for j in keys]))
    lev = [levels[j][1] - levels[keys[0]][1] for j in keys]
    fixed = rotate(next(poses(run, route)), levels[keys[0]][2])
    first_only = list(cumulative(route, [fixed] * len(keys)))
    projected = [continuous[j]-continuous[keys[0]] for j in keys]
    raw_dz = raw[keys[-1]][3] - raw[keys[0]][3]
    map_dz = route[-1][3] - route[0][3]
    maximum = lambda xs: max(abs(a-b) for a,b in zip(xs, lev))
    return dict(samples=len(raw), keyframes=len(keys), max_dt_s=projection["max_dt_s"],
                raw_dz_m=raw_dz, map_dz_m=map_dz, level_dz_m=lev[-1],
                map_minus_raw_m=map_dz-raw_dz, raw_minus_level_m=raw_dz-lev[-1],
                native_peak_m=projection["native_peak_m"],
                initial_axis_peak_m=maximum(first_only),
                integrated_raw_peak_m=maximum(projected), sampled_raw_peak_m=maximum(sparse),
                projected_map_m=projection["vertical_map_m"],
                gravity_peak_m=projection["gravity_peak_m"],
                gravity_drift_m=projection["gravity_drift_m"])


def collect(root, output):
    rows = []
    for mode in ("library", "library-live", "single", "workstation", "repeat1", "repeat4"):
        runs = json.loads((root / mode / "qualification.json").read_text())["rows"]
        for data in runs:
            run = root / mode / data["run"]
            rows.append(dict(test=mode+"/"+data["run"], **inspect(run)))
    if len(rows) != 16 or len({row["test"] for row in rows}) != 16:
        raise ValueError("incomplete suite")
    with output.open("x", encoding="utf8", newline="") as out:
        w = csv.DictWriter(out, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("path", type=Path)
    cli.add_argument("--suite-csv", type=Path, help="audit the full official/ replay tree")
    args = cli.parse_args()
    if args.suite_csv:
        collect(args.path, args.suite_csv)
    else:
        print(json.dumps(decompose(args.path), allow_nan=False, indent=2))
