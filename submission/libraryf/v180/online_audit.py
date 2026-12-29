"""Join independent subscriber, process and mapping clocks by sensor stamp, never by row number alone."""
import argparse
import csv
import gzip
import hashlib
import json
from pathlib import Path

import numpy as np
import memory_phases


def seconds(line):
    hh, mm, ss = line.split()[1].split(":")
    return int(hh) * 3600 + int(mm) * 60 + float(ss)


def measure(version, mode, base):
    suite = base / "library-live"
    name = "library-live/online-4"
    folder = base / name
    memory_phases.RUNS = (name,)
    m, = memory_phases.measure(version, base)
    env = json.loads((suite/"qualification.json").read_text())["environment"]
    if (env["library"] != (suite/"lib.sha256").read_text().split()[0] or
            env["runtime"] != hashlib.sha256((suite/"runtime.sha256").read_bytes()).hexdigest()):
        raise ValueError("Source / library mismatch")
    player, delivery, run, summary = (json.loads((folder/(k+".json")).read_text())
                                      for k in ("player", "delivery", "run", "summary"))
    if run["exit"] or run["player_exit"] or run["cpus"] != [0, 1, 2, 3]:
        raise ValueError("Run or affinity mismatch")
    if run["input_counts"] != [11098, 213167] or summary["worker"] != run["input_counts"]:
        raise ValueError("Incomplete sensor input")
    with gzip.open(folder/"observations.csv.gz", "rt") as f:
        obs = [(int(r["host_ns"]), int(r["sensor_ns"])) for r in csv.DictReader(f)]
    arrivals, stamps = np.asarray(obs).T
    intervals = np.diff(arrivals)/1e6
    worst = intervals.argmax()
    if (delivery["delivered"] != len(obs) or abs(intervals[worst]-delivery["monotonic_max_ms"]) > .001
            or np.any(np.diff(stamps) <= 0)):
        raise ValueError("Inconsistent subscription")
    h = hashlib.sha256()
    rows = []
    pending, grid = None, 0
    with gzip.open(folder/"details.gz", "rt", errors="replace") as f:
        for l in f:
            if "Odometry sample " in l:
                if pending is not None:
                    raise ValueError("Unpaired odometry")
                sample = l.split("Odometry sample ", 1)[1]
                h.update(sample.encode())
                pending = seconds(l), float(sample.split()[0])
            elif "[ mapping ]:" in l:
                t0, sensor = pending
                dt = (seconds(l)-t0) % 86400
                prev, grid = grid, int(l.split("Map grid num: ")[1].split()[0])
                rows.append((sensor, dt*1e3, prev, grid))
                pending = None
    if len(rows) != len(obs) or np.max(np.abs(stamps / 1e9 - np.array(rows)[:, 0])) > .00001:
        raise ValueError("Log/subscription stamp mismatch")
    # This is an observed bracket around map maintenance. It also includes
    # scheduling delays, and is not a CPU timer of the hash table alone.
    crossings = [ms for _, ms, prev, grid in rows if prev <= 262144*.6 < grid]
    if len(crossings) != 1:
        raise ValueError("Ambiguous grid crossing")
    return dict(mode=mode, **m, subscriber_p99_ms=delivery["monotonic_p99_ms"],
                subscriber_max_ms=delivery["monotonic_max_ms"], over_500ms=delivery["over_500ms"],
                missing=delivery["missing"], extra=delivery["extra"], invalid=delivery["invalid"],
                sensor_at_max_ms=delivery["sensor_at_max_ms"], index_at_max=int(worst),
                map_at_max_ms=round(rows[worst][1], 3), cross_ms=round(crossings[0], 3),
                player_late_p99_ms=round(player["late_p99_ms"], 3),
                player_late_max_ms=round(player["late_max_ms"], 3), raw_sha=h.hexdigest(),
                runtime=env["runtime"], library=env["library"])


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for k in ("previous", "candidate", "out"):
        p.add_argument(k, type=Path)
    opts = p.parse_args()
    rows = [measure(179, "suite", opts.previous/"official"), measure(180, "suite", opts.candidate/"official")]
    rows.extend(measure(180, mode, opts.candidate/"profile"/mode) for mode in ("default", "arena2"))
    with opts.out.open("x", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
