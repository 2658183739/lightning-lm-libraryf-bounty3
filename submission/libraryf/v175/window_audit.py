"""Read only. Report kit wall bins alongside independent subscriber time bins."""
import argparse
import bisect
import csv
import gzip
import json
import sys
from pathlib import Path

def audit(run, out):
    player = json.loads((run / "player.json").read_text(encoding="utf8"))
    with (run / "windows.csv").open(newline="") as f:
        windows = list(csv.DictReader(f))
    with gzip.open(run / "observations.csv.gz", "rt", newline="") as f:
        pairs = [tuple(map(int, r.values())) for r in csv.DictReader(f)]
    arrival, sensor, _ = zip(*pairs)
    for stream in (arrival, sensor):
        if any(b <= a for a, b in zip(stream, stream[1:])):
            raise ValueError("nonmonotonic subscriber stream")
    start = player["start_monotonic"]
    stop = min(len(windows) - 1, int(player["duration"] // 10))
    if stop <= 1:
        raise ValueError("no interior windows")
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(("start_s", "kit_wall_count", "arrival_count", "first_sensor_offset_s",
                     "last_sensor_offset_s", "arrival_gap_max_ms"))
    for i in range(1, stop):
        if float(windows[i]["start_s"]) != i * 10:
            raise ValueError("unexpected kit window")
        a, b = (bisect.bisect_left(arrival, start + k * 10**10) for k in (i, i + 1))
        span = (round((sensor[a] - sensor[0]) * 1e-9, 6),
                round((sensor[b - 1] - sensor[0]) * 1e-9, 6)) if b > a else ("", "")
        gaps = [(arrival[j] - arrival[j - 1]) * 1e-6 for j in range(max(1, a), b)]
        writer.writerow((10 * i, int(windows[i]["corrections"]), b - a, *span,
                         round(max(gaps), 3) if gaps else ""))

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    audit(parser.parse_args().run, sys.stdout)
