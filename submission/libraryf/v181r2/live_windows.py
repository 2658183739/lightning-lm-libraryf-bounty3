"""Count full monotonic subscriber windows. Missing kit wall windows stay blank."""
import argparse
import bisect
import csv
import gzip
import json
from pathlib import Path


def collect(root):
    player = json.loads((root / "player.json").read_text())
    with gzip.open(root / "observations.csv.gz", "rt") as stream:
        obs = list(csv.DictReader(stream))
    host = [int(r["host_ns"]) for r in obs]
    sensor = [int(r["sensor_ns"]) for r in obs]
    if not all(r["pose_valid"] == "1" for r in obs) or any(a >= b for a, b in zip(host, host[1:])):
        raise ValueError("invalid pose stream or nonmonotonic arrival")
    with (root / "windows.csv").open() as f:
        kit = {}
        for r in csv.DictReader(f):
            t = int(r["start_s"])
            if t in kit:
                raise ValueError(("duplicate kit window", t))
            kit[t] = int(r["corrections"])
    start = int(player["start_monotonic"])
    for i in range(1, int(player["duration"] // 10)):
        a, b = (bisect.bisect_left(host, start + j * 10**10) for j in (i, i + 1))
        if b <= a or not a:
            raise ValueError(("empty subscriber window or missing predecessor", 10 * i))
        yield (10 * i, kit.get(10 * i, ""), b - a,
               round((sensor[a] - sensor[0]) / 1e9, 6),
               round((sensor[b - 1] - sensor[0]) / 1e9, 6),
               round(max(host[j] - host[j - 1] for j in range(a, b)) / 1e6, 3))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run", type=Path)
    ap.add_argument("output", type=Path)
    args = ap.parse_args()
    rows = list(collect(args.run))
    with args.output.open("x", newline="") as stream:
        out = csv.writer(stream, lineterminator="\n")
        out.writerow("start_s kit_wall_count arrival_count first_sensor_offset_s "
                     "last_sensor_offset_s arrival_gap_max_ms".split())
        out.writerows(rows)
    print("full windows", len(rows), "subscriber minimum", min(r[2] for r in rows),
          "zero wall counts", [r[0] for r in rows if r[1] == 0],
          "missing wall counts", [r[0] for r in rows if r[1] == ""])


if __name__ == "__main__":
    main()
