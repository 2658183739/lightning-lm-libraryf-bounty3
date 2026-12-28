"""Recompute the loss130 table from the two recorded CSVs. No SLAM runtime required."""
import csv
import math
from pathlib import Path

root = Path(__file__).resolve().parent
times = []
for name in ("172", "173"):
    with (root / f"landing{name}.csv").open(encoding="utf-8") as f:
        data = [r for r in csv.DictReader(f) if float(r["dt_s"]) >= 0]
    if not data or float(data[0]["dt_s"]) != 0:
        raise ValueError("Missing first post-gap sample")
    t = [float(row["dt_s"]) for row in data]
    if len(data) != 72 or sorted(set(t)) != t or (times and t != times):
        raise ValueError("Incorrect timestamp pairing")
    times = t
    for row in data:
        actual = math.hypot(*(float(row[k]) for k in ("dx", "dy", "dz")))
        if not (abs(float(row["ref_dt_ms"])) <= 5 and abs(actual - float(row["d3"])) < 2e-6):
            raise ValueError("Inconsistent sample")
    writes = [row for row in data if int(row["write"]) == 1]
    print(f"v{name} n={len(t)} tilt={data[0]['tilt_diff_deg']}deg "
          f"first={data[0]['d3']}m at_{t[-1]}s={data[-1]['d3']}m "
          f"first_write={writes[0]['dt_s']}s writes={len(writes)} "
          f"peak_write={max(float(r['d3']) for r in writes)}m")
