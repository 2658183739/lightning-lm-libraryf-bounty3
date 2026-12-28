"""Locate pre-existing horizontal error before the five changed returns.

Run after height173.py, which verifies identical prefixes in the two runs.
Use the clean raw trajectory in the same frame as the paired reference.
"""
import csv
import math
from pathlib import Path
import sys

from score import logpath, sample, trace


def drift(panel, event_file):
    clean = trace(logpath(panel, "clean"))[0]
    t0 = clean[0][0]
    with event_file.open(encoding="utf8", newline="") as f:
        events = list(csv.DictReader(f))
    for row in events:
        name, stamp = row["case"], float(row["stamp"])
        trajectory = trace(logpath(panel, name))[0]
        data = []
        for t, x, y, _ in trajectory:
            if t >= stamp - 1.e-5:
                if abs(t-stamp) > 1.e-5:
                    raise ValueError((name, "missing return"))
                break
            ref = sample(clean, t)
            if ref is not None:
                data.append((t-t0, math.dist((x, y), ref[:2])))
        else:
            raise ValueError((name, "no return"))
        if len(data) < 2 or abs(data[-1][0]+t0+float(row["gap_s_173"])-stamp)>1.e-4:
            raise ValueError((name, "unmatched prefix"))
        # Differences of radial errors, not the length of a physical step.
        k = max(range(1, len(data)), key=lambda i: data[i][1]-data[i-1][1])
        result = dict(case=name, n=len(data), before_s=data[-1][0],
                      before_xy_m=data[-1][1], peak_xy_m=max(d for _,d in data),
                      max_rise_s=data[k][0], max_rise_dt=data[k][0]-data[k-1][0],
                      max_rise_m=data[k][1]-data[k-1][1])
        for level in (1, 2, 3, 4):
            result[f"first_{level}m_s"] = next((t for t,d in data if d>=level), "")
        yield {key:round(v,6) if isinstance(v,float) else v for key,v in result.items()}


if __name__ == "__main__":
    data = list(drift(*(Path(v) for v in sys.argv[1:])))
    writer = csv.DictWriter(sys.stdout, list(data[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(data)
