#!/usr/bin/env python3
"""Audit run configuration, cadence, and delivery drift without assuming a common clock origin."""
import csv
import gzip
import hashlib
import json
import re
import sys
from pathlib import Path


def load(p):
    with p.open() as h:
        return json.load(h)


def check(a, b):
    clean = lambda body: re.sub(rb"/field_replay_[0-9]+/", b"/field_replay_PID/", body)
    for version, root in (("v172", a), ("v173", b)):
        cases = ["workstation/online-4", "workstation/online-1", "library-live/online-4"]
        if root == b:
            cases.extend(["repeat4/online-4", "repeat1/online-1"])
        for case in cases:
            folder = root / case
            ref = a / re.sub("^repeat[14]/", "workstation/", case)
            origin = (ref / "run.yaml").read_bytes()
            conf = (folder / "run.yaml").read_bytes()
            digest = hashlib.sha256(conf).hexdigest()
            if digest != load(folder / "run.json")["config_sha256"] or clean(origin) != clean(conf):
                raise ValueError(f"Config mismatch in {folder}")
            delivered = load(folder / "delivery.json")
            with gzip.open(folder / "observations.csv.gz", "rt") as src:
                data = [(int(o["host_ns"]), int(o["sensor_ns"])) for o in csv.DictReader(src)]
            if len(data) != delivered["delivered"] or len(data) < 2:
                raise ValueError(f"Incomplete delivery evidence in {folder}")
            dt = [(t - prev, s - last) for (prev, last), (t, s) in zip(data, data[1:])]
            if any(min(pair) <= 0 for pair in dt):
                raise ValueError(f"Non-monotonic arrival or sensor time in {folder}")
            lag = [(t - data[0][0]) - (s - data[0][1]) for t, s in data]
            max_i = max(range(len(dt)), key=lambda i: dt[i][0])
            if abs(dt[max_i][0] / 1e6 - delivered["monotonic_max_ms"]) > .001:
                raise ValueError(f"Peak mismatch in {folder}")
            ms = lambda value: round(value / 1e6, 3)
            yield dict(version=version, case=case, config=digest,
                       normalized_config=hashlib.sha256(clean(conf)).hexdigest(),
                       count=len(data), late_over500=sum(t-s > 500000000 for t,s in dt),
                       worst_at_s=round((data[max_i+1][1] - data[0][1])/1e9, 3),
                       gap_ms=ms(dt[max_i][0]), sensor_dt_ms=ms(dt[max_i][1]),
                       min_rel_ms=ms(min(lag)), max_rel_ms=ms(max(lag)),
                       range_ms=ms(max(lag)-min(lag)), last_rel_ms=ms(lag[-1]))


if __name__ == "__main__":
    records = list(check(*map(Path, sys.argv[1:])))
    writer = csv.DictWriter(sys.stdout, fieldnames=list(records[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(records)
