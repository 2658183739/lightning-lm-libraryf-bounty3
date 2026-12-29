#!/usr/bin/env python3
"""Split sampled online process high-water marks at the last received pose."""
import argparse
import csv
import gzip
from pathlib import Path

RUNS = ("workstation/online-1", "repeat1/online-1", "workstation/online-4",
        "repeat4/online-4", "library-live/online-4")


def measure(version, root):
    for run in RUNS:
        folder = root / run
        with gzip.open(folder / "observations.csv.gz", "rt") as fh:
            host = [int(r["host_ns"]) for r in csv.DictReader(fh)]
        with (folder / "cpu.csv").open() as fh:
            samples = [(int(r["monotonic_ns"]), int(r["peak_kib"])) for r in csv.DictReader(fh)]
        if not host or any(x >= y for x, y in zip(host, host[1:])):
            raise ValueError("nonincreasing subscriber clock for " + run)
        if not samples or any(rss <= 0 for _, rss in samples) or any(
                x[0] >= y[0] for x, y in zip(samples, samples[1:])):
            raise ValueError("invalid process or clock sequence for " + run)
        t = host[-1]
        before = [(clock, rss) for clock, rss in samples if clock <= t]
        # The sampled peak_kib can decrease between reads. Use the maximum
        # observed in each prefix, not the value at the final sample.
        total = max(rss for _, rss in samples)
        if not before or samples[-1][0] <= t or before[-1][0] < host[0]:
            raise ValueError("insufficient coverage for " + run)
        during = max(rss for _, rss in before)
        first = next(clock for clock, rss in samples if rss == total)
        yield dict(version=version, suite=run.split("/")[0], run=run.split("/")[1],
                   n=len(host), poses_hwm_mib=round(during / 1024, 3),
                   sample_age_ms=round((t-before[-1][0])/1e6, 3),
                   whole_hwm_mib=round(total/1024, 3),
                   after_increment_mib=round((total-during)/1024, 3),
                   first_peak_minus_last_pose_s=round((first-t)/1e9, 3),
                   end_minus_last_pose_s=round((samples[-1][0]-t)/1e9, 3))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("old_official", type=Path)
    parser.add_argument("new_official", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    rows = [*measure(178, args.old_official), *measure(179, args.new_official)]
    with args.output.open("x", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
