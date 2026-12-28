"""Attribute common-sample vertical differences to the pre-gap and in-gap parts.

The unmasked run is a consistency reference, not surveyed ground truth.
Reads the original M20 db3 and the single-core run directory. No bag copy.
"""
import argparse
import csv
import gzip
from pathlib import Path
import sqlite3
import struct

import numpy as np


def imu_clock(bag):
    with sqlite3.connect(bag.resolve().as_uri() + "?mode=ro", uri=True) as db:
        # The supplied M20 kit stores message id and topic id, not row indices.
        topic = db.execute("SELECT type FROM topics WHERE id=2").fetchone()
        if topic != ("sensor_msgs/msg/Imu",):
            raise ValueError("Expected the M20 recording with IMU on topic id 2")
        times = []
        for i, header in db.execute("SELECT id,substr(data,1,12) FROM messages WHERE topic_id=2"):
            if header[:2] != b"\x00\x01":
                raise ValueError("Expected ROS 2 little-endian CDR")
            sec, nsec = struct.unpack("<iI", header[4:])
            if not 0 <= nsec < 10**9:
                raise ValueError("Invalid IMU header")
            times.append((i, sec, nsec))
    times.sort(key=lambda r: r[1:])
    ids, sec, nsec = np.asarray(times, dtype=np.int64).T
    clock = sec + 1e-9 * nsec
    if not np.all(np.diff(clock) > 0):
        raise ValueError("Non-increasing IMU time")
    return ids, clock


def odometry(single, case):
    rows = []
    with gzip.open(single / (case + "-1") / "details.gz", "rt", errors="replace") as f:
        for line in f:
            _, key, fields = line.partition("Odometry sample ")
            if key:
                v = fields.split()
                rows.append((float(v[0]), float(v[3])))
    samples = np.array(rows)
    if len(rows) < 2 or not np.isfinite(samples).all() or not np.all(np.diff(samples[:, 0]) > 0):
        raise ValueError("Missing or invalid native odometry for " + case)
    return samples


def common(reference, run):
    j = np.searchsorted(run[:, 0], reference[:, 0]).clip(1, len(run) - 1)
    j -= abs(run[j-1, 0] - reference[:, 0]) < abs(run[j, 0] - reference[:, 0])
    i = np.flatnonzero(abs(run[j, 0] - reference[:, 0]) <= .0002)
    if len(i) == 0 or len(set(j[i])) != len(i):
        raise ValueError("Odometry timestamp match is empty or ambiguous")
    return reference[i, 0], run[j[i], 1] - reference[i, 1]


def partition(case, stamps, missing, times, errors):
    starts = np.flatnonzero(missing & ~np.r_[False, missing[:-1]])
    stops = np.flatnonzero(missing & ~np.r_[missing[1:], False]) + 1
    for block, (left, right) in enumerate(zip(starts, stops)):
        lo = np.searchsorted(times, stamps[left])
        hi = np.searchsorted(times, stamps[right]) if right < len(stamps) else len(times)
        # No interpolation across missing samples. No predecessor is not zero.
        lead = stamps[left] - times[lo-1] if lo else None
        prev = errors[lo-1] if lead is not None and lead <= .25 else None
        for i in range(lo, hi):
            yield (case, block, times[i] - times[0], lead, prev, errors[i],
                   None if prev is None else errors[i] - prev)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("single", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    ids, ts = imu_clock(args.bag)
    ref = odometry(args.single, "offline")
    rows = []
    for case in ("imu2", "imu6"):
        mask = np.loadtxt(args.single / "kit/masks" / (case[-1] + ".txt"), dtype=np.int64, ndmin=2)
        dropped = mask[mask[:, 1] == 2, 0]
        missing = np.isin(ids, dropped)
        if not len(dropped) or missing.sum() != len(dropped):
            raise ValueError("M20 mask does not match recorded IMU messages")
        t, err = common(ref, odometry(args.single, case))
        group = list(partition(case, ts, missing, t, err))
        if not group:
            raise ValueError("No observed samples inside the missing spans")
        valid = [row for row in group if row[4] is not None]
        large = [row for row in valid if abs(row[5]) > .30]
        total = int(np.count_nonzero(missing & ~np.r_[False, missing[:-1]]))
        print(case, "blocks", total, "observed", len({r[1] for r in group}),
              "samples", len(group), "with predecessor", len(valid),
              "already above 30 cm", sum(abs(r[4]) > .30 for r in large), "/", len(large))
        rows.extend(group)
    with args.output.open("x", encoding="utf-8", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow("case block time_s lead_s before_z signed_z delta_z".split())
        writer.writerows(rows)


if __name__ == "__main__":
    main()
