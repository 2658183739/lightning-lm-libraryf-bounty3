#!/usr/bin/env python3
"""Flag suspect v1.74 map handoffs. Read one completed run, never modify its map.

Exit 0 = no alert from this check, 1 = quarantine for review, 2 = insufficient
evidence. This is an additional offline check, not a localization guarantee.
"""
import argparse
import gzip
import json
import math
from pathlib import Path
import re
import sys


def numbers(tokens):
    values = list(map(float, tokens))
    if not all(map(math.isfinite, values)):
        raise ValueError("nonfinite evidence")
    return values


def review(lines):
    health = None
    accepted = None
    checked = set()
    for line in lines:
        match = re.search(r"\bWide (coast|decision|holdout) ", line)
        if not match:
            continue
        fields = line[match.end():].split()
        if match[1] == "coast":
            if health is not None or len(fields) != 6 or fields[1:3] != ["lidar", "gaps"] or fields[4] != "elapsed":
                raise ValueError("expected a single sensor summary")
            health = numbers(fields[::3] + [fields[5]])
            continue
        if len(fields) < 3:
            raise ValueError("truncated loop evidence")
        pair = tuple(map(int, fields[:2]))
        if match[1] == "holdout":
            if (len(fields) != 19 or fields[2:10:2] != ["fits", "runner", "forward", "reverse"]
                    or fields[10::3] != ["width_m", "core_fraction", "bias_m"]):
                raise ValueError("invalid holdout evidence")
            numbers(fields[3:10:2] + fields[11:13] + fields[14:16] + fields[17:19])
            checked.add(pair)
        elif fields[2] == "accepted":
            if (pair not in checked or accepted is not None or len(fields) != 13
                    or fields[3:10:2] != ["span_m", "prior_dz_m", "measured_dz_m", "integrated_residual_m"]):
                raise ValueError("accepted loop without unique validation")
            span, _, _, x, y, _ = numbers(fields[4:9:2] + fields[10:])
            if span <= 0:
                raise ValueError("invalid span")
            accepted = math.hypot(x, y) / span
    if health is None or min(health) < 0 or health[2] <= 0:
        raise ValueError("missing or invalid sensor history")
    imu, lidar, elapsed = health
    # Conservative local review criteria. A healthy open trajectory need not
    # close. A successful endpoint fit alone cannot certify interior geometry.
    sustained = max(imu, lidar) >= max(5.0, 0.10 * elapsed)
    reason = ""
    if sustained and accepted is None:
        reason = "loss_without_verified_long_loop"
    elif sustained and accepted > 0.01:
        reason = "large_horizontal_residual_after_loss"
    return dict(status="HOLD" if reason else "NO_ALERT", reason=reason, imu_coast_s=imu,
                lidar_gap_s=lidar, elapsed_s=elapsed, horizontal_fraction=accepted)


def inspect(path):
    try:
        reader = gzip.open if path.suffix == ".gz" else open
        with reader(path, "rt", errors="replace") as stream:
            return review(stream)
    except (OSError, EOFError, ValueError) as err:
        return dict(status="INCOMPLETE", reason=str(err))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("log", type=Path, help="one v1.74 mapping details.gz or a text log")
    result = inspect(cli.parse_args().log)
    print(json.dumps(result, allow_nan=False))
    sys.exit({"NO_ALERT": 0, "HOLD": 1, "INCOMPLETE": 2}[result["status"]])
