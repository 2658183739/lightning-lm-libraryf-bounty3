#!/usr/bin/env python3
"""Review two reconstructions of the same input before switching an offline map."""
import argparse
import csv
import gzip
import json
import math
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "v181r2"))
import map_store

route = map_store.route_guard
MAX_BRACKET_S = 1.0
MIN_COVERAGE = 0.80
MAX_UNCHECKED_S = 2.0


def direction(samples, other):
    """Check every sample against the opposite track in linear time, without extrapolation."""
    j = checked = direct = 0
    worst = longest = 0.0
    worst_stamp = missing_since = unchecked_interval = None
    for stamp, *position in samples:
        while j < len(other) and stamp - other[j][0] > route.TOL:
            j += 1
        if j < len(other) and abs(other[j][0] - stamp) <= route.TOL:
            predicted = other[j][1:]
            direct += 1
        elif (0 < j < len(other) and other[j-1][0] < stamp < other[j][0]
              and other[j][0] - other[j-1][0] <= MAX_BRACKET_S):
            a, b = other[j-1], other[j]
            fraction = (stamp - a[0]) / (b[0] - a[0])
            predicted = [x + fraction * (y - x) for x, y in zip(a[1:], b[1:])]
        else:
            if missing_since is None:
                missing_since = stamp
            if unchecked_interval is None or stamp - missing_since > longest:
                longest = stamp - missing_since
                unchecked_interval = [missing_since, stamp]
            continue
        missing_since = None
        checked += 1
        distance = math.dist(position, predicted)
        if not math.isfinite(distance):
            raise ValueError("non-finite position difference")
        if distance > worst:
            worst, worst_stamp = distance, stamp

    return dict(samples=len(samples), direct=direct, interpolated=checked - direct,
                coverage=checked / len(samples), longest_unchecked_s=longest,
                unchecked_interval=unchecked_interval, maximum_m=worst if checked else None,
                worst_stamp=worst_stamp)


def additional(reference, candidate):
    # A missing candidate segment and an excursion between reference timestamps
    # are different failure modes. A one-way comparison sees only one of them.
    checks = dict(reference=direction(reference, candidate),
                  candidate=direction(candidate, reference))
    reasons = []
    for name, stats in checks.items():
        if stats["maximum_m"] is not None and stats["maximum_m"] > route.LIMIT_M:
            reasons.append(name + "_position")
        if stats["coverage"] < MIN_COVERAGE:
            reasons.append(name + "_coverage")
        if stats["longest_unchecked_s"] > MAX_UNCHECKED_S:
            reasons.append(name + "_gap")
    return dict(**checks, reasons=reasons, decision="review" if reasons else "no_alert")


def audit(reference, candidate):
    exact = route.compare(reference, candidate)  # also validates both inputs
    result = dict(exact=exact, decision=exact["decision"])
    if result["decision"] == "no_alert":
        result.update(additional(reference, candidate))
    return result


def require_support(reference, candidate):
    # map_store has already verified the exact anchors and the recording identity.
    report = additional(reference, candidate)
    if report["decision"] != "no_alert":
        raise ValueError("same recording segment review: " + json.dumps(report, allow_nan=False))


def operate(root, command, run=None):
    return map_store.operate(root, command, run, extra_check=require_support)


def read_track(path):
    rows = []
    with gzip.open(path, "rt", newline="") as f:
        reader = csv.reader(f)
        if next(reader, None) != ["stamp", "x", "y", "z"]:
            raise ValueError("expected stamp,x,y,z")
        for row in reader:
            if len(rows) >= 20000 or len(row) != 4:
                raise ValueError("invalid trajectory size")
            rows.append(tuple(map(float, row)))
    route.validate(rows)
    return rows


def audit_paths(reference, candidate):
    """Diagnostic only. Promotion separately verifies the complete export under lock."""
    if reference.is_dir() or candidate.is_dir():
        if not (reference.is_dir() and candidate.is_dir()):
            raise ValueError("expected two run directories or two track files")
        recordings = [json.loads((p / "run.json").read_text())["original_sha256"]
                      for p in (reference, candidate)]
        if not re.fullmatch(r"[a-f0-9]{64}", recordings[0]) or recordings[0] != recordings[1]:
            raise ValueError("different or unknown source recordings")
        return audit(route.load_route(reference), route.load_route(candidate))
    return audit(read_track(reference), read_track(candidate))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    commands = cli.add_subparsers(dest="command", required=True)
    review = commands.add_parser("audit", help="compare two runs or two same-recording .xyz.csv.gz tracks")
    review.add_argument("reference", type=Path)
    review.add_argument("candidate", type=Path)
    for action in ("current", "rollback", "promote"):
        sub = commands.add_parser(action)
        sub.add_argument("registry", type=Path)
        if action == "promote":
            sub.add_argument("run", type=Path, help="immutable export after visual and site review")
    args = cli.parse_args()
    if args.command == "audit":
        result = audit_paths(args.reference, args.candidate)
        print(json.dumps(result, allow_nan=False, sort_keys=True))
        return 0 if result["decision"] == "no_alert" else 1
    print(operate(args.registry, args.command, getattr(args, "run", None)))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, KeyError, TypeError, OSError, EOFError, csv.Error, ArithmeticError) as exc:
        print(f"Map handoff refused: {exc}", file=sys.stderr)
        sys.exit(2)
