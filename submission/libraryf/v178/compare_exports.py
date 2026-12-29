#!/usr/bin/env python3
"""Retrospective cross-check of exported positions on the same recording only."""
from collections import Counter
import csv
import gzip
from pathlib import Path
import sys
import route_guard as g


def read_csv(path):
    with path.open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def main(root, evidence, output):
    reference = g.load_route(root / "official/single/offline-1")
    rows = []
    compare_runs = read_csv(evidence / "paired.csv")
    for r in compare_runs:
        panel, test = r["panel"], r["test"]
        row = dict(panel=panel, test=test, previous="no_export", matches=0, maximum=None,
                   quarters="", decision="no_export", max_keyframe_gap_s=None,
                   max_sensor_break_s=None, crossing_s=None, min_followup_ratio=None,
                   continuity="no_export")
        if r["new_exported"] == "1":
            row["previous"] = "hold" if float(r["new_fraction"] or 0) > 1 else "other_checks_required"
            with gzip.open(root / panel / (test + ".xyz.csv.gz"), "rt") as f:
                xyz = [[float(p[k]) for k in ("stamp", "x", "y", "z")] for p in csv.DictReader(f)]
            result = g.compare(reference, xyz)
            if (result["matches"] != int(r["new_saved_n"]) or
                    abs(result["maximum"] - float(r["new_saved_max"])) > 1.e-5):
                raise ValueError((panel, test, result, r["new_saved_n"], r["new_saved_max"]))
            row.update(result)
            log, = (root / panel).glob(test + "-*.gz")
            row.update(g.coverage(xyz, log))
        rows.append(row)
    for group in sorted({r["panel"] for r in rows}):
        part = [r for r in rows if r["panel"] == group]
        print(group, len(part), Counter((r["previous"], r["decision"]) for r in part),
              max(((r["maximum"], r["test"]) for r in part if r["decision"] == "no_alert"), default=None))
    with output.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main(*map(Path, sys.argv[1:]))
