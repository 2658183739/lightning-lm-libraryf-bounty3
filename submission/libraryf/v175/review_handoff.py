#!/usr/bin/env python3
"""Re-evaluate only the motion gate on replay summaries, never promote a map."""
import argparse
import csv
from pathlib import Path
from map_store import handoff_fraction


def evaluate(root):
    for panel, n in (("shift", 30), ("extra", 12), ("fresh", 16), ("prefix", 6), ("holdout", 16)):
        with (root / (panel + ".csv")).open(newline="") as f:
            records = list(csv.DictReader(f))
        if len(records) != n or len(set((r["test"], r["sequence"]) for r in records)) != n:
            raise ValueError(f"invalid panel {panel}")
        for r in records:
            score = None
            state = "no_export"
            if r["new_exported"] == "1":
                score = handoff_fraction(*(float(r["new_" + k]) for k in
                                           ("arc", "chord", "gravity", "missing", "duration")))
                state = "hold" if score is not None and score > 1 else "other_checks_required"
            elif r["new_exported"] != "0":
                raise ValueError("bad export flag")
            yield panel, r["test"], r["old_saved_max"], r["new_saved_max"], score, state


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("evidence", type=Path)
    args = p.parse_args()
    rows = list(evaluate(args.evidence))
    with (args.evidence / "handoff_risk.csv").open("w", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(("panel", "test", "old_saved_max", "new_saved_max", "fraction", "status"))
        out.writerows(rows)
    for panel in ("shift", "extra", "fresh", "prefix", "holdout"):
        print(panel, {s: sum(row[0] == panel and row[-1] == s for row in rows)
                      for s in ("no_export", "hold", "other_checks_required")})
