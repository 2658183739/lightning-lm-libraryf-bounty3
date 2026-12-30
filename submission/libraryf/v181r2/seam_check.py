#!/usr/bin/env python3
"""Audit recovered exports against rc1, keeping failures and exact time overlap."""
import argparse
import csv
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "v181"))
import panels

SEAM = re.compile(r"RecoveryLayer export seam (\d+) shift_m (\S+) turn_rad (\S+) accepted ([01])")
EVENTS = ("History hold ", "History resume after ", "RecoveryLayer staged ", "RecoveryLayer quarantin")


def record(panel, key, old, new, refs):
    panels.validate_inputs(old, new)
    row = dict(panel=panel, test=key, mask=new[0]["mask"], sequence=new[0]["sequence"])
    for name, pos in (("raw", 1), ("level", 2), ("saved", 3)):
        row[name + "_equal"] = int(np.array_equal(old[pos], new[pos])) if pos < 3 or (
            old[pos] is not None and new[pos] is not None) else ""
    events = [[line.strip() for line in r[4] if line.startswith(EVENTS)] for r in (old, new)]
    row["events_equal"] = int(events[0] == events[1])
    for label, run, ref in zip(("rc1", "rc2"), (old, new), refs):
        row[label + "_exported"] = int(run[0]["exported"])
        row[label + "_library"] = run[0]["library"]
        if run[3] is not None:
            stats = panels.errors(panels.compare(run[3], ref))
            row[label + "_n"] = stats["n"]
            row[label + "_peak_m"] = stats.get("peak")
    seam = [l.strip() for l in new[4] if "export seam " in l]
    row.update(split="", shift_m="", turn_rad="", accepted="")
    if seam:
        m = SEAM.fullmatch(seam[0])
        if len(seam) != 1 or m is None:
            raise ValueError((key, seam))
        vals = m.groups()
        row.update(zip(("split", "shift_m", "turn_rad", "accepted"), vals))
        shift, turn = map(float, vals[1:3])
        if int(vals[0]) <= 0 or (vals[3] == "1") != (0 <= shift <= .25 and 0 <= turn <= .05):
            raise ValueError((key, "seam bounds", vals))
    return row


def audit(rc1, rc2, out, pilot=False):
    if not __debug__:
        raise RuntimeError("Run without -O to retain input checks")
    baseline = panels.logs(rc1 / "gate", "clean")[3]
    refs = [baseline, baseline if pilot else panels.logs(rc2 / "gate", "clean")[3]]
    rows = []
    for panel in (["end"] if pilot else panels.panels):
        cases = sorted((rc2 / panel).glob("*-*.json"))
        if len(cases) != panels.panels[panel][1]:
            raise ValueError((panel, len(cases)))
        for f in cases:
            key = f.stem.rsplit("-", 1)[0]
            old, new = [panels.logs(r / panel, key) for r in (rc1, rc2)]
            rows.append(record(panel, key, old, new, refs))
    with out.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, list(dict.fromkeys(k for r in rows for k in r)), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    for key in ("raw_equal", "level_equal", "events_equal", "saved_equal", "rc1_exported", "rc2_exported", "accepted"):
        print(key, sum(int(r[key] or 0) for r in rows), "/", sum(r[key] != "" for r in rows))
    for r in rows:
        if r["accepted"] != "" or r["saved_equal"] == 0 or r["rc1_exported"] != r["rc2_exported"]:
            print(r["panel"], r["test"], r["accepted"], r["shift_m"], r["turn_rad"],
                  r.get("rc1_peak_m"), r.get("rc2_peak_m"))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    for arg in ("rc1", "rc2", "out"):
        ap.add_argument(arg, type=Path)
    ap.add_argument("--pilot", action="store_true", help="Use the unchanged rc1 clean reference for five short outages")
    args = ap.parse_args()
    audit(args.rc1, args.rc2, args.out, args.pilot)
