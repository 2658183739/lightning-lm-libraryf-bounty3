"""Check the separate 45-second joint outages. Never pool these with the 154 cases."""
import argparse
import csv
from pathlib import Path

import numpy as np

from resumption import logs, validate_inputs, record


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    cli.add_argument("output", type=Path)
    cli.add_argument("--reference", type=Path, required=True)
    args = cli.parse_args()
    clean = logs(args.root/"gate", "clean")[2]
    records = []
    for second in (90, 218, 337):
        tests = [logs(base/"gap45-rc", "loss"+str(second)) for base in (args.reference, args.root)]
        validate_inputs(*tests)
        for side, case in zip(("old", "new"), tests):
            line, = [z for z in case[-1] if z.startswith("History hold ")]
            gap = float(line.split()[4])
            if not 45 <= gap < 45.4:
                raise ValueError("Unexpected sensor gap")
            row = dict(gap_s=gap, exported=case[0]["exported"], **record(side, case, clean))
            # A proposed local batch, its provisional or legacy transfer and final map export
            # are different events. Preserve the counterexample in the report.
            (tracked, votes, proposed), = [
                list(map(int, z.split()[2:])) for z in case[-1] if z.startswith("RecoveryCheck merge ")]
            commits = [list(map(int, z.split()[2:])) for z in case[-1] if z.startswith(("RecoveryLayer staged ", "RecoveryCheck commit "))]
            if len(commits) > 1:
                raise ValueError("Ambiguous transfer")
            followups, applied = commits[0] if commits else (0, 0)
            veto, = [z.split("blocked by ", 1)[1].split(".")[0] for z in case[-1]
                     if z.startswith("Map export blocked by ")]
            row.update(tracked=tracked, votes=votes, proposed_points=proposed, followups=followups,
                       overlay_or_legacy_points=applied, save_veto=veto)
            records.append({k: round(float(v), 6) if isinstance(v, (float, np.floating)) else v
                            for k, v in row.items()})
    if len(records) != 6:
        raise ValueError("Incomplete panel")
    with args.output.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)
