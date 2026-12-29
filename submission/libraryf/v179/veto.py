"""Extract only the additional map vetoes and the prior version's proxy errors."""
import argparse
import csv
import gzip
from pathlib import Path


def extract(root, evidence):
    with (evidence / "paired.csv").open(encoding="utf-8-sig", newline="") as stream:
        pairs = list(csv.DictReader(stream))
    for r in pairs:
        if (r["old_exported"], r["new_exported"]) != ("1", "0"):
            continue
        with gzip.open(root / r["panel"] / (r["test"] + "-0.gz"), "rt", errors="replace") as log:
            fields, = [line.split("Paired heights ", 1)[1].split()
                       for line in log if "Paired heights samples " in line]
        if len(fields) != 22 or len(set(fields[::2])) != 11:
            raise ValueError("incomplete report for " + r["test"])
        yield dict(panel=r["panel"], test=r["test"], prior_max_m=r["old_saved_max"],
                   **dict(zip(fields[::2], fields[1::2])))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("root", type=Path)
    cli.add_argument("evidence", type=Path)
    args = cli.parse_args()
    rows = list(extract(args.root, args.evidence))
    with (args.evidence / "veto.csv").open("x", newline="", encoding="utf8") as stream:
        w = csv.DictWriter(stream, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
