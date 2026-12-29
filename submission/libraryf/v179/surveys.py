"""Pair global searches by sensor time, not ordinal. Times are elapsed wall ms."""
import argparse
import csv
import gzip
import math
from pathlib import Path


def surveys(path):
    out = {}
    with gzip.open(path, "rt", errors="replace") as f:
        for line in f:
            if not line.startswith("GapSurvey "):
                continue
            parts = line.split()[1:]
            stamp, fit, rival, seed, x, y, z, yaw, ms, paired, sight = parts
            if (stamp in out or int(seed) not in (0, 1) or float(ms) < 0 or
                    not all(math.isfinite(float(x)) for x in parts)):
                raise ValueError((path, line))
            out[stamp] = (fit, rival, seed, x, y, z, yaw, paired, sight, ms)
    if not out:
        raise ValueError(path)
    return out


def compare(a, b, output):
    files = sorted(a.glob("loss*-0.gz"))
    if not files or [p.name for p in files] != sorted(p.name for p in b.glob("loss*-0.gz")):
        raise ValueError("missing or mismatched cases")
    with output.open("x", newline="", encoding="utf8") as f:
        writer = csv.writer(f, lineterminator="\n")
        fields = "fit rival seed x y z yaw paired sight ms".split()
        writer.writerow(["test", "stamp", "equal_except_time"] +
                        [v + "_" + k for v in ("old", "new") for k in fields])
        for p in files:
            x, y = surveys(p), surveys(b / p.name)
            common = set(x) & set(y)
            changed = sum(x[t][2] != y[t][2] for t in common)
            exact = sum(x[t][:-1] == y[t][:-1] for t in common)
            print(p.stem, len(x), len(y), len(common), exact, changed)
            for t in sorted(set(x) | set(y), key=float):
                match = int(x[t][:-1] == y[t][:-1]) if t in common else ""
                writer.writerow([p.stem[:-2], t, match] + list(x.get(t, [""] * len(fields))) +
                                list(y.get(t, [""] * len(fields))))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("old", "new", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    compare(args.old, args.new, args.output)
