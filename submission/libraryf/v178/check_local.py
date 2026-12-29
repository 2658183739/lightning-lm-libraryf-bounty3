"""Check local geometry without fitting it to the reference, using logged sparse checkpoints."""
import argparse
import csv
import gzip
from pathlib import Path

import numpy as np

from compare_attitude import raw


def point(x, t):
    i = np.argmin(abs(x[:, 0] - t))
    if abs(x[i, 0] - t) <= .005:
        return x[i, 1:4], "direct"
    i = x[:, 0].searchsorted(t)
    if not 0 < i < len(x) or x[i, 0] - x[i-1, 0] > .220:
        return None, "skipped"
    weight = (t - x[i-1, 0]) / (x[i, 0] - x[i-1, 0])
    return (1-weight)*x[i-1, 1:4] + weight*x[i, 1:4], "bracket"


def error(a, b):
    return abs(np.linalg.norm(a[1] - b[1]) - np.linalg.norm(a[2] - b[2]))


def local_test(file, ref):
    counts = {"direct": 0, "bracket": 0, "skipped": 0}
    segments, short, anchored = [], [], []
    with gzip.open(file, "rt") as stream:
        for line in stream:
            if not line.startswith("RecoveryCheck local "):
                continue
            fields = line.split()
            t, n = float(fields[2]), int(fields[3])
            if n == 0:
                segments.append([])
            if not segments:
                raise ValueError("Missing local origin")
            p, kind = point(ref, t)
            counts[kind] += 1
            if p is None:
                continue
            v = np.asarray(fields[5:8], float)
            if v.shape != (3,) or not np.isfinite(v).all():
                raise ValueError("Invalid checkpoint")
            row = (t, v, p, n)
            part = segments[-1]
            if part:
                if n <= part[-1][-1] or t <= part[-1][0]:
                    raise ValueError("Nonmonotone local checkpoint")
                if n - part[-1][-1] == 50:
                    short.append(error(part[-1], row))
                if part[0][-1] == 0:
                    anchored.append((row[0] - part[0][0], error(part[0], row)))
            part.append(row)
    return dict(test=file.name[:-5], grids=len(segments), **counts, step_pairs=len(short),
                step_max_m=round(max(short), 5) if short else "",
                origin_pairs=len(anchored), longest_s=round(max(anchored)[0], 5) if anchored else "",
                origin_max_m=round(max(val for _, val in anchored), 5) if anchored else "")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    full = raw(args.archive / "gate", "clean")
    data = [local_test(f, full) for f in sorted((args.archive / "long").glob("loss*-0.gz"))]
    # A direct landing can precede any independent local tracking (loss351).
    if len(data) != 10 or not any(row["grids"] for row in data):
        raise ValueError("Incomplete diagnostic suite")
    with args.output.open("x", newline="") as stream:
        out = csv.DictWriter(stream, fieldnames=data[0].keys(), lineterminator="\n")
        out.writeheader()
        out.writerows(data)
