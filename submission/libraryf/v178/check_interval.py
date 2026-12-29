"""Locate the peak and count post-outage support on the three exported long-gap traces."""
import argparse
import csv
import gzip
from pathlib import Path

import numpy as np


def read(path):
    with gzip.open(path, "rt") as stream:
        data = np.loadtxt(stream, delimiter=",", skiprows=1, ndmin=2)
    if (len(data) < 2 or data.shape[1] != 4 or not np.isfinite(data).all()
            or np.any(np.diff(data[:, 0]) <= 0)):
        raise ValueError(path)
    return data


def measure(root, key, ref):
    with gzip.open(root / "long" / (key + "-0.gz"), "rt") as stream:
        fields = next(s for s in stream if "History hold " in s).split("History hold ", 1)[1].split()
    end, span = float(fields[0]), float(fields[2])
    trace = read(root / "long" / (key + ".xyz.csv.gz"))
    stamps = trace[:, 0]
    t = ref[:, 0]
    j = t.searchsorted(stamps).clip(1, len(t) - 1)
    i = np.where(abs(t[j] - stamps) < abs(t[j - 1] - stamps), j, j - 1)
    exact = abs(t[i] - stamps) <= .0002
    if not exact.any() or fields[1] != "gap" or span <= 20:
        raise ValueError(key)
    dist = np.linalg.norm(ref[i, 1:] - trace[:, 1:], axis=1)
    k = np.argmax(np.where(exact, dist, -1))
    post = stamps >= end - .0002
    # No extrapolation across unobserved intervals. Report the two denominators.
    valid = post & (stamps >= t[0]) & (stamps <= t[-1]) & (exact | ((t[j] - t[j - 1]) <= .22))
    aligned = np.stack([np.interp(stamps[valid], t, ref[:, b]) for b in [1, 2, 3]], axis=1)
    delta = np.linalg.norm(aligned - trace[valid, 1:], axis=1)
    return [key, int(exact.sum()), round(dist[k], 6), round(end - span - stamps[k], 6),
            round(span, 6), round(np.diff(stamps).max(), 6), int((post & exact).sum()),
            int(valid.sum()), round(max(delta), 6) if len(delta) else ""]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    clean = read(args.archive / "gate/clean.xyz.csv.gz")
    results = [measure(args.archive, "loss" + str(n), clean) for n in (330, 349, 351)]
    with args.output.open("x", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow("test exact_count exact_peak_m peak_lead_to_gap_s sensor_gap_s "
                     "longest_kf_interval_s post_exact post_bracket post_bracket_max_m".split())
        out.writerows(results)
