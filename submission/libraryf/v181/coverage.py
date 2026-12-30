"""Paired export audit. Interpolated agreement is never a map promotion decision."""
import argparse
import csv
from pathlib import Path

import numpy as np


def read(root, group, name):
    path = root / group / (name + ".xyz.csv.gz")
    xyz = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    if (xyz.shape[1] != 4 or len(xyz) < 2 or not np.isfinite(xyz).all()
            or np.any(np.diff(xyz[:, 0]) <= 0)):
        raise ValueError(path)
    return xyz


def peak(x):
    return round(float(x.max()), 6) if len(x) else ""


def audit(samples, reference, bounds):
    t, clock = samples[:, 0], reference[:, 0]
    # Strict matches take precedence and do not depend on adjacent spacing.
    hi = np.searchsorted(clock, t).clip(1, len(clock) - 1)
    lo = hi - 1
    nearest = np.where(abs(clock[lo] - t) <= abs(clock[hi] - t), lo, hi)
    exact = abs(clock[nearest] - t) <= .0002
    if len(set(nearest[exact])) != int(exact.sum()):
        raise ValueError("ambiguous nearest timestamp")
    span = clock[hi] - clock[lo]
    interp = ~exact & (clock[lo] < t) & (t < clock[hi]) & (span <= .220)
    keep = exact | interp
    a, b = reference[lo, 1:].copy(), reference[hi, 1:].copy()
    a[exact] = b[exact] = reference[nearest[exact], 1:]
    x = samples[:, 1:]
    weight = np.clip((t - clock[lo]) / span, 0, 1)[:, None]
    delta = x - (a + (b - a) * weight)
    distance = np.linalg.norm(delta, axis=1)
    ends = np.maximum(np.linalg.norm(x - a, axis=1), np.linalg.norm(x - b, axis=1))
    info = dict(total=len(t), exact=int(exact.sum()), extra=int(interp.sum()),
                missing=int((~keep).sum()), exact_peak_m=peak(distance[exact]),
                peak_m=peak(distance[keep]), peak_abs_z_m=peak(abs(delta[keep, 2])),
                peak_endpoint_m=peak(ends[keep]))
    which = np.searchsorted(bounds, t, side="right")
    for q in range(4):
        part = which == q
        prefix = "q" + str(q + 1) + "_"
        info[prefix + "total"] = int(part.sum())
        info[prefix + "exact"] = int((part & exact).sum())
        info[prefix + "extra"] = int((part & interp).sum())
        info[prefix + "peak_m"] = peak(distance[part & keep])
        info[prefix + "endpoint_m"] = peak(ends[part & keep])
    return info


def rows(root, table):
    clean = read(root, "gate", "clean")
    bounds = np.linspace(clean[0, 0], clean[-1, 0], 5)[1:4]
    with table.open(encoding="utf8") as f:
        for r in csv.DictReader(f):
            if r["new_exported"] != "1":
                continue
            trace = read(root, r["panel"], r["test"])
            for direction, x, y in (("to_clean", trace, clean), ("from_clean", clean, trace)):
                info = audit(x, y, bounds)
                if direction == "to_clean" and info["exact"] != int(r["new_saved_n"]):
                    raise ValueError(f"sample count differs for {r['panel']}/{r['test']}")
                yield dict(panel=r["panel"], test=r["test"], direction=direction, **info)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for k in ("archive", "paired", "output"):
        cli.add_argument(k, type=Path)
    args = cli.parse_args()
    data = list(rows(args.archive, args.paired))
    with args.output.open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(data[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(data)
