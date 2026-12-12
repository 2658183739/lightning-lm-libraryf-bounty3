"""Compare tracking to each map at the SAME 718 graph stamps, without supplemental views."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from evaluate_fixed_libraryf_regions import Trajectory


def summarize(errors):
    if not len(errors):
        return {"n": 0}
    return dict(n=len(errors), median_m=float(np.median(errors)),
                p95_m=float(np.quantile(errors, .95)), max_m=float(np.max(errors)),
                over_2m=int(np.sum(errors > 2.0)))


def evaluate(mapping, tracking, reference):
    graph_times = np.loadtxt(reference, delimiter=",", usecols=0)
    if (graph_times.shape != (718,) or not np.isfinite(graph_times).all()
            or not np.all(np.diff(graph_times) > 0)):
        raise ValueError("Invalid frozen graph timestamps")
    trajectory = Trajectory(mapping)
    # Historical graph stamps were saved to four decimal places.
    low = np.searchsorted(trajectory.time, graph_times - 1e-4)
    high = np.searchsorted(trajectory.time, graph_times + 1e-4, side="right")
    if not np.all(high - low == 1) or len(np.unique(low)) != len(low):
        raise ValueError("Missing or ambiguous original graph stamp")
    xyz = trajectory.xyz[low]
    data = np.loadtxt(tracking / "trajectory.txt", ndmin=2)
    if (data.shape[1] != 8 or not np.isfinite(data).all() or not np.isfinite(xyz).all()
            or not np.all(np.diff(data[:, 0]) > 0)):
        raise ValueError("Invalid mapping or localization trajectory")
    keep = (data[:, 0] >= graph_times[0]) & (data[:, 0] <= graph_times[-1])
    stamps = data[keep, 0]
    if not len(stamps):
        raise ValueError("No localization samples at graph times")
    track = data[keep, 1:4]
    interpolated = np.column_stack([np.interp(stamps, graph_times, col) for col in xyz.T])
    right = np.searchsorted(graph_times, stamps).clip(1, len(graph_times) - 1)
    nearest = np.where(stamps - graph_times[right - 1] <= graph_times[right] - stamps,
                       right - 1, right)
    direct = abs(stamps - graph_times[nearest]) <= .003
    return {
        "graph_nodes": len(low),
        "max_time_offset_s": float(np.max(abs(trajectory.time[low] - graph_times))),
        "sample_times_sha256": hashlib.sha256(stamps.astype("<f8").tobytes()).hexdigest(),
        "outside_graph_window": int(len(data) - len(stamps)),
        "interpolated": summarize(np.linalg.norm(track - interpolated, axis=1)),
        "within_3ms": summarize(np.linalg.norm(track[direct] - xyz[nearest[direct]], axis=1)),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("mapping", "tracking", "out"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--reference", type=Path, default=Path(__file__).resolve().parents[1]
                        / "v14" / "references" / "mapping.csv")
    args = parser.parse_args()
    result = evaluate(args.mapping, args.tracking, args.reference)
    args.out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(result)
