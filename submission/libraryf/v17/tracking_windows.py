"""Group matched tracking samples by time since the first common pose."""
import argparse
from itertools import groupby
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from v16.motion_check import evaluate


def summarize(error):
    result = dict(samples=len(error), p95_m=float(np.quantile(error, .95)), max_m=float(error.max()))
    for cm in (5, 10):
        mask = error > cm / 100
        longest = max((sum(1 for _ in seq) for over, seq in groupby(mask) if over), default=0)
        result[f"over_{cm}cm"] = int(mask.sum())
        result[f"longest_over_{cm}cm"] = longest
    return result


def compare(mapping16, previous, mapping17, prior, guardold, current):
    arms = {}
    times = odometry = None
    for key, mapping, tracking in (("previous", mapping16, previous), ("prior", mapping17, prior),
                                   ("guardold", mapping16, guardold), ("current", mapping17, current)):
        series = {}
        info = evaluate(mapping, tracking, series=series)
        t, error = series["time"], series["translation_m"]
        if times is None:
            times, odometry = t, info["odom_sha256"]
        if not np.array_equal(times, t) or odometry != info["odom_sha256"]:
            raise ValueError(f"Unmatched tracking or odometry in {key}")
        bucket = np.floor((t - t[0]) / 30).astype(int)
        windows = [dict(start_s=30 * int(i), **summarize(error[bucket == i])) for i in np.unique(bucket)]
        total = summarize(error)
        arms[key] = dict(total=total, windows=windows)
        print(key, total)
    return dict(bin_width_s=30, sample_times_sha256=info["sample_times_sha256"],
                odom_sha256=odometry, arms=arms)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("mapping16", "previous", "mapping17", "prior", "guardold", "current", "output"):
        parser.add_argument(key, type=Path)
    args = vars(parser.parse_args())
    output = args.pop("output")
    output.write_text(json.dumps(compare(**args), indent=2, allow_nan=False) + "\n", encoding="utf-8")
