"""Compare serialized, single-core diagnostic replays to the main panel, including failed outputs."""
import argparse
import csv
from pathlib import Path

import numpy as np

from panels import logs, validate_inputs
from surveys import surveys


def summarize(previous, current):
    for sec in (121, 142, 330):
        test = "loss" + str(sec)
        for nick, label, root in (("ref", "old", previous), ("main", "new", current)):
            src = root / "long"
            repeat = current / "clock" / (nick + str(sec))
            a, b = (logs(d, test) for d in (src, repeat))
            meta = b[0]
            validate_inputs(a, b)
            assert meta["cpu"] == "6" and meta["cpu_process_s"] > 0
            assert meta["exported"] == a[0]["exported"] and meta["exported"] == (sec == 330)
            assert all(np.array_equal(a[i], b[i]) for i in (1, 2, 3)), (test, label)
            main, isolated = (surveys(d / (test + "-0.gz")) for d in (src, repeat))
            assert set(main) == set(isolated)
            assert all(main[k][:-1] == isolated[k][:-1] for k in main)
            times = np.array([float(v[-1]) for v in isolated.values()])
            yield dict(test=test, version=label, library=meta["library"], sequence=meta["sequence"],
                       cpu=meta["cpu"], omp=meta["omp_num"], elapsed_s=meta["elapsed"],
                       cpu_s=meta["cpu_process_s"], exported=int(meta["exported"]),
                       surveys=len(times), search_ms=round(times.sum(), 3),
                       median_ms=round(np.median(times), 3), peak_ms=round(times.max(), 3),
                       survey_and_poses_equal=1)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for k in ("previous", "current", "output"):
        cli.add_argument(k, type=Path)
    args = cli.parse_args()
    if not __debug__:
        raise ValueError("Checks disabled")
    rows = list(summarize(args.previous, args.current))
    with args.output.open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
