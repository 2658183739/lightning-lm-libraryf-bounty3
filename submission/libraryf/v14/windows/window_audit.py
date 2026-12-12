"""Evaluate candidates against three frozen references at seven revisit-time offsets. No file is used by the mapper."""
import argparse
from pathlib import Path
import json

import numpy as np

from evaluate_fixed_libraryf_regions import Bag, Trajectory
from evaluate_common_cells import quantiles
from fixed_points import evaluate


def summarize(rows, tags):
    if not rows:
        return {}
    values = np.concatenate(rows, axis=0)
    pair90 = np.array([np.quantile(row, .90, axis=0) for row in rows])
    result = {}
    for i, tag in enumerate(tags):
        stats = quantiles(values[:, i].tolist())
        stats.update(pairs=len(rows),
                     median_pair_p90_m=float(np.median(pair90[:, i])),
                     best_pair_count=int(np.sum(np.argmin(pair90, axis=1) == i)),
                     over_0p20_m=int(np.sum(values[:, i] > .20)))
        result[tag] = stats
    return result


def reference(path):
    from scipy.spatial.transform import Rotation, Slerp
    rows = np.loadtxt(path, delimiter=",", ndmin=2)
    if rows.shape[1] != 8 or not np.isfinite(rows).all() or np.any(np.diff(rows[:, 0]) <= 0):
        raise ValueError(f"Invalid reference trajectory in {path}")
    t = Trajectory.__new__(Trajectory)
    t.time, t.xyz = rows[:, 0], rows[:, 1:4]
    t.rotation = Slerp(t.time, Rotation.from_quat(rows[:, 4:]))
    return t


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("db", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("runs", nargs="+", type=Path)
    a = parser.parse_args()
    base = Path(__file__).resolve().parents[1]
    names = ["control-v1", "pr6", "mapping"]
    ts = [reference(base / "references" / (name + ".csv")) for name in names]
    ts.extend(Trajectory(run) for run in a.runs)
    tags = names + [run.name for run in a.runs]
    if len(set(tags)) != len(tags):
        parser.error("Each run needs a unique name different from the references")
    bag = Bag(a.db)
    pairs = json.loads((base / "tools" / "fixed-regions.json").read_text())["fixed_scan_pairs"]["upper_curve"]
    ids = {int(r): i for i, r in enumerate(bag.ids)}
    plan = [(ids[u],ids[v]) for u,v in pairs]
    used, original = set(), set(sum(plan, ()))
    all_rows = {"all": [], "low": []}
    shifted = {"all": [], "low": []}
    result = {}
    for dt in (0., -1.5, -1., -.5, .5, 1., 1.5):
        batch = {"all": [], "low": []}
        included = []
        for pair in plan:
            idx = tuple(int(bag.nearest(bag.time[i]+dt)) for i in pair) if dt else pair
            if idx in used or (dt and original.intersection(idx)):
                continue
            if any(abs(bag.time[j] - bag.time[i] - dt) > .1 for i, j in zip(pair, idx)):
                continue
            if not all(t.covers(bag.time[i]) for t in ts for i in idx):
                continue
            used.add(idx)
            vals = evaluate(bag, ts, idx)
            included.append(dict(rowids=[int(bag.ids[i]) for i in idx],cells={k:len(v) for k,v in vals.items()}))
            for key, data in vals.items():
                batch[key].append(data)
                all_rows[key].append(data)
                if dt:
                    shifted[key].append(data)
        result[str(dt)] = {key:summarize(rows,tags) for key, rows in batch.items()}
        result[str(dt)]["support"] = included
    for name, grouped in [("pooled",all_rows),("shifted",shifted)]:
        result[name] = {key:summarize(rows,tags) for key, rows in grouped.items()}
        for kind in grouped:
            print(name, kind, [(tag, x["pairs"], x["cells"], round(100*x["p90_m"],3),
                              round(100*x["median_pair_p90_m"],3),x["best_pair_count"]) for tag,x in result[name][kind].items()])
    a.output.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
