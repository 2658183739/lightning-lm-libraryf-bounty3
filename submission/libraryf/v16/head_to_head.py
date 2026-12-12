"""Compare paired P90 values, including every loss. Requires the v14 tools on PYTHONPATH."""
import argparse
import json
from pathlib import Path

import numpy as np
from evaluate_fixed_libraryf_regions import Bag, Trajectory
from fixed_points import evaluate
from window_audit import reference


def compare(db, mapping, windows):
    source = Path(__file__).resolve().parent.parent / "v14/references"
    ts = [reference(source / (name + ".csv")) for name in ("control-v1", "pr6", "mapping")]
    ts.append(Trajectory(mapping))
    bag = Bag(db)
    lookup = {int(row): i for i, row in enumerate(bag.ids)}
    offsets = [k for k, value in windows.items() if "support" in value]
    results = {}
    groups = {kind: [] for kind in ("all", "low")}
    for key in offsets:
        for support in windows[key]["support"]:
            pair = tuple(lookup[i] for i in support["rowids"])
            data = evaluate(bag, ts, pair)
            if {k: len(v) for k, v in data.items()} != support["cells"]:
                raise ValueError("Different grid support at " + key)
            for kind, values in data.items():
                groups[kind].append((key, support["rowids"], values[:, [1, 3]]))
    for kind, rows in groups.items():
        pooled = np.concatenate([v for _, _, v in rows])
        for i, label in enumerate(("pr6", mapping.name)):
            block = windows["pooled"][kind][label]
            if (len(pooled) != block["cells"] or len(rows) != block["pairs"] or
                    abs(np.quantile(pooled[:, i], .90) - block["p90_m"]) > 1e-10):
                raise ValueError("Pooled numbers disagree for " + label)
        details = []
        for key, rowids, values in rows:
            old, new = np.quantile(values, .90, axis=0)
            details.append(dict(offset_s=float(key), rowids=rowids, cells=len(values),
                                pr6_m=old, candidate_m=new, delta_m=new - old))
        changes = np.array([x["delta_m"] for x in details])
        omitted = {}
        for key in offsets:
            other = np.concatenate([v for dt, _, v in rows if dt != key])
            old, new = np.quantile(other, .90, axis=0)
            omitted[key] = dict(pr6_m=old, candidate_m=new, delta_m=new - old)
        results[kind] = dict(lower=int((changes < 0).sum()), equal=int((changes == 0).sum()),
                             higher=int((changes > 0).sum()), median_delta_m=np.median(changes),
                             leave_one_offset_out=omitted, pairs=details)
        print(kind, results[kind]["lower"], "lower of", len(rows), "median delta cm",
              100 * np.median(changes), "omitted range cm",
              np.array([min(x["delta_m"] for x in omitted.values()),
                        max(x["delta_m"] for x in omitted.values())]) * 100)
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("db", "mapping", "windows", "output"):
        parser.add_argument(arg, type=Path)
    args = parser.parse_args()
    scores = compare(args.db, args.mapping, json.loads(args.windows.read_bytes()))
    args.output.write_text(json.dumps(scores, indent=2, allow_nan=False) + "\n", encoding="utf-8")
