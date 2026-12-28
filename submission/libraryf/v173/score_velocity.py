"""Pair the optional velocity experiment with its unpatched RC1 panel."""
import csv
import json
from pathlib import Path
import sys
from score import trace, metrics, cases, logpath


def main():
    old, new, target = map(Path, sys.argv[1:])
    ref = trace(logpath(old, "clean"))[0]
    out = []
    for case in cases:
        a, b = [logpath(p, case) for p in (old, new)]
        x, y = [trace(p)[0] for p in (a, b)]
        m, n = [json.loads(p.with_suffix(".json").read_text()) for p in (a, b)]
        for k in "sequence mask config lidar_inputs imu_inputs".split():
            if m[k] != n[k]:
                raise ValueError(f"{case}: different {k}")
        out.append(dict(case=case, identical=int(x == y), dz=abs(y[-1][3] - y[0][3]),
                        **metrics(x, ref, 'rc1'), **metrics(y, ref, 'experiment')))
    if len(out) != 74:
        raise ValueError("Incomplete panel")
    with target.open('x', newline='') as f:
        w = csv.DictWriter(f, list(out[0]))
        w.writeheader()
        w.writerows(out)
    print(len(out), [x['case'] for x in out if not x['identical']])


if __name__ == '__main__':
    main()
