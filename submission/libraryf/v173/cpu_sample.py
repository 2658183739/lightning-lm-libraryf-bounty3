#!/usr/bin/env python3
"""Summarize sampled process times. The last /proc sample can precede exit."""
import csv
import sys
from pathlib import Path


def sample(root):
    for path in sorted(root.glob("single/*/cpu.csv")):
        with path.open() as src:
            rows = list(csv.DictReader(src))
        if len(rows) < 2 or any(float(a['cpu_s']) > float(b['cpu_s']) for a,b in zip(rows,rows[1:])):
            raise ValueError(path)
        yield dict(run=path.parent.name, samples=len(rows), last_cpu_s=rows[-1]['cpu_s'],
                   peak_mib=round(max(int(i['peak_kib']) for i in rows)/1024,3),
                   span_s=round((int(rows[-1]['monotonic_ns'])-int(rows[0]['monotonic_ns']))/1e9,3),
                   mapped_lib=(path.parent / 'mapped.sha').read_text().split()[0])


if __name__ == "__main__":
    data = list(sample(Path(sys.argv[1])))
    if len(data)!=7:
        raise ValueError("Expected single-core suite with seven runs")
    w = csv.DictWriter(sys.stdout,fieldnames=list(data[0]),lineterminator="\n")
    w.writeheader()
    w.writerows(data)
