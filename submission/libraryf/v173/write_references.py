#!/usr/bin/env python3
"""Check the same write events against both full-input references, including missing support."""
import argparse
import csv
import math
import sys
from pathlib import Path


def summarize(root, name, size):
    with (root / (name + '.csv')).open(newline='', encoding='utf-8') as f:
        data = list(csv.DictReader(f))
    if len(data) != 2 * size:
        raise ValueError('Incomplete table ' + name)
    keys = ('group', 'case', 'offset', 'start_s', 'joint', 'gap_s', 'mask', 'sequence', 'config')
    control = None
    for version in ('v172', 'v173'):
        tests = [item for item in data if item['version'] == version]
        design = sorted(tuple(t[k] for k in keys) for t in tests)
        if len(tests) != size or (control is not None and control != design):
            raise ValueError('Unmatched trials in ' + name)
        control = design
        out = dict(suite=name, version=version, trials=size,
                   no_writes=sum(int(i['writes']) == 0 for i in tests),
                   writes=sum(int(i['writes']) for i in tests))
        above = []
        for label, count, peak in [('raw', 'write_compared', 'write_max'),
                                   ('saved', 'write_anchor_count', 'write_anchor_max')]:
            matched = [int(t[count]) for t in tests]
            high = set()
            for j, t in enumerate(tests):
                if not 0 <= matched[j] <= int(t['writes']) or bool(matched[j]) != bool(t[peak]):
                    raise ValueError('Inconsistent support ' + t['case'])
                if matched[j]:
                    distance = float(t[peak])
                    if not math.isfinite(distance) or distance < 0:
                        raise ValueError('Bad distance ' + t['case'])
                    if distance > 3.0:
                        high.add(j)
            out[label + '_frames'] = sum(matched)
            out[label + '_trials'] = sum(n > 0 for n in matched)
            out[label + '_gt3_trials'] = len(high)
            above.append(high)
        out['both_gt3_trials'] = len(above[0] & above[1])
        yield out


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('root', type=Path, help='folder with writes.csv, validation.csv, returns.csv')
    output = args.parse_args().root
    rows = [row for name, count in [('writes', 250), ('validation', 80), ('returns', 16)]
            for row in summarize(output, name, count)]
    writer = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]), lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)


if __name__ == '__main__':
    main()
