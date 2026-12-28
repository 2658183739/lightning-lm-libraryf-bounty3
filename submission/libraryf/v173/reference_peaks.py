#!/usr/bin/env python3
"""At the largest write-to-save discrepancy, measure both references at that exact time."""
import argparse
import csv
import math
from pathlib import Path
from audit_writes import distance, read_refs, records, sample, suite, trace


def dump(path, rows):
    with path.open('x', encoding='utf-8', newline='') as out:
        writer = csv.DictWriter(out, list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def clean_difference(raw, saved):
    for pose in saved:
        value = distance(raw, pose)
        yield dict(elapsed_s=round(pose[0] - raw[0][0], 6), stamp=pose[0],
                   reference_difference_m=None if value is None else round(value, 6))


def peak_check(tables, raw, saved, roots, grid_root):
    for name, root in roots.items():
        with (tables / (name + '.csv')).open(newline='', encoding='utf-8') as f:
            rows = list(csv.DictReader(f))
        for r in rows:
            if r['version'] != 'v173' or float(r['write_anchor_max'] or 0) <= 3.0:
                continue
            folder = grid_root if r['group'] in ('grid5', 'fixed5') else root
            files = [path for path, _ in suite(folder, r['group']) if path.name.startswith(r['case'] + '-')]
            if len(files) != 1:
                raise ValueError('No unique case: ' + r['case'])
            _, lines = trace(files[0])
            start = records(lines, 'GapPrior' if float(r['gap_s']) else 'GapInject')[0][0]
            writes = [p for p in records(lines, 'GapWrite') if p[0] >= start - 1e-5]
            matched = [(distance(saved, p), p) for p in writes]
            matched = [(d, p) for d, p in matched if d is not None]
            if len(matched) != int(r['write_anchor_count']) or len(writes) != int(r['writes']):
                raise ValueError('Write support mismatch: ' + r['case'])
            peak, pose = max(matched, key=lambda item: item[0])
            if abs(peak - float(r['write_anchor_max'])) > 1e-6:
                raise ValueError('Peak mismatch: ' + r['case'])
            stamp = pose[0]
            raw_pose, saved_pose = sample(raw, stamp), sample(saved, stamp)
            if raw_pose is None or saved_pose is None:
                raise ValueError('Unmatched peak: ' + r['case'])
            yield dict(suite=name, group=r['group'], case=r['case'], stamp=stamp,
                       elapsed_s=round(stamp - raw[0][0], 6),
                       write_saved_m=round(peak, 6),
                       write_raw_m=round(math.dist(raw_pose, pose[-3:]), 6),
                       reference_difference_m=round(math.dist(raw_pose, saved_pose), 6))


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('tables', type=Path)
    args.add_argument('out', type=Path)
    args.add_argument('--primary', type=Path)
    args.add_argument('--validation', type=Path)
    args.add_argument('--panel', type=Path)
    args.add_argument('--grid-root', type=Path)
    a = args.parse_args()
    default = a.tables / 'v173'
    raw, saved = read_refs(a.panel or default / 'panel')
    roots = {'writes': a.primary or default, 'validation': a.validation or default}
    clean = list(clean_difference(raw, saved))
    peaks = list(peak_check(a.tables, raw, saved, roots, a.grid_root or default))
    a.out.mkdir(exist_ok=False)
    dump(a.out / 'clean.csv', clean)
    if peaks:
        dump(a.out / 'peaks.csv', peaks)
    print(len(clean), 'clean reference positions,', len(peaks), 'saved-reference outliers')


if __name__ == '__main__':
    main()
