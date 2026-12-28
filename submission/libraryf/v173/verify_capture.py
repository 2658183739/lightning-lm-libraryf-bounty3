"""Verify both continuous acquisitions against their original panel runs.

Usage: python3 -B verify_capture.py FORMAL CAPTURE > check.csv
FORMAL contains v172/panel and v173/panel. CAPTURE contains v172 and v173.
"""
import argparse
import csv
import hashlib
import json
import math
import sys
from pathlib import Path

from events173 import CAPTURE_CASES, INPUT_FIELDS, capture_pair
from score import logpath, trace


FIELDS = INPUT_FIELDS + (
    'test', 'tag', 'limit_s', 'frames', 'library', 'src', 'exe', 'relock',
    'offset', 'joint', 'gap_s', 'lidar_max_bag_gap_s', 'imu_max_bag_gap_s',
    'exitcode', 'exported',
)


def samples(lines, path):
    rows = [tuple(line.split('Odometry sample ', 1)[1].split())
            for line in lines if 'Odometry sample ' in line]
    # Timestamp, position, quaternion and effective feature count.
    if not rows or any(len(row) != 9 or not all(math.isfinite(float(x)) for x in row)
                       for row in rows):
        raise ValueError((path, 'invalid odometry record'))
    return rows


def check(formal, capture):
    for name in ('clean', *CAPTURE_CASES):
        pair = capture_pair(capture / 'v172', capture / 'v173', name)
        for version, (_, lines) in zip(('v172', 'v173'), pair):
            original = logpath(formal / version / 'panel', name)
            logged = logpath(capture / version, name)
            a, b = [json.loads(p.with_suffix('.json').read_text()) for p in (original, logged)]
            diff = [k for k in FIELDS if a[k] != b[k]]
            if diff or a.get('continuous_writes') or original.samefile(logged):
                raise ValueError((original, logged, 'panel or input mismatch', diff))
            ref = samples(trace(original)[1], original)
            got = samples(lines, logged)
            if len(ref) != a['frames'] or len(got) != len(ref):
                raise ValueError((original, logged, 'frame count mismatch'))
            for i, (left, right) in enumerate(zip(ref, got), 1):
                if left != right:
                    raise ValueError((original, logged, 'different odometry at frame', i))
            digest = hashlib.sha256(''.join(' '.join(row)+'\n' for row in got).encode()).hexdigest()
            yield dict(version=version, case=name, frames=len(got), odometry_sha256=digest,
                       **{key: a[key] for key in (*INPUT_FIELDS, 'library', 'src', 'exe', 'relock')})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('formal', type=Path)
    parser.add_argument('capture', type=Path)
    rows = list(check(**vars(parser.parse_args())))
    writer = csv.DictWriter(sys.stdout, list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
