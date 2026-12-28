#!/usr/bin/env python3
"""Compare glog wall-clock cadence with recorded sensor time, without asserting ROS delivery latency."""
import csv
import gzip
import math
import re
import sys
from pathlib import Path


def quantile(x, q):
    return round(sorted(x)[max(0, math.ceil(len(x) * q) - 1)] * 1000, 3)


def stamp(line):
    a, b, c = map(float, line.split()[1].split(':'))
    return a * 3600 + b * 60 + c


def delta(seq):
    return [y - x for x, y in zip(seq, seq[1:])]


def summary(root):
    heads = ('Gravity odometry ', 'Odometry sample ', '[ mapping ]: In num:')
    for f in sorted(Path(root).glob('*/online-*/details.gz')):
        rows = {k: [] for k in heads}
        late = accepted = day = 0
        previous = None
        with gzip.open(f, 'rt', errors='replace') as stream:
            for line in stream:
                if not re.match(r'^[IWEF]\d{4} \d\d:\d\d:', line):
                    continue
                wall = stamp(line)
                if previous is not None and wall < previous - 43200:
                    day += 86400
                previous = wall
                match = re.search(r'Late lidar checked \d+ supported \d+ accepted (\d+)', line)
                if match:
                    late += 1
                    accepted += int(match[1])
                for key in heads:
                    if key in line:
                        record = None if key == heads[2] else float(line.split(key)[1].split()[0])
                        rows[key].append((wall + day, record))
        for key, data in rows.items():
            # The LibraryF profile may omit the field-only gravity trace.
            if not data and f.parent.parent.name == 'library-live' and key == heads[0]:
                continue
            if len(data) < 2:
                raise ValueError('no consecutive records for %s in %s' % (key, f))
            walls, stamps = zip(*data)
            dt = delta(walls)
            i = dt.index(max(dt))
            drec = delta(stamps) if stamps[0] is not None else []
            excess = [x-y for x, y in zip(dt, drec) if y > 0]
            yield dict(suite=f.parent.parent.name, case=f.parent.name, marker=key.strip(),
                       n=len(data), p50_ms=quantile(dt, .5), p95_ms=quantile(dt, .95),
                       p99_ms=quantile(dt, .99), max_ms=quantile(dt, 1),
                       over250=sum(x > .250 for x in dt), over500=sum(x > .500 for x in dt),
                       log_dt_nonpositive=sum(x <= 0 for x in dt),
                       record_dt_nonpositive=sum(y <= 0 for y in drec) if drec else '',
                       at_max_record_gap_ms=round(drec[i]*1000, 3) if drec else '',
                       p99_excess_ms=quantile(excess, .99) if excess else '',
                       max_excess_ms=quantile(excess, 1) if excess else '',
                       late_checked=late, late_accepted=accepted)


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit('usage: timing.py OFFICIAL_ROOT')
    data = list(summary(sys.argv[1]))
    if not data:
        sys.exit('missing official root or compressed online logs')
    writer = csv.DictWriter(sys.stdout, fieldnames=list(data[0]), lineterminator='\n')
    writer.writeheader()
    writer.writerows(data)
