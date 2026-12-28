#!/usr/bin/env python3
"""Per-group safety and availability. Validate duplicate trials before pooling, never drop a refusal."""
import csv
import math
from pathlib import Path
import sys
from collections import defaultdict


def summarize(rows, version, label):
    def vals(k):
        data = [float(x[k]) for x in rows if x[k] != '']
        if not all(map(math.isfinite, data)):
            raise ValueError('Nonfinite '+k)
        return data
    def peak(k):
        return max(vals(k), default='')
    def total(k):
        return int(sum(vals(k)))
    def pct(k, fraction):
        v = sorted(vals(k))
        return v[math.ceil(len(v)*fraction)-1] if v else ''
    def nonzero(k):
        return sum(v != 0 for v in vals(k))
    assert total('refused') + total('exported') == len(rows)
    no_global = [int(x['writes']) for x in rows
                 if x['writes_before_confirm'] == '' and int(x['writes']) > 0]
    return dict(group=label, version=version, trials=len(rows), covered=total('covered'),
                exported=total('exported'), refused=total('refused'), end1=total('end1'), end3=total('end3'),
                shots_with_writes=nonzero('writes'), writes=total('writes'), compared=total('write_compared'),
                contaminated_frames=total('contaminated_frames'), contaminated_cases=nonzero('contaminated_frames'),
                protected_writes=total('protected_writes'), writes_before_confirm=total('writes_before_confirm'),
                no_global_confirm_cases_with_writes=len(no_global), no_global_confirm_frames=sum(no_global),
                confirmed_cases=nonzero('confirmed'), jump_premature=total('jump_unconfirmed_writes'),
                jump_premature_cases=nonzero('jump_unconfirmed_writes'),
                cases_gt1=nonzero('write_gt1'), cases_gt3=nonzero('write_gt3'),
                frames_gt1=total('write_gt1'), frames_gt3=total('write_gt3'),
                peak_write_m=peak('write_max'), peak_jump_m=peak('jump_write_max'),
                write_wait_median_s=pct('resume_write_s', .5), write_wait_max_s=peak('resume_write_s'),
                confirmed_delay_max_s=peak('confirm_s'), jump_delay_max_s=peak('jump_confirm_s'))


def report(source):
    groups = defaultdict(list)
    unique = defaultdict(dict)
    seen = set()
    with source.open(encoding='utf-8') as f:
        for row in csv.DictReader(f):
            version, label = row['version'], row['group']
            key = (version, label, row['case'])
            if key in seen:
                raise ValueError('Duplicate '+repr(key))
            seen.add(key)
            groups[(label, version)].append(row)
            if label in ('fixed5', 'grid5'):
                category = 'all5'
            elif label.startswith(('joint','lidar','hold','more')):
                category = 'joint8_12' if int(row['joint']) else 'lidar8_12'
            elif label[0] in ('L', 'B') and label[1:].isdigit():
                category = 'extended_joint' if int(row['joint']) else 'extended_lidar'
            elif label.startswith('sample_'):
                category = 'sample_joint' if int(row['joint']) else 'sample_lidar'
            elif label in ('back120','back180'):
                category = 'return120_180'
            else:
                continue
            uid = (row['case'], row['offset'], row['start_s'], row['gap_s'], row['joint'])
            ix = unique[(category, version)]
            if uid in ix:
                keys = ('mask','sequence','config','dropped','exported','end1','end3')
                if any(ix[uid][k] != row[k] for k in keys):
                    raise ValueError('Inconsistent repeat '+repr(key))
            else:
                ix[uid] = row
    groups.update({k:list(v.values()) for k,v in unique.items()})
    for (label, version), rows in sorted(groups.items()):
        yield summarize(rows, version, label)


if __name__ == '__main__':
    entries = list(report(Path(sys.argv[1])))
    writer = csv.DictWriter(sys.stdout, fieldnames=list(entries[0]), lineterminator='\n')
    writer.writeheader()
    writer.writerows(entries)
