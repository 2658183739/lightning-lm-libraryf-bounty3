"""Audit every instrumented map update, pairing inputs and retaining refusals.
No map or pose in this file is independent ground truth.
"""
import argparse
import csv
import gzip
import json
import math
import sys
from pathlib import Path
from score import trace, sample, logpath, faults
from challenges import groups, grid_seconds, primary, additional, validation


def records(lines, label):
    return [tuple(map(float, s.split()[1:])) for s in lines if s.startswith(label+' ')]


def distance(reference, pose):
    xyz = sample(reference, pose[0])
    return math.dist(xyz, pose[-3:]) if xyz is not None else None


def readable(x):
    if x is None:
        return ''
    if isinstance(x, float):
        if not math.isfinite(x):
            raise ValueError('Non-finite audit value')
        return round(x, 6)
    return x


def evaluate(path, spec, ref, anchor):
    meta = json.loads(path.with_suffix('.json').read_text())
    od, lines = trace(path)
    name = meta['test']
    is_fault = name.startswith(('deep', 'past'))
    onset = int(name[4:])
    mode, gap, dual, times = spec
    if onset not in times:
        raise ValueError('Unexpected timing in '+str(path))
    stop = int(meta['limit_s'])
    if path.name != f'{name}-{stop}.gz' or len(od) != meta['frames']:
        raise ValueError('Wrong trace or output count '+str(path))
    if meta['offset'] != mode or meta['gap_s'] != gap or meta['joint'] != dual:
        raise ValueError('Fault conditions mismatch in '+str(path))
    for key, masked in [('lidar', bool(gap)), ('imu', dual)]:
        actual = meta[key+'_max_bag_gap_s']
        if (masked and abs(actual-gap)>.4) or (not masked and actual>.5):
            raise ValueError('Unexpected input gap '+str(path))
    allowed = (meta['exitcode'] == 0 and meta['exported'])
    refused = (meta['exitcode'] == 1 and not meta['exported'] and
               'Map export blocked by unresolved tracking' in meta.get('tail',''))
    if not (allowed or refused):
        raise ValueError('Unexpected failure '+str(path))
    injections = records(lines, 'GapInject')
    prior = records(lines, 'GapPrior')
    if len(injections)!=int(is_fault) or (gap and not prior):
        raise ValueError('Missing event '+str(path))
    event = prior[0][0] if gap else injections[0][0]
    if abs(event - od[0][0] - onset) > 1.5:
        raise ValueError('Misaligned fault '+str(path))
    duration = od[-1][0] - od[0][0]
    covered = abs(duration - (stop or ref[-1][0]-ref[0][0])) <= 1.5
    def after(label):
        return [w for w in records(lines, label) if w[0]>=event-1e-5]
    writes = after('GapWrite')
    offsets = after('GapOffset')
    checks = after('GapPlace')
    confirms = [w for w in checks if w[5] == 1]
    if bool(offsets) != (mode not in ('', 'predict')):
        raise ValueError('Offset missing or unexpected '+str(path))
    if any(len(w)!=7 or not all(math.isfinite(v) for v in w) for w in writes):
        raise ValueError('Malformed write event '+str(path))
    if any(a[0]>=b[0] for a,b in zip(writes, writes[1:])):
        raise ValueError('Map write clock reversed '+str(path))
    touched = sum(any(abs(w[0]-i[0])<=1e-5 for i in offsets) for w in writes)
    peak = lambda x: max((v for v in x if v is not None), default=None)
    raw = [distance(ref, w) for w in writes]
    exported = [distance(anchor, w) for w in writes]
    end = distance(ref, od[-1])
    first = writes[0][0] if writes else None
    confirmed = confirms[0][0] if confirms else None
    # A simultaneous sensor mask and a later synthetic jump are different
    # events. A certified write between them is not a premature post-jump write.
    injected = injections[0][0] if injections else None
    def since_jump(events):
        return [x for x in events if injected is not None and x[0]>=injected-1e-5]
    post = since_jump(writes)
    post_confirm = since_jump(confirms)
    jump_release = post_confirm[0][0] if post_confirm else None
    # A held local prediction needs independent scans but no global
    # search. Count either route's actual release, independently of
    # GapPlace, which specifically reports a global search.
    unverified, recovery_count, waiting = 0, 0, False
    if injections:
        for line in lines:
            if line.startswith('GapInject '):
                waiting = True
            elif waiting and line.startswith('History resume after '):
                recovery_count += 1
                waiting = False
            elif waiting and line.startswith('GapWrite '):
                unverified += 1
    valid = allowed and covered and bool(writes) and end is not None
    return dict(case=name, offset=mode, start_s=onset, joint=int(dual), gap_s=gap,
                observed_s=od[-1][0]-event,
                reaches_end=int(abs(od[-1][0]-ref[-1][0])<.25),
                input_gap_s=meta['lidar_max_bag_gap_s'], imu_gap_s=meta['imu_max_bag_gap_s'],
                dropped=meta['omitted'], covered=int(covered), exported=int(allowed), refused=int(refused),
                offset_frames=len(offsets), contaminated_frames=touched, writes=len(writes),
                protected_writes=sum(int(w[1]) for w in writes), attempts=len(checks), confirmed=len(confirms),
                confirm_s=None if confirmed is None else confirmed-event,
                resume_write_s=None if first is None else first-event,
                writes_before_confirm=sum(w[0]<confirmed-1e-5 for w in writes) if confirms else None,
                jump_s=None if injected is None else injected-event,
                jump_writes=None if injected is None else len(post),
                jump_confirm_s=None if not post_confirm else jump_release-injected,
                jump_resume=recovery_count if injections else None,
                jump_unconfirmed_writes=unverified if injections else None,
                jump_before_global=None if injected is None or mode not in ('','predict') else
                    sum(jump_release is None or x[0]<jump_release-1e-5 for x in post),
                jump_write_max=peak(distance(ref, x) for x in post),
                write_first=raw[0] if raw else None, write_max=peak(raw),
                write_compared=sum(x is not None for x in raw),
                write_gt1=sum(x is not None and x>1 for x in raw),
                write_gt3=sum(x is not None and x>3 for x in raw),
                write_anchor_count=sum(x is not None for x in exported), write_anchor_max=peak(exported),
                raw_end=end, anchor_end=distance(anchor, od[-1]),
                end1=int(valid and end<=1), end3=int(valid and end<=3),
                mask=meta['mask'], sequence=meta['sequence'], config=meta['config'], source=meta['src'],
                library=meta['library'], relock=meta['relock'])

def suite(root, tag):
    if tag in ('fixed5','grid5'):
        grid = tag == 'grid5'
        seconds = grid_seconds if grid else (72, 153, 179, 349)
        spec = ('', 5, False, seconds)
        for sec in seconds:
            end = sec+15 if grid else faults['deep'+str(sec)]
            for kind in ('loss','deep'):
                yield root/tag/f'{kind}{sec}-{end}.gz', spec
    else:
        spec = groups[tag]
        kind = 'deep' if spec[0] else 'loss'
        for sec in spec[-1]:
            yield root/tag/f'{kind}{sec}-{sec+15}.gz', spec


def read_refs(folder):
    ref = trace(logpath(folder, 'clean'))[0]
    with gzip.open(folder/'clean.xyz.csv.gz', 'rt') as f:
        anchor = [tuple(float(row[k]) for k in ('stamp','x','y','z')) for row in csv.DictReader(f)]
    if not anchor or any(x[0]>=y[0] for x,y in zip(anchor,anchor[1:])):
        raise ValueError('Invalid clean export')
    return ref, anchor


def compare(root, ref, anchor, labels, paired=True):
    fields = ('case','offset','start_s','joint','gap_s','dropped','mask','sequence','config')
    for tag in labels:
        baseline = {}
        for version in (('v172', 'v173') if paired else ('v173',)):
            for path,spec in suite(root/version, tag):
                rec = evaluate(path, spec, ref, anchor)
                key = tuple(rec[k] for k in fields)
                if version == 'v172':
                    baseline[rec['case']] = key
                elif paired and key != baseline[rec['case']]:
                    raise ValueError('Non-identical inputs in '+str(path))
                yield dict(version=version, group=tag, **{k:readable(v) for k,v in rec.items()})


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('root', type=Path, help='contains v172/ and v173/ with named group directories')
    p.add_argument('panel', type=Path, help='clean v1.73 panel')
    p.add_argument('groups', nargs='*')
    p.add_argument('--current-only', action='store_true')
    args = p.parse_args()
    if args.groups == ['extended']:
        args.groups = list(additional)
    if args.groups == ['validation']:
        args.groups = list(validation)
    entries = list(compare(args.root, *read_refs(args.panel),
                           args.groups or ['fixed5', 'grid5', *primary], not args.current_only))
    writer = csv.DictWriter(sys.stdout, fieldnames=list(entries[0]), lineterminator='\n')
    writer.writeheader()
    writer.writerows(entries)
