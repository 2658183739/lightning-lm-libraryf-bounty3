"""Compare gap decisions and logged trusted MapIncremental calls with a clean replay.
Usage: python3 events173.py PREVIOUS/panel CURRENT/panel > events.csv
The optional --continuous flag requires both capture_writes.sh directories.
GapWrite records a call, not successful point insertion. Standard panel logging
is sparse. Its first logged call bounds the first call from above in trajectory
time. Neither mode measures compute latency or uses ground truth.
"""
import argparse, bisect, csv, json, math, sys
from pathlib import Path
from score import cases, logpath, masks, trace, sample

CAPTURE_CASES = ('n3', 'n5', 'fresh_z2', 'post_z8', 'jitter_y6')
INPUT_FIELDS = ('mask', 'sequence', 'config', 'lidar_inputs', 'imu_inputs', 'omitted')

def series(lines, tag):
    return [tuple(map(float,s.split()[1:])) for s in lines if s.startswith(tag+' ')]

def changed(lines):
    events = {e[0]: 'grade' for e in series(lines, 'GapGrade')}
    events.update({e[0]: 'trace' for e in series(lines, 'GapTrace') if e[-1]==1})
    return events

def capture_pair(prev, curr, case):
    pair = []
    inputs = []
    for folder in (prev, curr):
        path = logpath(folder, case)
        meta = json.loads(path.with_suffix('.json').read_text())
        tr, lines = trace(path)
        if (meta.get('continuous_writes') is not True or meta['test'] != case
                or meta['tag'] != 'natural' or meta['limit_s'] != 0
                or meta['frames'] != len(tr) or meta['exitcode'] or not meta['exported']
                or meta['mask'] != (masks[case][0] if case != 'clean' else '')):
            raise ValueError((path, 'not a complete continuous capture'))
        if not any(s.startswith('GapWrite ') for s in lines):
            raise ValueError((path, 'no trusted MapIncremental call logged'))
        inputs.append(tuple(meta[k] for k in INPUT_FIELDS))
        pair.append((tr, lines))
    if inputs[0] != inputs[1]:
        raise ValueError((case, 'different replay inputs'))
    return pair

def audit(prev, curr, continuous=False):
    if continuous:
        (ref, _), (other, _) = capture_pair(prev, curr, 'clean')
    else:
        ref, other = (trace(logpath(x,'clean'))[0] for x in (prev,curr))
    if other != ref:
        raise ValueError('Clean replay changed, recompute with both references')
    def error(stamp, position):
        xyz = sample(ref, stamp)
        return math.dist(position,xyz) if xyz else None
    for case in (CAPTURE_CASES if continuous else cases):
        if continuous:
            a,b = capture_pair(prev,curr,case)
        else:
            a,b = (trace(logpath(x,case)) for x in (prev,curr))
        if a[0]==b[0]: continue
        old,new = map(changed,(a[1],b[1]))
        for stamp in sorted(set(new)|set(old)):
            if old.get(stamp)==new.get(stamp): continue
            row = dict(case=case,kind=new.get(stamp,'withdrawn'),stamp=stamp,
                       time_s=stamp-ref[0][0],continuous=int(continuous))
            for k,(tr,lines) in [('172',a),('173',b)]:
                def put(field,v):
                    row[field+'_'+k]=v
                prior=next((t for t in series(lines,'GapPrior') if abs(t[0]-stamp)<1e-5),None)
                if prior is None: raise ValueError((case,k,'no prior'))
                i=bisect.bisect_left(tr,(stamp-1e-5,))
                if not 0<i<len(tr) or abs(stamp-tr[i][0])>1e-5:
                    raise ValueError((case,k,'missing aligned pose sample'))
                start,end=tr[i-1],tr[i]
                p,q=sample(ref,start[0]),sample(ref,end[0])
                if not p or not q: raise ValueError((case,k,'reference not covered'))
                put('gap_s',end[0]-start[0])
                put('clean_step_z',q[2]-p[2])
                put('step_z',end[3]-start[3])
                put('abs_step_z_error',abs(end[3]-start[3]-q[2]+p[2]))
                put('pre_3d',error(start[0], start[1:]))
                put('post_3d',error(end[0],end[1:]))
                put('end_3d',error(tr[-1][0],tr[-1][1:]))
                put('end_abs_z',abs(tr[-1][3]-tr[0][3]))
                writes=[w for w in series(lines,'GapWrite') if w[0]>=stamp-1e-5]
                put('first_logged_write_s',writes[0][0]-stamp if writes else None)
                put('first_logged_write_3d',error(writes[0][0],writes[0][-3:]) if writes else None)
                within=[w for w in writes if w[0]<=stamp+5.]
                put('write_count_5s',len(within))
                distances=[error(w[0],w[-3:]) for w in within]
                if None in distances:
                    raise ValueError((case,k,'clean reference does not cover 5s call samples'))
                put('logged_write_peak_5s',max(distances,default=None))
                put('held_writes',sum(bool(w[1]) for w in writes))
            yield {a:round(b,6) if isinstance(b,float) else b for a,b in row.items()}

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('prev',type=Path)
    parser.add_argument('curr',type=Path)
    parser.add_argument('--continuous',action='store_true')
    data=list(audit(**vars(parser.parse_args())))
    if not data: raise SystemExit('No changed events found')
    writer=csv.DictWriter(sys.stdout,list(data[0]))
    writer.writeheader()
    writer.writerows(data)
