"""Attribute the endpoint discrepancy to the outage step and later propagation.

python3 -B height173.py OLD_PANEL NEW_PANEL CONTINUOUS_EVENTS_CSV > height.csv
All vectors are positions in the raw odometry frame, in metres. Full-input
odometry is a paired reference, not an external height survey. Samples for
both runs must match exactly in time. No alignment or extrapolation.
"""
import bisect
import csv
import math
from pathlib import Path
import sys
from score import sample, logpath, trace

def evaluate(old, new, event_file):
    ref, other = (trace(logpath(p, 'clean'))[0] for p in (old,new))
    if ref != other:
        raise ValueError('Clean trajectory changed')
    with event_file.open(encoding='utf8', newline='') as f:
        events = list(csv.DictReader(f))
    if len(events) != 5 or len({x['case'] for x in events}) != len(events):
        raise ValueError('Expected five distinct change cases')
    for row in events:
        name = row['case']
        if int(row['continuous']) != 1:
            raise ValueError('Expected dense log')
        a,b = (trace(logpath(p, name))[0] for p in (old,new))
        if [p[0] for p in a] != [p[0] for p in b]:
            raise ValueError((name,'mismatched timestamps'))
        at = float(row['stamp'])
        i = bisect.bisect_left(a,(at-1.e-5,))
        if not (0<i<len(a)) or abs(a[i][0]-at)>1.e-5 or a[:i]!=b[:i]:
            raise ValueError((name,'unmatched prefix'))
        steps = [('before',i-1),('return',i)]
        for t in [1.,5.,15.,30.,60.,120.]:
            idx = bisect.bisect_left(a,(a[i][0]+t,))
            if idx < len(a) and a[idx][0]-a[i][0]-t < .5:
                steps.append((str(int(t))+'s',idx))
        steps.append(('last',len(a)-1))
        for tag,idx in steps:
            t = a[idx][0]
            ground = sample(ref,t)
            if ground is None:
                raise ValueError((name,'unmatched pose',t))
            d = dict(case=name,sample=tag,t_s=t-ref[0][0],after_s=t-a[i][0],ref_z=ground[2])
            for key,tr in [('172',a),('173',b)]:
                x,y,z = tr[idx][1:]
                d['signed_z_'+key]=z-ground[2]
                d['xy_'+key]=math.dist((x,y),ground[:2])
                d['xyz_'+key]=math.dist((x,y,z),ground)
                d['dz_'+key]=z-tr[0][3]
            d['z_change']=b[idx][3]-a[idx][3]
            d['abs_z_error_change']=abs(d['signed_z_173'])-abs(d['signed_z_172'])
            d['xy_error_change']=d['xy_173']-d['xy_172']
            d['xyz_error_change']=d['xyz_173']-d['xyz_172']
            yield {key:round(k,6) if isinstance(k,float) else k for key,k in d.items()}

if __name__=='__main__':
    data=list(evaluate(*(Path(f) for f in sys.argv[1:])))
    output=csv.DictWriter(sys.stdout, list(data[0]),lineterminator='\n')
    output.writeheader()
    output.writerows(data)
