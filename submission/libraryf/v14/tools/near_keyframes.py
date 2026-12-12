"""Direct check against saved keyframes within 3 ms, no pose interpolation."""
from pathlib import Path
import argparse, json
import numpy as np
from evaluate_fixed_libraryf_regions import Trajectory


def inspect(mapping, loc):
    k = Trajectory(mapping)
    t = np.loadtxt(loc/'trajectory.txt')[:, :4]
    ts = t[:, 0]
    i = np.searchsorted(k.time, ts)
    l, h = np.maximum(0, i-1), np.minimum(len(k.time)-1, i)
    idx = np.where(abs(ts-k.time[l]) <= abs(ts-k.time[h]), l, h)
    dt = abs(ts-k.time[idx])
    near = (dt <= .003) & (ts >= k.time[0]) & (ts <= k.time[-1])
    d = np.linalg.norm(t[:, 1:] - k.xyz[idx], axis=1)
    tail = near & (ts >= ts[ts <= k.time[-1]][-1]-60)
    def stats(mask):
        v = d[mask]
        if not len(v):
            return dict(rows=0)
        return dict(rows=len(v), max_dt_ms=float(np.max(dt[mask])*1e3), median_m=float(np.median(v)),
                    p95_m=float(np.quantile(v,.95)), max_m=float(np.max(v)), over_2m=int((v>2.).sum()))
    return dict(all=stats(near), last_60s=stats(tail)), ts[near]


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for n in ('v1','loc1','v12','loc12','a1','a12','out'):
        p.add_argument(n,type=Path)
    args=p.parse_args()
    results={}
    times=[]
    for key, m, l in [('v1',args.v1,args.loc1),('v12',args.v12,args.loc12),
                      ('refined_v1',args.v1,args.a1),('refined_v12',args.v12,args.a12)]:
        results[key], t=inspect(m,l)
        times.append(t)
    results['identical_timestamps'] = all(np.array_equal(t,times[0]) for t in times)
    print(json.dumps(results,indent=2))
    args.out.write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')
