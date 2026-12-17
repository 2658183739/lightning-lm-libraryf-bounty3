"""Fixed one-second grid. Interpolate inside the exported trajectory only."""
import json, sys
from pathlib import Path
from evaluate_fixed_libraryf_regions import Trajectory
from corridor import truth
import numpy as np

def score(root, graph_only=False):
    t=Trajectory(root)
    if graph_only:
        import re
        from reverse import graph
        t=graph(t,root)
        counts=re.findall(r"LIO updates [0-9]+ [|] keyframes ([0-9]+)",(root/"console.log").read_text(errors="replace"))
        if not counts or len(t.time)!=int(counts[-1]):
            raise ValueError(f"unverified graph count for {root}")
    s=np.arange(1.,71.)
    times=t.time-1700000000
    if times[0]>s[0] or times[-1]<s[-1]:
        raise ValueError((root,times[0],times[-1]))
    x,y,_=truth(s)
    pred=np.stack([np.interp(s,times,c) for c in t.xyz.T],axis=1)
    err=np.linalg.norm(pred-np.stack([x,y,x*0],axis=1),axis=1)
    rmse=lambda a:np.mean(a*a)**.5
    return dict(rmse_m=rmse(err),straight_m=rmse(err[s<53]),turn_m=rmse(err[(s>=53)&(s<=58)]),
                exit_m=rmse(err[s>58]),peak_m=err.max(),max_interp_gap_s=np.diff(times).max())

if __name__=='__main__':
    only=sys.argv[2]=="--graph-only"
    res={r.name:score(r,only) for r in map(Path,sys.argv[3 if only else 2:])}
    with Path(sys.argv[1]).open('x') as f:json.dump(res,f,indent=2,allow_nan=False)
    for k,v in res.items():print(k,*(round(x,3) for x in v.values()))
