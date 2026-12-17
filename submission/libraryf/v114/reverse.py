"""Post-hoc robustness check. Run on the same bag with unpacked baseline, our and PR #7 output."""
from road import *
import re
from scipy.spatial.transform import Rotation,Slerp

def graph(t,root):
    log=next((root/'log').glob('lightning-*/details.*')).read_text(errors='replace')
    stamps=np.array(list(map(float,re.findall(r'LIO: graph kf \d+,[^\n]+time: (\d+(?:\.\d+)?)',log))))
    if len(stamps)==0:return t
    ids=np.array([np.argmin(abs(t.time-s)) for s in stamps])
    error=np.max(abs(t.time[ids]-stamps))
    print('matching graph to exported poses',len(stamps),len(set(ids)),error)
    if len(set(ids))!=len(ids) or error>.001:raise ValueError(error)
    t.time=t.time[ids];t.xyz=t.xyz[ids];t.rotation=Slerp(t.time,t.rotation(t.time))
    return t

def run(db,baseline,ours,pr,dest):
    b=Bag(Path(db));roots=list(map(Path,[baseline,ours,pr]))
    trajectories={r.name:load_reference(r) if r.is_file() else graph(Trajectory(r),r) for r in roots}
    import road
    road.Trajectory=lambda r:trajectories[r.name]
    results={}
    for ref in roots:
        reference=trajectories[ref.name]
        plan=freeze(b,reference)
        out=evaluate(b,reference,plan,roots)
        for r in roots:
            t=trajectories[r.name]
            gaps=[np.linalg.norm(np.diff([[np.interp(st,t.time,c) for c in t.xyz.T[:2]] for st in p['sec']],axis=0)) for p in plan['pairs']]
            out[r.name]['xy_gap_p50_m']=np.median(gaps)
            out[r.name]['xy_gap_p90_m']=np.percentile(gaps,90)
        results[ref.name]=dict(plan=plan,scores=out)
    with Path(dest).open('x') as f:json.dump(results,f,indent=2)

if __name__=='__main__':run(*sys.argv[1:])
