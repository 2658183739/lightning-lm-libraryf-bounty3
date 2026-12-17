"""Blind selection on the upstream baseline, before inspecting either solver."""
import sys,json,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from evaluate_fixed_libraryf_regions import Bag,Trajectory,flat_cells

def load_reference(p):
    if p.is_dir():
        return Trajectory(p)
    from scipy.spatial.transform import Slerp, Rotation
    t=Trajectory.__new__(Trajectory)
    with np.load(p,allow_pickle=False) as a:
        t.time=a['time']
        t.xyz=a['xyz']
        t.rotation=Slerp(t.time,Rotation.from_quat(a['quat']))
    return t

def freeze(bag,t):
    ids=np.unique(bag.nearest(t.time[1:-1]))
    xy=np.array([np.interp(bag.time[ids],t.time,x) for x in t.xyz.T[:2]]).T
    options=[]
    for i,j in sorted(cKDTree(xy).query_pairs(2.0)):
        a,b=map(int,ids[[i,j]])
        dt=bag.time[b]-bag.time[a]
        if dt>=60:
            options.append(dict(ids=list(map(int,bag.ids[[a,b]])),sec=list(bag.time[[a,b]]),
                                baseline_xy_m=float(np.linalg.norm(xy[i]-xy[j])),dt_s=float(dt)))
    selected=[]
    while len(selected)<25:
        def key(c):
            diversity=min((sum((a-b)**2 for a,b in zip(c['sec'],z['sec'])) for z in selected),default=0)
            return -diversity,c['baseline_xy_m'],c['ids']
        cur=min(options,key=key)
        options=[o for o in options if not set(cur['ids']).intersection(o['ids'])]
        selected.append(cur)
    return dict(policy='nearest baseline keyframe scans, <=2m and >=60s. First closest XY, then farthest in (ta,tb); no scan reuse. Raw local z [-1.6,-0.25], range<=12m; 0.5m cells >=3 pts, P90-P10<=15cm, >=20 matches per pair. No max residual cut.',pairs=selected)

def summary(v):
    return dict(n=len(v),**(dict(zip(('p50_cm','p90_cm','p95_cm','max_cm'),np.percentile(np.array(v)*100,[50,90,95,100]))) if len(v) else {}))

def clouds(t,bag,idx):
    p=bag.points(idx)
    p=p[(p[:,2]>=-1.6)&(p[:,2]<=-.25)&(np.linalg.norm(p,axis=1)<=12)]
    return t.world(bag.time[idx],p)

def fixed(c):
    group={}
    for i,k in enumerate(map(tuple,np.floor(c[:,:2]/.5).astype(int))):
        group.setdefault(k,[]).append(i)
    return {k:group[k] for k in flat_cells(c)}

def evaluate(bag,ref,plan,runs):
    lookup={int(v):i for i,v in enumerate(bag.ids)}
    ts={r.name:Trajectory(r) for r in runs}
    output={}
    for number,row in enumerate(plan['pairs']):
        ij=[lookup[j] for j in row['ids']]
        aa,bb=[fixed(clouds(ref,bag,i)) for i in ij]
        keys=sorted(aa.keys()&bb.keys())
        for name,t in ts.items():
            out=output.setdefault(name,{'pairs':[],'native':[],'fixed':[],'kf':len(t.time),'last_z_m':t.xyz[-1,2]})
            pair=dict(ids=row['ids'],covered=all(t.covers(bag.time[i]) for i in ij))
            out['pairs'].append(pair)
            if not pair['covered']: continue
            a,b=[clouds(t,bag,i) for i in ij]
            x,y=flat_cells(a),flat_cells(b)
            native=[abs(x[k]-y[k]) for k in sorted(x.keys()&y.keys())]
            shared=[abs(np.median(a[aa[k],2])-np.median(b[bb[k],2])) for k in keys]
            for which,v in [('native',native),('fixed',shared)]:
                pair[which]=summary(v)
                if len(v)>=20: out[which].extend(v)
    for name,out in output.items():
        for w in ('native','fixed'):
            out[w]=summary(out[w])
            out[w]['used']=sum(p.get(w,{}).get('n',0)>=20 for p in out['pairs'])
        print(name,out['kf'],out['native'],out['fixed'],flush=True)
    return output

if __name__=='__main__':
    mode,db,base,plan,*rest=sys.argv[1:]
    bag=Bag(Path(db));ref=load_reference(Path(base));p=Path(plan)
    if mode=='freeze':
        with p.open('x') as f:json.dump(freeze(bag,ref),f,indent=2)
        print(hashlib.sha256(p.read_bytes()).hexdigest(),p)
    elif mode=='score':
        out=evaluate(bag,ref,json.loads(p.read_text()),list(map(Path,rest[1:])))
        with Path(rest[0]).open('x') as f:json.dump(dict(plan_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),scores=out),f,indent=2)
    else:raise ValueError(mode)
