"""Compare two archived replay panels. No ROS imports, map writes or bag access."""
import argparse
import csv
import gzip
import json
from pathlib import Path

import numpy as np


def match(x,y,tol=.0002):
    j=np.searchsorted(y[:,0],x[:,0]).clip(1,len(y)-1)
    j-=(abs(y[j-1,0]-x[:,0]) < abs(y[j,0]-x[:,0]))
    i=np.where(abs(y[j,0]-x[:,0])<=tol)[0]
    assert len(set(j[i]))==len(i)
    return i,j[i]


def saved(folder,test):
    return np.loadtxt(folder/(test+'.xyz.csv.gz'),delimiter=',',skiprows=1)


def get(f):
    raw=[];g=[];rest=[]
    with gzip.open(f,'rt') as handle:
        for line in handle:
            if line.startswith('Odometry sample '):raw.append(list(map(float,line.split()[2:])))
            elif line.startswith('Gravity odometry '):g.append(list(map(float,line.split()[2:])))
            else:rest.append(line)
    return np.array(raw),np.array(g),rest


panels={'gate':('gate',7),'long':('long',10),'end':('end',5),'near':('near',14),
        'shift':('shift',30),'extra':('extra',12),'fresh':('fresh',16),'holdout':('holdout',16),'unseen-rc':('unseen-rc',12),
        'future-rc':('future-rc',16),'blind-rc':('blind-rc',16)}
gaps=['long','end','near']
def dump(name,rows):
    with (E/(name+'.csv')).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)),lineterminator='\n')
        w.writeheader();w.writerows(rows)
def logs(folder,key):
    p,=folder.glob(key+'-*.json')
    j=json.loads(p.read_text())
    raw,y,ls=get(p.with_suffix('.gz'))
    assert j['test']==key and j['exported']==(j['exitcode']==0)
    s=saved(folder,key) if j['exported'] else None
    return j,raw,y,s,ls
def bracket(x,y):
    if not len(x) or len(y)<2:
        return np.empty((0,3)),np.array([])
    assert np.all(np.diff(y[:,0])>0)
    j=np.searchsorted(y[:,0],x[:,0])
    ok=(j>=1)&(j<len(y))
    z=x[ok]
    j=j[ok]
    d=y[j,0]-y[j-1,0]
    ok=d<=.220
    z=z[ok]
    j=j[ok]
    wt=((z[:,0]-y[j-1,0])/d[ok])[:,None]
    return z[:,1:4]-((1.-wt)*y[j-1,1:4]+wt*y[j,1:4]), d[ok]


def compare(x,y):
    if len(x)==0:return np.empty((0,3))
    i,j=match(x,y)
    return x[i,1:4]-y[j,1:4]
def errors(d):
    if not len(d):return dict(n=0)
    dist=np.linalg.norm(d,axis=1)
    return dict(n=len(d),first=dist[0],p90=np.quantile(dist,.9),peak=max(dist),xy_peak=max(np.linalg.norm(d[:,:2],axis=1)),
                z_peak=max(abs(d[:,2])),last=dist[-1])
def integrity(logs):
    line=next((l.split() for l in logs if l.startswith('Integrity arc ')),[])
    return {k:float(v) for k,v in zip(line[1::2],line[2::2])}
def risk(data):
    if not data or data['missing']<=max(3.,.08*data['duration']):return None
    return np.hypot(data['chord']/(2.+.01*data['arc']),data['gravity']/max(3.,1.+.01*data['arc']))
def evaluate(selection):
    refs=[logs(folder,'clean') for folder in (B/'gate',Z/'gate')]
    paired=[];post=[]
    for panel in selection:
        old,count=panels[panel]
        files=sorted((Z/panel).glob('*-*.json'))
        assert len(files)==count,(panel,len(files),count)
        for p in files:
            key=p.stem.rsplit('-',1)[0]
            base=B/old
            if not list(base.glob(key+'-*.json')):base=B/'gate'
            a,b=both=[logs(folder,key) for folder in (base,p.parent)]
            for k in ('mask','omitted','sequence','config','exe','limit_s','gap_s','joint','lidar_inputs','imu_inputs'):
                assert a[0][k]==b[0][k],(panel,key,k,a[0][k],b[0][k])
            assert all(r[0]['library']==ref[0]['library'] for r,ref in zip(both,refs)),(panel,key,'lib')
            q=dict(panel=panel,test=key,mask=a[0]['mask'],sequence=a[0]['sequence'],omitted=a[0]['omitted'],
                   raw_equal=int(np.array_equal(a[1],b[1])),level_equal=int(np.array_equal(a[2],b[2])),
                   saved_equal=int(np.array_equal(a[3],b[3])) if a[3] is not None and b[3] is not None else None)
            for side,(j,x,y,s,ls),(_,cx,cy,cs,_) in zip(['old','new'],both,refs):
                row=dict(exported=int(j['exported']),library=j['library'],frames=len(x),trusted=len(y))
                data=integrity(ls)
                flag=risk(data)
                row.update(data,fraction=flag,blocked=next((l.strip() for l in ls if 'Map export blocked' in l),''))
                if s is not None:
                    assert not row['blocked'] and data
                    diff=compare(s,cs)
                    if len(diff):
                        row.update(saved_n=len(diff),saved_max=max(np.linalg.norm(diff,axis=1)),saved_z=max(abs(diff[:,2])))
                if panel in gaps:
                    stamp,=[float(l.split()[2]) for l in ls if l.startswith('History hold ')]
                    waits=[float(l.split()[3]) for l in ls if l.startswith('History resume after ')]
                    assert len(waits)<=1
                    row.update(wait=waits[0] if waits else None,witness=sum('History level witness ' in l for l in ls))
                    for name,u,v in [('front',x,cx),('trusted',y,cy),('level_vs_map',y,cs),('saved',s,cs)]:
                        if u is None:continue
                        w=u[u[:,0]>=stamp-.0002]
                        if name=='trusted':
                            # A last-frame release may leave zero usable published poses.
                            assert not len(w) or (waits and w[0,0]>=stamp+waits[0]-.005),(panel,key,waits,len(w))
                            row.update(trusted_post=len(w),first_output=w[0,0]-stamp if len(w) else None)
                        for method,d in [('exact',compare(w,v)),('interpolated',bracket(w,v)[0])]:
                            post.append(dict(panel=panel,test=key,version=side,output=name,method=method,
                                             post=len(w),wait=row['wait'],witness=row['witness'],**errors(d)))
                q.update({side+'_'+k:v for k,v in row.items()})
            paired.append(q)
        local=[r for r in paired if r['panel']==panel]
        print(panel,len(local),*[sum(r[k] or 0 for r in local) for k in ('raw_equal','level_equal','saved_equal','old_exported','new_exported')])
        for r in local:
            if r['new_exported']!=r['old_exported']:print('changed',r['test'],r.get('old_saved_max'),r['new_blocked'])
    if len(selection)==len(panels):
        dump('paired',paired)
        dump('post_gap',post)
    elif 'long' in selection:
        for r in post:
            if r['output']=='trusted' and r['method']=='interpolated' and r['panel']=='long':
                print(r['test'],r['version'],r['wait'],r['witness'],r['n'],*[round(r.get(k,-1),3) for k in ('first','peak','xy_peak','z_peak')])


def events(root,panel):
    for p in sorted((root/panel).glob('loss*-0.gz')):
        _,y,ls=get(p)
        queries=[l.split() for l in ls if l.startswith('GapSurvey ')]
        costs=[float(q[9]) for q in queries]
        waits=[float(l.split()[-1]) for l in ls if l.startswith('History resume after ')]
        holds=[float(l.split()[2]) for l in ls if l.startswith('History hold ')]
        await_fit=[float(l.split()[2]) for l in ls if l.startswith('GapAwait ')]
        merge=[list(map(int,l.split()[2:])) for l in ls if l.startswith('RecoveryCheck merge ')]
        commit=[list(map(int,l.split()[2:])) for l in ls if l.startswith(('RecoveryCheck commit ', 'RecoveryLayer staged '))]
        assert len(merge)<=1 and len(commit)<=1 and len(waits)<=1
        if commit and commit[0][1]:
            assert merge and 2<=merge[0][1]<=8 and merge[0][2]==commit[0][1] and commit[0][0]>=3
            assert 0<waits[0]<=45
        samples=resets=0
        errors=[]
        last=None
        for l in ls:
            if not l.startswith('RecoveryCheck local '): continue
            a=l.split()
            n=int(a[3])
            t=float(a[2])
            v=np.array(a[5:8],float)
            j=np.argmin(abs(clean[:,0]-t))
            if n==0:
                resets+=1
                last=None
            samples+=1
            anchor=clean[j,1:4]
            if abs(clean[j,0]-t)>.005:
                b=np.searchsorted(clean[:,0],t)
                if b==0 or b==len(clean) or clean[b,0]-clean[b-1,0]>.220:
                    last=None
                    continue
                alpha=(t-clean[b-1,0])/(clean[b,0]-clean[b-1,0])
                anchor=clean[b-1,1:4]+alpha*(clean[b,1:4]-clean[b-1,1:4])
            if last is not None and n==last[0]+50:
                d=abs(np.linalg.norm(v-last[1])-np.linalg.norm(anchor-last[2]))
                errors.append(d)
            last=n,v,anchor
        yield dict(panel=panel,test=p.name[:-5],surveys=len(costs),search_sum_ms=round(sum(costs),3),
                   max_search_ms=max(costs,default=''),seeds=sum(int(q[4]) for q in queries),
                   wait_s=waits[0] if waits else '',holds=len(holds),
                   await_frames=len(await_fit),support_over_022=sum(s>.22 for s in await_fit),local_grids=resets,
                   length_checks=len(errors),length_abs_median_m=round(float(np.median(errors)),5) if errors else '',
                   length_abs_max_m=round(max(errors),5) if errors else '',
                   accepted_slices=merge[0][1] if merge else 0,staged_points=merge[0][2] if merge else 0,
                   followups=commit[0][0] if commit else 0,overlay_or_legacy_points=commit[0][1] if commit else 0,
                   quarantined=int(any(l.startswith('Quarantine disconnected') for l in ls)))



def local_lines(ls):
    return [s for s in ls if s.startswith('RecoveryCheck local ') and int(s.split()[3])%50==0]


def validate_inputs(a, b):
    for k in ('mask','omitted','sequence','config','exe','limit_s','gap_s','joint','lidar_inputs','imu_inputs'):
        assert a[0][k]==b[0][k],(k,a[0][k],b[0][k])


def restore_test():
    from scipy.spatial import cKDTree
    baseline = B/'long'
    combined = []
    refs = []
    for label,folder in (('old',B),('new',Z)):
        for row in events(folder,'long'):
            key=row['test']
            base=logs(baseline,key)
            j,x,y,s,ls=loaded=logs(folder/'long',key)
            proof=folder/'d2run'
            probe=logs(proof,key)
            validate_inputs(loaded,probe)
            assert local_lines(ls)==local_lines(probe[4]), (key,label,'track')
            assert np.array_equal(x,probe[1]) and np.array_equal(y,probe[2]), (label,key,'trajectory')
            assert np.array_equal(s,probe[3])
            records=[a for a in ls if a.startswith('History hold ')]
            assert len(records)==1
            t,gap=map(float,records[0].split()[2:5:2])
            old=clean[clean[:,0]<t-gap+.01,1:4]
            new=clean[clean[:,0]>=t-.005]
            dist,_=cKDTree(old).query(new[:,1:4])
            entry=new[dist<3,0].min()-t
            row.update(version=label,checkpoints=len(local_lines(ls)),probe_equal=1,entry_s=round(entry,5),
                       since_entry_s=round(row['wait_s']-entry,5) if row['wait_s']!='' else '')
            combined.append(row)
            if label=='new':
                assert np.array_equal(base[1][base[1][:,0]<t-.005],x[x[:,0]<t-.005])
                refs.append((key,row['since_entry_s']))
    assert len(combined)==20
    dump('island',combined)
    print('matched probes',len(combined),refs)


def height(ls):
    a=next((s.split()[2:] for s in ls if s.startswith('Paired heights ')),[])
    return dict(zip(a[::2],a[1::2]))


def inspect():
    old_cases=Path(__file__).resolve().parent.parent/'v179/evidence/veto.csv'
    with old_cases.open() as f:
        prior={(r['panel'],r['test']):r for r in csv.DictReader(f)}
    records=[]
    for panel in panels:
        if panel in gaps:continue
        for p in sorted((Z/panel).glob('*-*.json')):
            key=p.stem.rsplit('-',1)[0]
            a=logs(B/panel,key)
            new=logs(Z/panel,key)
            r=dict(panel=panel,test=key,prior_max_m=prior.get((panel,key),{}).get('prior_max_m',''))
            for side,d in [('old',a),('new',new)]:
                r[side+'_exported']=int(d[0]['exported'])
                r.update({side+'_'+k:v for k,v in height(d[4]).items()})
            records.append(r)
    assert len(records)==125
    dump('height_checks',records)


def smoke():
    out=[]
    c=logs(B/'gate','clean')
    for name,panel in [('verify4','long'),('verify5','extra'),('verify6','holdout')]:
        for p in sorted((Z/name).glob('*-*.json')):
            k=p.stem.rsplit('-',1)[0]
            a=logs(B/panel,k)
            b=logs(Z/name,k)
            validate_inputs(a,b)
            if (Z/panel/p.name).is_file():
                q=logs(Z/panel,k)
                validate_inputs(q,b)
                assert q[0]['library']==b[0]['library']
                assert all(np.array_equal(q[i],b[i]) for i in (1,2,3)), (name,panel,k)
                assert height(b[4])==height(q[4])
            r=dict(panel=panel,test=k,sequence=b[0]['sequence'],library=b[0]['library'])
            for side,d in [('old',a),('new',b)]:
                r[side+'_exported']=int(d[0]['exported'])
                r[side+'_drift']=height(d[4]).get('gravity_drift')
                r[side+'_wait']=next((s.split()[3] for s in d[4] if s.startswith('History resume after ')),None)
                r[side+'_layer_or_legacy']=next((s.split()[-1] for s in d[4] if s.startswith(('RecoveryCheck commit ', 'RecoveryLayer staged '))),0)
                if d[3] is not None:
                    delta=errors(compare(d[3],c[3]))
                    r[side+'_n']=delta['n']
                    r[side+'_peak_m']=delta.get('peak')
            out.append(r)
    assert len(out)==9
    dump('pilot',out)


if __name__=='__main__':
    args=argparse.ArgumentParser(description=__doc__)
    for k in ('old','new','output'):
        args.add_argument(k,type=Path)
    args.add_argument('--only',choices=['long','pilot'])
    a=args.parse_args()
    B,Z,E=a.old,a.new,a.output
    assert __debug__
    E.mkdir(exist_ok=True)
    clean=logs(B/'gate','clean')[1]
    if a.only!='long':
        smoke()
    if a.only!='pilot':
        restore_test()
    if not a.only:
        inspect()
        evaluate(list(panels))
