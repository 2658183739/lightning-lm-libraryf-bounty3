"""External LiDAR-only cross-check. Registers consecutive raw scans in both directions."""
import argparse,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
from evaluate_fixed_libraryf_regions import Bag

def reduce(xyz, leaf):
    return xyz[np.unique(np.floor(xyz/leaf).astype(int),axis=0,return_index=True)[1]].astype(float)
def fit(target,src,pred):
    tree=cKDTree(target)
    nb=target[tree.query(target,k=10)[1]]
    nb-=nb.mean(1,keepdims=True)
    w,v=np.linalg.eigh(nb.transpose(0,2,1)@nb)
    valid=(w[:,0]<0.15*w[:,1])&(w[:,1]>0.002)
    P=pred.copy()
    for k in range(12):
        x=src@P[:3,:3].T+P[:3,3]
        d,j=tree.query(x)
        use=valid[j]&(d<(.26 if k<4 else .16))
        x=x[use];j=j[use]
        n=v[j,:,0]
        b=((target[j]-x)*n).sum(1)
        A=np.column_stack([np.cross(x,n),n])
        weight=1/np.sqrt(1+(b/.035)**2)
        step=np.linalg.lstsq(A*weight[:,None],b*weight,rcond=None)[0]
        Q=np.eye(4);Q[:3,:3]=Rotation.from_rotvec(step[:3]).as_matrix();Q[:3,3]=step[3:]
        P=Q@P
        if np.linalg.norm(step)<1e-5:break
    return P,[len(j),float(np.median(np.abs(b))),float(np.linalg.norm(P[:3,3]))]

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("db",type=Path);ap.add_argument("output",type=Path)
    a=ap.parse_args();bag=Bag(a.db)
    result={}
    for leaf in (.075,.12):
        pts=[reduce(bag.points(i),leaf) for i in range(len(bag.ids))]
        for rev in (False,True):
            p=pts[::-1] if rev else pts
            T=np.eye(4);pred=np.eye(4);res=[];poses=[T]
            for prev,cur in zip(p,p[1:]):
                pred,q=fit(prev,cur,pred)
                T=T@pred;res.append(q);poses.append(T)
            if rev:poses=[np.linalg.inv(T)@x for x in poses[::-1]]
            xyz=np.array(poses)[:,:3,3]
            row=dict(scans=len(pts),end_m=xyz[-1].tolist(),path_m=sum(x[2] for x in res),
                     support_min=min(x[0] for x in res),median_residual_m=float(np.median(np.array(res)[:,1])),
                     max_step_m=max(x[2] for x in res))
            print(leaf,rev,row,flush=True)
            row["trajectory"]=np.c_[bag.time,xyz].tolist()
            result[str(leaf)+("_reverse" if rev else "_forward")]=row
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
if __name__=="__main__":main()
