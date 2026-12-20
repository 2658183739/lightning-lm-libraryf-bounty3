"""Measure fixed-pair support before and after the flat-cell filters. No ICP."""
from pathlib import Path
import numpy as np,sys,json,csv
from evaluate_fixed_libraryf_regions import Bag,Trajectory,flat_cells
from evaluate_common_cells import in_anchor_frame
bag=Bag(Path(sys.argv[1])); t=Trajectory(Path(sys.argv[2]))
pairs=json.loads(Path(sys.argv[3]).read_text())['fixed_scan_pairs']
lookup={int(v):i for i,v in enumerate(bag.ids)}
def groups(x):
 keys=np.floor(x[:,:2]*2).astype(np.int64)
 k,n=np.unique(keys[:,0]*100000+keys[:,1],return_counts=True)
 return k,k[n>=3]
def pose(k):return t.world(bag.time[k],np.zeros((1,3)))[0]
def yaw(k):
 v=t.rotation(bag.time[k]).as_matrix()[:2,0]
 return np.arctan2(v[1],v[0])
def both(x,y):return len(np.intersect1d(x,y,assume_unique=True))
with open(sys.argv[4],'w',newline='') as f:
 w=csv.writer(f); w.writerow('region a b radius_s center_dist_m xy_m abs_dz_m yaw_deg scans_a scans_b points_a points_b common_near15_xy common_xy common_3pt flat_common pass20 p90_m over10cm over1m'.split())
 for label in ('west_revisit','upper_curve'):
  for a,b in pairs[label]:
   i,j=lookup[a],lookup[b]
   for radius in (0,6):
    def pool(k):
     ids=[u for u in np.flatnonzero(abs(bag.time-bag.time[k])<=radius+.002) if t.covers(bag.time[u]) and (radius or u==k)]
     x=np.vstack([in_anchor_frame(t,u,i,bag) for u in ids])
     near=np.concatenate([np.sum(bag.points(u)**2,axis=1)<=225 for u in ids])
     return len(ids),len(x),groups(x[near])[0],*groups(x),flat_cells(x)
    n,p,r,u,h,x=pool(i);m,q,s,v,g,y=pool(j)
    dz=[abs(y[k]-x[k]) for k in x.keys()&y.keys()]
    w.writerow([label,a,b,radius,np.linalg.norm(pose(i)-pose(j)),np.linalg.norm((pose(i)-pose(j))[:2]),abs((pose(i)-pose(j))[2]),abs(np.angle(np.exp(1j*(yaw(i)-yaw(j))),deg=True)),n,m,p,q,both(r,s),both(u,v),both(h,g),len(dz),int(len(dz)>=20),np.quantile(dz,.9) if len(dz)>=20 else '',sum(z>.1 for z in dz),sum(z>1 for z in dz)]);f.flush()
