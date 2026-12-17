"""Read only. Point this at independently generated offline run directories."""
import hashlib, json, re, sys
from pathlib import Path
import numpy as np
from evaluate_fixed_libraryf_regions import Trajectory

def sha(path):
    h=hashlib.sha256()
    with path.open("rb") as f:
        for buf in iter(lambda:f.read(1<<20),b""):
            h.update(buf)
    return h.hexdigest()

def evidence(r):
    s=(r/'console.log').read_text(errors='replace')
    row=[l for l in s.splitlines() if ' | stopped | ' in l][-1]
    t=Trajectory(r)
    ms=re.search(r'received (\d+)/(\d+) \| LIO updates (\d+) \| keyframes (\d+).*?warnings (\d+) \| errors (\d+)',row)
    info=dict(zip('lidar imu updates graph_kf warnings errors'.split(),map(int,ms.groups())))
    timing=(r/'timing.txt').read_text()
    values=lambda key:float(re.search(re.escape(key)+r':\s+([0-9.]+)',timing).group(1))
    info['cpu_s']=round(values('User time (seconds)')+values('System time (seconds)'),3)
    info['rss_mib']=values('Maximum resident set size (kbytes)')/1024
    info['wall_s']=int(re.search(r'stopped \| (\d+) s',row)[1])
    steps=np.linalg.norm(np.diff(t.xyz,axis=0),axis=1)
    sigma=steps/np.diff(t.time)
    info.update(poses=len(t.time),first_s=t.time[0],last_s=t.time[-1],last_xyz=t.xyz[-1].tolist(),
        delta_xyz=(t.xyz[-1]-t.xyz[0]).tolist(),z_span_m=float(np.ptp(t.xyz[:,2])),length_m=steps.sum(),
        max_gap_s=np.diff(t.time).max(),max_step_m=steps.max(),p99_mps=np.percentile(sigma,99),max_mps=sigma.max())
    info['files']={k.name:sha(k) for k in sorted((r/'map').iterdir()) if k.is_file()}
    info['extras']={k.name:sha(k) for k in [r/'dense.pcd',r/'uniform.pcd'] if k.is_file()}
    info['map_digest']=hashlib.sha256(json.dumps(info['files'],sort_keys=True).encode()).hexdigest()
    info['time_digest']=hashlib.sha256(t.time.astype('<f8').tobytes()).hexdigest()
    # A real recording such as 'crear' can also start with 'cr'. Only the
    # generated corridor lives on this fixed 76 s clock (see corridor.py).
    is_corridor = 'corridor' in r.name or r.name.startswith(('cr', 'hc'))
    if is_corridor and 1700000000 <= t.time[0] <= t.time[-1] < 1700000077:
        from corridor import truth
        ts=t.time-1700000000
        x,y,h=truth(ts)
        errors=np.linalg.norm(t.xyz-np.stack([x,y,x*0],axis=1),axis=1)
        info['synthetic']=dict(rmse_m=np.mean(errors**2)**.5,last_pose_error_m=errors[-1],
            peak_m=errors.max(),start_s=ts[0],end_s=ts[-1])
        for label,mask in [('straight',ts<53),('turn',(ts>=53)&(ts<=58)),('exit',ts>58)]:
            info['synthetic'][label]=dict(n=int(mask.sum()),rmse_m=np.mean(errors[mask]**2)**.5 if mask.any() else None)
    return info

if __name__=='__main__':
    d={}
    for path in map(Path,sys.argv[2:]):
        a=evidence(path)
        d[path.name]=a
        print(path.name,a['poses'],round(a['rss_mib'],1),a['cpu_s'],a['map_digest'][:8],a['time_digest'][:7],
              np.round(a['delta_xyz'],2),round(a['max_mps'],2),round(a.get('synthetic',{}).get('rmse_m',0),3),flush=True)
    with Path(sys.argv[1]).open('x') as out:json.dump(d,out,indent=2,allow_nan=False)
