"""Compare localization trajectory to the interpolated pose in its own mapping run.
This is a consistency diagnostic on the training route, not ground truth.
"""
import argparse, hashlib, json, re
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from evaluate_fixed_libraryf_regions import Trajectory


def stats(d):
    return dict(zip(('p50', 'p90', 'p95', 'p99', 'max'), np.quantile(d, [.5,.90,.95,.99,1]).tolist()))


def inspect(mapping, loc):
    trajectory = Trajectory(mapping)
    data = np.loadtxt(loc/'trajectory.txt')
    assert data.shape[1] == 8 and np.isfinite(data).all() and (np.diff(data[:,0]) > 0).all()
    details, = (loc/'log').glob('lightning-*/details.*')
    log = details.read_text(errors='replace')
    info = re.findall(r'Localization complete: .*',log)
    t, xyz = data[:,0], data[:,1:4]
    keep = (t >= trajectory.time[0]) & (t <= trajectory.time[-1])
    ts, pos = t[keep], xyz[keep]
    estimate = np.column_stack([np.interp(ts, trajectory.time, c) for c in trajectory.xyz.T])
    d = np.linalg.norm(estimate-pos,axis=1)
    angle = np.rad2deg((trajectory.rotation(ts).inv()*Rotation.from_quat(data[keep,4:])).magnitude())
    tail = ts >= ts[-1]-60
    idx = np.where(d>2)[0]
    idx2 = np.where(d < 2)[0]
    before = (loc/'map-sha256-before.txt').read_text()
    assert before == (loc/'map-sha256-after.txt').read_text()
    hashes = {f:hashlib.sha256((mapping/'map'/f).read_bytes()).hexdigest() for f in ('global.pcd','places.bin')}
    assert all(h in before for h in hashes.values())
    report = dict(completion=info, map_sha256=hashes, exit=int((loc/'exit-code.txt').read_text()),
        rows=len(t), in_map_window=len(ts), outside_window=len(t)-len(ts), times_strictly_increasing=True,
        map_files_unchanged=True, max_delta_s=float(np.diff(t).max()), dr_fallback_events=log.count('使用DR递推pose'),
        ndt_rejections=log.count('NDT match rejected:'), max_quat_norm_error=float(np.max(abs(np.linalg.norm(data[:,4:],axis=1)-1))),
        all_m=stats(d), last_60s_m=stats(d[tail]), all_rotation_deg=stats(angle), last_60s_rotation_deg=stats(angle[tail]),
        final_loc_xyz=pos[-1].tolist(), final_map_xyz=estimate[-1].tolist(), final_gap_m=float(d[-1]),
        final_angle_deg=float(angle[-1]), n_over_2m=len(idx), n_over_5m=int(np.sum(d>5.)),
        continuous_last_over_2m_s=float(ts[-1]-ts[idx2[-1]]) if len(idx2) else None,
        keyframe_first=float(trajectory.time[0]),keyframe_last=float(trajectory.time[-1]),
        first_compared=float(ts[0]), last_compared=float(ts[-1]))
    return report, np.column_stack([ts,d,angle,*pos.T,*estimate.T])


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    for key in ('v1','loc1','v12','loc12','out'):
        ap.add_argument(key,type=Path)
    a=ap.parse_args()
    result={}
    times=[]
    for k,m,l in [('v1',a.v1,a.loc1),('v12',a.v12,a.loc12)]:
        result[k], trace=inspect(m,l)
        print(k, result[k])
        times.append(trace[:,0])
        np.savetxt(a.out.with_name(a.out.stem+'-'+k+'.csv'), trace, delimiter=',', fmt='%.9f',
                   header='timestamp_s,distance_m,angle_deg,loc_x,loc_y,loc_z,map_x,map_y,map_z',comments='')
    result['identical_timestamps']=np.array_equal(*times)
    a.out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
