"""Timing, map support and optional independent staircase odometry checks."""
import argparse, json, re, sqlite3, struct
from pathlib import Path
import numpy as np

def audit(db, run, icp=None):
    file, = (run / "log").glob("lightning-*/details.*")
    logs = file.read_text(errors='replace')
    dbh = sqlite3.connect(db.resolve().as_uri()+"?mode=ro&immutable=1", uri=True)
    sql = """SELECT substr(m.data,5,8) FROM messages m JOIN topics t ON t.id=m.topic_id
             WHERE t.name='/LIDAR/POINTS' ORDER BY m.timestamp, m.id"""
    raw = np.array([s*1e9 + ns for (x,) in dbh.execute(sql) for s,ns in [struct.unpack('<iI',x)]])/1e9
    dbh.close()
    r = np.diff(raw)
    a = np.array([np.fromstring(line,sep=' ') for line in re.findall(r'(?:Odometry sample |trace14 )([^\n]+)', logs)])
    times, xyz = a[:,0], a[:,1:4]
    steps = np.linalg.norm(np.diff(xyz,axis=0),axis=1)
    pending = np.array(re.findall(r'Late lidar buffered (\d+) fresh (\d+)',logs),int).reshape(-1,2)
    checked = np.array(re.findall(r'Late lidar checked (\d+) supported (\d+) accepted ([01]) bracket_s ([.\d]+)',logs),float).reshape(-1,4)
    summary = dict(raw_headers=len(raw), raw_reversals=int((r<0).sum()), worst_reversal_ms=float(max(0,-r.min())*1000),
                   loop_back_errors=logs.count('lidar loop back'), nonincreasing_odom=int((np.diff(times)<=0).sum()),
                   buffered=len(pending), checked=len(checked), accepted=int(checked[:,2].sum()),
                   fused_scans=[int(x) for x in re.findall('Late lidar fused scans (\\d+)',logs)],
                   rejected_or_unbracketed=logs.count('Late lidar unbracketed')+logs.count('Late lidar rejected'),
                   guarded_intervals=logs.count('Skipped lidar without a forward integration interval'),
                   preprocessed=int(pending[:,0].sum()), fresh=int(pending[:,1].sum()), tested=int(checked[:,0].sum()),
                   supported_accepted=int(checked[:,1]@checked[:,2]), max_bracket_s=float(max(checked[:,3], default=0)),
                   first_odom_s=float(times[0]), last_odom_s=float(times[-1]), min_dt_s=float(np.diff(times).min()),
                   odom_updates=len(a), end_xyz_m=xyz[-1].tolist(), end_norm_m=float(np.linalg.norm(xyz[-1])),
                   path_m=float(steps.sum()), max_step_m=float(steps.max()), peak_step_speed_m_s=float((steps/np.diff(times)).max()),
                   min_support=int(a[:,8].min()), median_support=float(np.median(a[:,8])),
                   near_field='Near-field constant velocity' in logs,
                   export_counts=re.findall(r'Map export: graph (\d+) indexed scans (\d+)',logs),
                   final_console=(run/'console.log').read_text(errors='replace').splitlines()[-1])
    if icp:
        refs = json.loads(icp.read_text())
        if len(raw)-len(times) != 3 or np.any(np.diff(raw)<=0):
            raise ValueError("Expected ordered staircase sequence with only the first three initialization scans omitted")
        delta = times-raw[-len(times):]
        summary.update(scan_end_minus_header_s=[float(delta.min()), float(delta.max())])
        assert np.all(np.isfinite(xyz)) and np.all(np.abs(delta)<.16)
        summary["lidar_only_same_scan"] = {}
        for key,row in refs.items():
            data = np.array(row['trajectory'])[-len(times):]
            assert np.max(np.abs(data[:,0]-raw[-len(times):]))<1e-5
            residuals=np.linalg.norm(xyz-data[:,1:],axis=1)
            summary["lidar_only_same_scan"][key] = dict(
                n=len(times),end_offset_m=float(residuals[-1]),median_m=float(np.median(residuals)),
                p95_m=float(np.quantile(residuals,.95)),max_m=float(residuals.max()))
    return summary

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for arg in ('db','run','out'): p.add_argument(arg,type=Path)
    p.add_argument('--icp',type=Path)
    a=p.parse_args()
    report=audit(a.db,a.run,a.icp)
    a.out.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(a.run.name,report['raw_reversals'],report['accepted'],report['supported_accepted'],report['end_norm_m'])
