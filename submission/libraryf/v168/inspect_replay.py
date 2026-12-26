"""Audit an existing replay tree, read only. No ROS, no numpy. Python 3.8+."""
import argparse, csv, gzip, hashlib, json, math, re, sys
from pathlib import Path

EXPECTED = {
    'workstation': {'offline-4','online-4','online-1','drop2-4','drop6-4'},
    'aos': {'online-1','repeat2/online-1','repeat3/online-1','offline-1','drop2-1'},
    'single': {f'{name}-1' for name in ('offline','drop2','drop6','imu2','lidar2','imu6','lidar6')},
}
M20 = 'c055ac9532bcfda4afc98306590d3d73b5f53c6c048ef8cf5fd7bdd3bdc2cd99'
LIB = '2d94aebf7d43c017c54a88d80d1420b68a8a0a9e542e912e8ef21fccfe9834a0'
HEAD = re.compile(r'^[IWEF]\d+ (\d+):(\d+):([0-9.]+)\s+\d+ [^]]+\] (.*)')
SIGNALS = {'imu_reset_log':'imu loop back, clear buffer','lidar_rollback_log':'lidar loop back, dt:',
           'imu_sync_overflow_log':'IMU synchronization queue overflow',
           'lidar_sync_overflow_log':'LiDAR synchronization queue overflow',
           'rollback_log':'timestamp rollback for'}

def guard(condition,msg):
    if not condition:
        raise ValueError(msg)

def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):
            h.update(b)
    return h.hexdigest()

def logs(p):
    first=overflow=None
    counts=dict.fromkeys(SIGNALS,0)
    traces={'raw':[], 'gravity':[]}
    with gzip.open(p,'rt',errors='replace') as f:
        for line in f:
            m=HEAD.match(line)
            if not m:continue
            hh,mm,ss,text=m.groups()
            time=int(hh)*3600+int(mm)*60+float(ss)
            if first is None:first=time
            if overflow is None and 'sensor input queue overflow: dropped ' in text:
                overflow=round((time-first)%86400,6)
            for name,phrase in SIGNALS.items():
                counts[name]+=int(phrase in text)
            for tag,phrase in (('raw','Odometry sample '),('gravity','Gravity odometry ')):
                if text.startswith(phrase):
                    pose=tuple(map(float,text[len(phrase):].split()[:4]))
                    guard(len(pose)==4 and all(map(math.isfinite,pose)),tag+' invalid pose')
                    traces[tag].append(pose)
    guard(first is not None,'no parseable glog records')
    counts['first_overflow_s']=overflow
    for tag,rows in traces.items():
        guard(len(rows)>1,'no usable '+tag+' odometry')
        counts[tag+'_samples']=len(rows)
        counts[tag+'_dt_nonpositive']=sum(b[0]<=a[0] for a,b in zip(rows,rows[1:]))
        counts[tag+'_max_dt_s']=round(max(b[0]-a[0] for a,b in zip(rows,rows[1:])),6)
        counts[tag+'_dz_m']=round(rows[-1][-1]-rows[0][-1],6)
    return counts

def readcsv(path):
    with path.open(newline='') as f:return list(csv.DictReader(f))

def inspect(root,key,suite):
    p=root/key
    meta=json.loads((p/'run.json').read_bytes())
    s=json.loads((p/'summary.json').read_bytes())
    online=meta['case']=='online'
    lib=(p/'mapped.sha').read_text().split()[0]
    guard(lib==(root/'lib.sha256').read_text().split()[0],'wrong shared library')
    guard(meta['exit']==0 and (not online or meta['player_exit']==0),'process failure')
    guard(digest(p/'run.yaml')==meta['config_sha256'],'config mismatch')
    guard(meta['input_counts']==s['input_counts'],'input count mismatch')
    guard(meta['original_sha256'] in ([M20,LIB] if suite=='any' else [M20]),'unexpected original recording')
    if suite!='any':
        case,n=Path(key).name.rsplit('-',1)
        guard(case==meta['case'] and len(set(meta['cpus']))==int(n),'case or CPU assignment mismatch')
        guard(meta['loop_closing'],'loop closure disabled')
    if online:
        guard(meta['player_cpus'] and not set(meta['cpus']).intersection(meta['player_cpus']),'player CPU binding')
    if suite=='aos':
        guard(meta['cpus']==[7] and (not online or meta['player_cpus']==[6]),'AOS CPU assignment')
    if meta['original_sha256']==M20 and meta['case'] in ('online','offline'):
        guard(s['input_counts']==[3575,71464],'incomplete reference input')
    hashes={Path(line.split()[-1]).name:line.split()[0] for line in (p/'output.sha').read_text().splitlines()}
    guard(set(hashes)=={'places.bin','global.pcd'},'missing output digest')
    for name,sha in hashes.items():
        guard(digest(p/'map'/name)==sha,'corrupt '+name)
    report=dict(run=key,revision=meta['source']['revision'],library=lib,
                cpus='+'.join(map(str,meta['cpus'])),player='+'.join(map(str,meta['player_cpus'])),
                seconds=meta['seconds'],config=meta['config_sha256'])
    sensors={r['sensor']:r for r in readcsv(p/'map'/'sensor_counts.csv')}
    warnings=[]
    for i,(k,topic) in enumerate([('lidar','/LIDAR/POINTS'),('imu','/IMU')]):
        a,b,c,loss,evict=(s[field][i] for field in ('input_counts','received','worker','before_callback_loss','evicted'))
        row=sensors[k]
        guard(a-b==loss and b-c==evict and c==int(row['worker']),k+' counts inconsistent')
        if loss or evict:warnings.append(k+'_counts')
        published=None
        if online:
            published=s['publisher']['published'][topic]
            guard(int(row['callbacks'])==b and row['mode']=='online',k+' callback mismatch')
            if published!=a or int(row['query_errors']) or int(row['sampled_publishers_max'])!=1:
                warnings.append(k+'_publisher')
        else:guard(row['mode']=='offline',k+' wrong mode')
        for field,value in [('input',a),('published',published),('received',b),('worker',c),
                            ('before_callback_loss',loss),('evicted',evict),('wait_max_ms',row['wait_max_ms'])]:
            report[k+'_'+field]=value
    guard(s['evictions_reconcile'],'evictions do not reconcile')
    diagnostics=logs(p/'details.gz')
    guard(bool(s['overflow_events'])==(diagnostics['first_overflow_s'] is not None),'overflow mismatch')
    # The guide bins wall time, so always omit the first and final partial bins.
    # Offline replays are unpaced. A short run may have no complete interior bins.
    windows=readcsv(p/'windows.csv')
    guard(windows and [float(r['start_s']) for r in windows]==[10*i for i in range(len(windows))],
          'non-contiguous wall clock windows')
    end=float(windows[-1]['start_s'])-10
    if online:end=min(end,1090 if meta['original_sha256']==LIB else 340)
    wins=[r for r in windows if 10<=float(r['start_s'])<=end]
    guard(not online or wins,'no interior online windows')
    vals=[int(r['corrections']) for r in wins]
    report.update(overflow_events=s['overflow_events'],zero_matches=s['zero_matches'],
                  longest_logged_abnormal_dt_s=s['longest_logged_abnormal_dt_s'],
                  windows=len(vals),corrections_min=min(vals,default=None),corrections_max=max(vals,default=None),
                  corrections=s['corrections'],indexed_poses=s['indexed_poses'],
                  gap_m=round(s['gap_m'],6),saved_dz_m=round(s['delta_xyz_m'][2],6),
                  hwm_mib=round(max(int(r['peak_kib']) for r in readcsv(p/'cpu.csv'))/1024,3))
    guard(math.isclose(math.sqrt(sum(x*x for x in s['delta_xyz_m'])),s['gap_m'],abs_tol=1e-6),'invalid saved gap')
    report.update(diagnostics)
    for name in list(SIGNALS)+['raw_dt_nonpositive','gravity_dt_nonpositive','overflow_events','zero_matches']:
        if report[name]:warnings.append(name)
    if vals and not min(vals):warnings.append('empty_window')
    report.update(global_pcd=hashes['global.pcd'],places_bin=hashes['places.bin'],review_flags='+'.join(warnings))
    return report

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('--suite',choices=['any']+list(EXPECTED),default='any')
    args=parser.parse_args()
    keys=sorted(p.parent.relative_to(args.root).as_posix() for p in args.root.rglob('summary.json'))
    guard(keys,'empty suite')
    if args.suite!='any':
        guard(set(keys)==EXPECTED[args.suite],'missing/extra runs: '+str(set(keys)^EXPECTED[args.suite]))
    rows=[]
    for k in keys:
        try:rows.append(inspect(args.root,k,args.suite))
        except Exception as e:raise ValueError(k+': '+str(e)) from e
    guard(len({r['revision'] for r in rows})==1,'mixed revisions')
    writer=csv.DictWriter(sys.stdout,rows[0].keys(),lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
    return 1 if any(r['review_flags'] for r in rows) else 0

if __name__=='__main__':
    try:sys.exit(main())
    except (KeyError,ValueError,OSError,IndexError,TypeError,EOFError) as e:
        print('Evidence validation error: '+str(e),file=sys.stderr)
        sys.exit(2)
