"""Score all M20 stress replays. Reference trajectories are not ground truth."""
from pathlib import Path
import bisect, csv, gzip, json, math, statistics, sys
root = Path(__file__).resolve().parent
faults = dict(x.split(':') for x in 'deep349:0 deep350:0 deep351:0 deep352:0 deep353:0 deep72:85 deep153:169 deep179:200 past327:353 past287:310'.split())
masks = json.loads(gzip.decompress((root/'masks.json.gz').read_bytes()))
cases = ['clean'] + list(masks) + list(faults)
def logpath(folder, name):
    return folder / (name+'-'+faults.get(name, '0')+'.gz')

def trace(path):
    with gzip.open(path, 'rt', errors='replace') as stream:
        lines = [s.strip() for s in stream]
    tr = [tuple(map(float, s.split('Odometry sample ')[1].split()[:4]))
          for s in lines if 'Odometry sample ' in s]
    if not tr or not all(math.isfinite(x) for row in tr for x in row):
        raise ValueError(f'Invalid trajectory in {path}')
    if any(a[0]>=b[0] for a,b in zip(tr,tr[1:])):
        raise ValueError(f'Unordered output in {path}')
    return tr, lines

def sample(ref, stamp):
    j = bisect.bisect_left(ref, (stamp,))
    if j<len(ref) and ref[j][0]==stamp:
        return ref[j][1:4]
    if j==0 or j==len(ref) or ref[j][0]-ref[j-1][0]>1.:
        return None
    w = (stamp-ref[j-1][0])/(ref[j][0]-ref[j-1][0])
    return tuple(x+(y-x)*w for x,y in zip(ref[j-1][1:4],ref[j][1:4]))

def metrics(tr, ref, prefix):
    e = []
    for stamp,x,y,z in tr:
        q = sample(ref, stamp)
        if q is not None:
            e.append((stamp,math.dist((x,y,z),q),math.dist((x,y),q[:2]),abs(z-q[2])))
    if not e or tr[-1][0]-e[-1][0]>.6:
        raise ValueError('No comparable end of trajectory')
    values = dict(n=len(e), end_s=e[-1][0]-ref[0][0], peak=max(a[1] for a in e),
                  mean=statistics.mean(a[1] for a in e), last=e[-1][1],
                  xy_peak=max(a[2] for a in e), xy_last=e[-1][2],
                  z_peak=max(a[3] for a in e), z_last=e[-1][3])
    return {prefix+'_'+k:v for k,v in values.items()}

def score(name, path, ref, clean, legacy=False):
    meta = json.loads(path.with_suffix('.json').read_text())
    tr, lines = trace(path)
    category = ('fault' if name in faults else 'half_rate' if name.startswith('phase')
                else 'jitter' if name.startswith('jitter') else 'clean' if name=='clean' else 'loss')
    if len(tr)!=meta['frames'] or float(faults.get(name,'0'))!=meta['limit_s']:
        raise ValueError('Frame/stop mismatch '+name)
    if meta['mask']!=(masks[name][0] if name in masks else ''):
        raise ValueError('Mask mismatch '+name)
    record = dict(case=name,group=category,frames=len(tr),duration=tr[-1][0]-tr[0][0],
                  raw_abs_dz=abs(tr[-1][3]-tr[0][3]),**metrics(tr,ref,'fixed'),**metrics(tr,clean,'self'))
    inject = [s.split() for s in lines if s.startswith('GapInject ')]
    if len(inject)!=int(name in faults):
        raise ValueError('Unexpected injection count '+name)
    trials = [s.split() for s in lines if s.startswith('GapPlace ')]
    accept = [s for s in trials if s[6]=='1']
    resumes = [s for s in lines if s.startswith('History resume after ')]
    blocked = 'Map export blocked by unresolved tracking' in meta.get('tail','')
    code = meta['exitcode']
    if code not in (0,1) or (code and (not blocked or not inject)):
        raise ValueError('Unexpected exit '+name)
    if not legacy and meta['exported']!=(code==0):
        raise ValueError('Map and status disagree '+name)
    record.update(exitcode=code, export=('unknown' if legacy else int(meta['exported'])),
                  blocked=int(blocked), attempts=len(trials), accepted=len(accept),
                  resume=len(resumes), search_ms=sum(float(x[7]) for x in trials),
                  accept_s='', resume_s='', confirmed='', within3='', within1='')
    if inject:
        start = float(inject[0][1])
        after = lines[lines.index(' '.join(inject[0]))+1:]
        picks = [i for i,s in enumerate(after) if s.startswith('GapPlace ') and s.split()[6]=='1']
        resume = [s for i,s in enumerate(after) if picks and i>picks[0] and s.startswith('History resume after ')]
        ok = bool(picks and resume and code==0)
        record.update(accept_s=float(after[picks[0]].split()[1])-start if picks else '',
                      resume_s=float(resume[0].split()[-1]) if resume else '', confirmed=int(ok),
                      within3=int(ok and record['self_last']<=3), within1=int(ok and record['self_last']<=1))
    for k in ('lidar_inputs','imu_inputs','sequence','mask','config','src'):
        record[k]=meta[k]
    return {k:round(v,6) if isinstance(v,float) else v for k,v in record.items()}

def save(out, records):
    with out.open('x',newline='',encoding='utf-8') as fp:
        w = csv.DictWriter(fp,fieldnames=list(records[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(records)

def reference():
    with gzip.open(root/'v163-clean.csv.gz','rt') as stream:
        return [tuple(map(float,row)) for row in csv.reader(stream)]

def audit(records, baseline):
    keys = 'lidar_inputs imu_inputs sequence mask config'.split()
    for rec in records:
        n = rec['case']
        rec['coverage_short'] = 0
        if rec['group']=='half_rate':
            continue
        if any(str(rec[k])!=baseline[n][k] for k in keys):
            raise ValueError('Unpaired input or configuration '+n)
        missing = float(baseline[n]['duration'])-rec['duration']
        if abs(missing)>1:
            if not (rec['group']=='fault' and rec['blocked'] and not rec['confirmed']
                    and rec['exitcode']==1 and missing>1):
                raise ValueError('Unequal coverage '+n)
            rec['coverage_short'] = 1
            for k in list(rec):
                if k.endswith('_last'):
                    rec[k] = ''
            print('FAILED incomplete output after lock loss',n,round(missing,3),'s short')
    for group in ('loss','jitter','fault','half_rate'):
        rows = [r for r in records if r['group']==group]
        if not rows:
            continue
        if group=='fault':
            for ver,data in [('v167',[baseline[r['case']] for r in rows]),('current',rows)]:
                print(ver,group,len(data),{k:sum(int(r[k]) for r in data) for k in
                                         ('confirmed','within3','within1','blocked')})
            continue
        for k in ('fixed_peak','fixed_last','fixed_mean','self_peak','self_last'):
            now = [r[k] for r in rows]
            print(group,k,len(rows),'mean',round(statistics.mean(now),4),'worst',round(max(now),4),end=' ')
            if group!='half_rate':
                old = [float(baseline[r['case']][k]) for r in rows]
                delta = [x-y for x,y in zip(now,old)]
                print('previous',round(statistics.mean(old),4),'better/worse by >0.1m',
                      sum(x<-.1 for x in delta),sum(x>.1 for x in delta))
            else:
                print()

if __name__=='__main__':
    if len(sys.argv)!=3 and not (len(sys.argv)==4 and sys.argv[3]=='--partial'):
        raise SystemExit('python3 score.py PANEL_RESULTS NEW.csv [--partial]')
    folder = Path(sys.argv[1])
    clean = trace(logpath(folder,'clean'))[0]
    ref = reference()
    selected = [n for n in cases if len(sys.argv)==3 or logpath(folder,n).is_file()]
    records = [score(n,logpath(folder,n),ref,clean) for n in selected]
    print('Scored',len(records),'of',len(cases),'cases')
    with (root/'baseline.csv').open(encoding='utf-8') as fp:
        baseline = {r['case']:r for r in csv.DictReader(fp)}
    audit(records,baseline)
    save(Path(sys.argv[2]),records)
