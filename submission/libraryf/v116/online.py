"""Keep full original audit plus a same-sensor-time consistency check."""
from pathlib import Path
import csv, json, re,sys, numpy as np

def poses(path):
    with (path/'loc/outputs.csv').open() as f:
        return {int(row['stamp_ns']):np.array([float(row[k]) for k in 'xyz'])
                for row in csv.DictReader(f) if row['stream']=='pose'}

def assess(path,reference):
    root=path/'loc'
    audit=json.loads((root/'audit.json').read_text())
    rows=poses(path)
    common=sorted(reference.keys() & rows.keys())
    if common:
        diff=np.array([np.linalg.norm(rows[t]-reference[t]) for t in common])
        audit['vs_reference_m']={'n':len(diff),'fraction_of_reference':len(diff)/len(reference),
            'median':np.median(diff),'p95':np.percentile(diff,95),'max':diff.max()}
    events=[]
    for f in sorted((root/'log').glob('*/details.*')):
        events.extend([list(map(int,r)) for r in re.findall(
            r'Localization budget level=(\d+) messages=(\d+) bytes=(\d+)',f.read_text(errors='replace'))])
    audit['budget_transitions']=events
    print(path.name,audit.get('status'),len(rows),len(events),audit.get('vs_reference_m',{}))
    return audit

if __name__=='__main__':
    paths=list(map(Path,sys.argv[2:]))
    ref=poses(paths[0])
    assert ref
    with open(sys.argv[1],'x') as out:
        json.dump({'reference':paths[0].name,'runs':{r.name:assess(r,ref) for r in paths}},out,indent=2,allow_nan=False)
