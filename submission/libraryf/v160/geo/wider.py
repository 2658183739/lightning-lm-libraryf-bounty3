"""Local-frame upper bend sensitivity. Same scan IDs and flat cells as coverage.py."""
from pathlib import Path
import json, sys, csv, hashlib
import numpy as np
from evaluate_fixed_libraryf_regions import Bag, Trajectory, flat_cells
from evaluate_common_cells import in_anchor_frame

def measure(t, i, j, radius):
    def pool(k):
        idx = np.flatnonzero(np.abs(bag.time - bag.time[k]) <= radius + .002)
        batch = [in_anchor_frame(t, u, i, bag) for u in idx if t.covers(bag.time[u])]
        return flat_cells(np.vstack(batch)) if batch else {}
    x,y=pool(i),pool(j)
    return [abs(x[key] - y[key]) for key in sorted(x.keys() & y.keys())]

bag=Bag(Path(sys.argv[1]))
idx={int(row):k for k,row in enumerate(bag.ids)}
pairs=json.loads(Path(__file__).with_name('fixed-regions.json').read_text())['fixed_scan_pairs']['upper_curve']
dest=Path(sys.argv[2])
cache={}
with (dest/'radius.csv').open('w',newline='') as f, (dest/'radius-summary.csv').open('w',newline='') as g:
    out,summary=csv.writer(f),csv.writer(g)
    out.writerow('run radius_s a b common eligible p90_m'.split())
    summary.writerow('run radius_s planned eligible above_10cm cells pooled_p90_m worst_pair_p90_m'.split())
    for folder in map(Path,sys.argv[3:]):
        name=folder.name
        t=Trajectory(folder)
        fingerprint=hashlib.sha256((folder/'map/places.bin').read_bytes()+t.time.tobytes()).hexdigest()
        match=dest/f'{name}-coverage.csv'
        ref={}
        if match.exists():
            with match.open() as h:
                ref={(int(r['a']),int(r['b'])):r for r in csv.DictReader(h) if r['radius_s']=='6' and r['region']=='upper_curve'}
            assert len(ref)==len(pairs)
        for rad in (3,6,9,12):
            pooled=[]; stats=[]
            for a,b in pairs:
                key=(fingerprint,rad,a,b)
                if key not in cache:
                    cache[key]=measure(t,idx[a],idx[b],rad)
                dz=cache[key]
                enough=len(dz)>=20
                p90=np.quantile(dz,.9) if enough else ''
                if ref and rad==6:
                    r=ref[a,b]
                    assert int(r['flat_common'])==len(dz)
                    assert not enough or abs(float(r['p90_m'])-p90)<1e-10
                if enough:
                    pooled.extend(dz);stats.append(p90)
                out.writerow([name,rad,a,b,len(dz),int(enough),p90])
            row=[name,rad,len(pairs),len(stats),sum(p>.10 for p in stats),len(pooled),np.quantile(pooled,.9) if pooled else '',max(stats,default='')]
            summary.writerow(row);print(*row,flush=True)
