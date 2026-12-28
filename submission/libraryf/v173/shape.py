"""Read saved keyframe poses from the native place index. No point clouds retained."""
import csv, struct, gzip, re
from pathlib import Path

def extract(folder, dest, log):
    data=(folder/'places.bin').read_bytes()
    magic,ver,endian,n,fingerprint=struct.unpack_from('<8sIIIQ',data)
    assert magic==b'LLMPLACE' and n>0 and (len(data)-28)%n==0
    stride=(len(data)-28)//n
    rows = [(int(i),t) for i,t in re.findall(r'create kf (\d+), export time: ([\d.]+)',log.read_text(errors='replace'))]
    assert n==len(rows) and stride>=56,(n,len(rows),stride)
    with gzip.open(dest,'wt',newline='') as f:
        out=csv.writer(f)
        out.writerow(['stamp','x','y','z'])
        for i,(j,stamp) in enumerate(rows):
            assert i==j
            p=struct.unpack_from('<3d',data,28+i*stride)
            out.writerow([stamp,*p])

def load(path):
    import math
    with gzip.open(path,'rt',newline='') as f:
        rows=[tuple(map(float,row)) for row in list(csv.reader(f))[1:]]
    if not rows or not all(math.isfinite(x) for row in rows for x in row) or any(
            a[0]>=b[0] for a,b in zip(rows,rows[1:])):
        raise ValueError('Invalid poses '+str(path))
    return rows


def interp(rows,t):
    import bisect
    j=bisect.bisect_left(rows,(t,))
    if j<len(rows) and rows[j][0]==t:
        return rows[j][1:]
    if j==0 or j==len(rows):
        return None
    a,b=rows[j-1:j+1]
    if b[0]-a[0]>1.:
        return None
    weight=(t-a[0])/(b[0]-a[0])
    return tuple(x+weight*(y-x) for x,y in zip(a[1:],b[1:]))


def compare(before,after):
    """Shared pairs on a one-second clock. Chord errors are invariant to rigid map transforms."""
    import math,statistics
    ref=load(before/'clean.xyz.csv.gz')
    other=load(after/'clean.xyz.csv.gz')
    for case in ('drop2','drop6'):
        raw=[ref,load(before/(case+'.xyz.csv.gz')),other,load(after/(case+'.xyz.csv.gz'))]
        times=range(math.ceil(ref[0][0]),math.floor(ref[-1][0])+1)
        poses={t:[interp(row,t) for row in raw] for t in times}
        valid={t for t in times if None not in poses[t]}
        for seconds in (10,30,60,120):
            matched=[t for t in times if t in valid and t+seconds in valid]
            if not matched:
                raise ValueError('No shared pairs')
            for label,k in [('baseline',0),('current',2)]:
                def distance(i,t):
                    return math.dist(poses[t][i],poses[t+seconds][i])
                errors=sorted(abs(distance(k,t)-distance(k+1,t)) for t in matched)
                n=len(errors)
                yield (case,seconds,label,n,len(times)-seconds,
                       *(round(x,6) for x in (statistics.mean(errors),statistics.median(errors),
                                               errors[math.ceil(.95*n)-1],max(errors))))


if __name__=='__main__':
    import sys
    if len(sys.argv)!=3:
        raise SystemExit('shape.py BASELINE_DIR CURRENT_DIR')
    output=csv.writer(sys.stdout,lineterminator='\n')
    output.writerow(['case','lag_s','version','pairs','possible','mean_m','median_m','p95_m','max_m'])
    output.writerows(compare(*(Path(d) for d in sys.argv[1:])))
