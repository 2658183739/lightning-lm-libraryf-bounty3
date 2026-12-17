"""Bound to one logical CPU, run a full traversal without pausing or changing the sensor data."""
import os,sys,subprocess,time,json,resource,datetime
from pathlib import Path
cpu,dest,*cmd=sys.argv[1:]
dest=Path(dest)
def stamp(): return datetime.datetime.now(datetime.timezone.utc).isoformat()
def burn():
    return subprocess.Popen(['taskset','-c',cpu,sys.executable,'-c','while True: pass'])
start=stamp()
clock=time.monotonic
peer=burn()
node=None
seconds=3602
released=None
try:
 with open('console.log','xb') as log, (dest/'process.jsonl').open('x') as out:
    # Single-threaded driver. Apply affinity before exec so even the first sample is pinned.
    def bind():
        os.sched_setaffinity(0, {int(cpu)})
        os.nice(15)
    node=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,preexec_fn=bind)
    t0=clock()
    p=Path('/proc')/str(node.pid)
    track=Path('tum.txt')
    while node.poll() is None:
        t=clock()-t0
        if released is None:
            if peer.poll() is not None: raise RuntimeError("busy peer exited")
            if t>=seconds:
                released=t
                peer.terminate()
                peer.wait(timeout=10)
        try:
            stat=(p/'stat').read_text().split()
            if stat[2] in ('Z','X'): break
            v=dict(x.split(':',1) for x in (p/'status').read_text().splitlines() if ':' in x)
            if 'VmRSS' not in v:break
            def kb(k):return int(v[k].split()[0])
            row=dict(t=round(t,3),rss=kb('VmRSS'),peak=kb('VmHWM'),anon=kb('RssAnon'),threads=int(v['Threads']),
                     fd=len(list((p/'fd').iterdir())),cpu_s=(int(stat[13])+int(stat[14]))/os.sysconf('SC_CLK_TCK'),
                     mask=v['Cpus_allowed_list'].strip(),nice=int(stat[18]),peer=released is None,
                     bytes=track.stat().st_size if track.exists() else 0,log=log.tell())
            print(json.dumps(row),file=out,flush=True)
        except (ProcessLookupError,FileNotFoundError):
            break
        time.sleep(1)
    code=node.wait()
    data=dict(code=code,start=start,end=stamp(),duration=clock()-t0,contended=released,cpu=cpu,
              peak_kib=resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss,cmd=cmd)
    (dest/'result.json').write_text(json.dumps(data,indent=2))
    if code or released is None: raise RuntimeError(data)
finally:
 for child in (peer,node):
    if child and child.poll() is None:
        child.terminate()
        child.wait(timeout=10)
