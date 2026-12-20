import subprocess,time,sys,os,json,csv
from pathlib import Path
p=subprocess.Popen(sys.argv[1:])
out=Path(sys.argv[-1])
ticks=os.sysconf('SC_CLK_TCK')
rows=[]
start=time.monotonic()
pid=None
while p.poll() is None:
 try:
  if not pid:
   children=Path(f'/proc/{p.pid}/task/{p.pid}/children').read_text().split()
   if children and (out/'run.json').exists():
    for c in children:
     if Path(f'/proc/{c}/exe').resolve()==Path(json.loads((out/'run.json').read_text())['command'][0]).resolve():pid=c;break
  if pid:
   if not rows:
    import hashlib
    libs={Path(l.split()[-1]).resolve() for l in Path(f'/proc/{pid}/maps').read_text().splitlines() if l.endswith('/liblightning.libs.so')}
    if not libs:
     time.sleep(.05)
     continue
    assert len(libs)==1
    lib=libs.pop()
    (out/'mapped.sha').write_text(hashlib.sha256(lib.read_bytes()).hexdigest()+'  '+str(lib)+'\n')
   st=Path(f'/proc/{pid}/stat').read_text().split(') ')[1].split()
   rss=next(int(line.split()[1]) for line in Path(f'/proc/{pid}/status').read_text().splitlines() if line.startswith('VmHWM:'))
   rows.append((round(time.monotonic()-start,3),(int(st[11])+int(st[12]))/ticks,rss,time.monotonic_ns()))
 except (OSError,StopIteration,IndexError):pass
 time.sleep(.2)
if out.exists():
 with (out/'cpu.csv').open('w') as f:
  w=csv.writer(f);w.writerow(['wall_s','cpu_s','peak_kib','monotonic_ns']);w.writerows(rows)
print('app samples',len(rows),rows[-1:] if rows else 'missing')
sys.exit(p.returncode)
