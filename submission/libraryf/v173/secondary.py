"""No code changes. Remove a second IMU-only interval from the usual loss130 run."""
from pathlib import Path
import concurrent.futures, os, subprocess, sys, tempfile, shutil

here = Path(__file__).resolve().parent
root = Path(os.environ['OUT']).resolve(strict=True)
tools = here
bag = Path(os.environ['BAG']).resolve(strict=True)
lib = root/'formal/v173-lib'
out = root/'secondary'
if not __debug__ or out.exists() or os.sched_getaffinity(0) != {0, 1}:
    raise SystemExit("Need a fresh OUT/secondary and taskset -c 0,1")
tmp = Path('/dev/shm')
cases = [('t085',.85,1.85), ('t050',.5,1.95), ('t140',1.4,1.98), ('control',0.,0.)]
with tempfile.TemporaryDirectory(dir=tmp) as scratch:
    dest = Path(scratch)
    text = (tools/'panel.py').read_text()
    text = text.replace('work=Path(__file__).resolve().parent', f'work=Path({str(tools)!r})')
    text = text.replace('TemporaryDirectory(dir=tmp)', 'TemporaryDirectory(dir=os.environ["TMPDIR"])')
    assert text.count('        mhash=h.hexdigest()')==1
    text = text.replace('        mhash=h.hexdigest()', '''        start, end = map(float,os.environ['LF_SECONDARY_TIMES'].split(','))
        assert len(omit)==1428
        for i,j,t in rows:
            if j==2 and cutoff+start*1e9<=t<cutoff+end*1e9:
                assert i not in omit
                omit.add(i)
                h.update(f'{i} {j}\\n'.encode())
        mhash=h.hexdigest()''')
    text = text.replace('info=dict(tag=tag,','info=dict(t0=cutoff/1e9,secondary=[start_sec,end],tag=tag,')
    text = text.replace('start, end = map(float,os.environ', 'start_sec, end = map(float,os.environ')
    text = text.replace('cutoff+start*1e9','cutoff+start_sec*1e9')
    (dest/'panel.py').write_text(text)
    out.mkdir()
    def run(cpu):
        for label, a, b in cases[cpu::2]:
            env = dict(os.environ, TMPDIR=scratch, PYTHONPATH=str(tools)+':'+os.environ.get('PYTHONPATH',''),
                       LF_PANEL_DOMAIN=str(219+cpu), LF_PANEL_SECONDS='130', LF_SUBSET='loss130',
                       LF_PANEL_GAP='6.8', LF_PANEL_JOINT='1', LF_SECONDARY_TIMES=f'{a},{b}')
            subprocess.run([sys.executable,'-B',dest/'panel.py',lib,root/'official/check/kit',bag,
                            dest/label,str(cpu),'--grid-outage'],env=env,check=True)
            for ext in ('gz','json'):
                shutil.copyfile(dest/label/('loss130-145.'+ext),out/(label+'.'+ext))
            print(label, 'ready',flush=True)
    with concurrent.futures.ThreadPoolExecutor(2) as pool:
        list(pool.map(run,[0,1]))
