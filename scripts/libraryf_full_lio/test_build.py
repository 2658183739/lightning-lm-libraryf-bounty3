"""Compile a separate regression test using the executable's exact CMake flags."""
from pathlib import Path
import sys,subprocess,shlex
if len(sys.argv) not in (3,4) or (len(sys.argv)==4 and sys.argv[3] not in ('index','epoch')):
    raise SystemExit('usage: test_build.py BUILD_DIR NEW_TEST_DIR [index|epoch]')
target='test_'+(sys.argv[3] if len(sys.argv)==4 else 'index')
bld,dest=[Path(p).resolve() for p in sys.argv[1:3]]
dest.mkdir(exist_ok=False)
app=bld/'src/app'
flags=app/'CMakeFiles/run_loc_offline.dir'
cc=Path(__file__).resolve().parent/(target+'.cc')
opts=[]
for line in (flags/'flags.make').read_text().splitlines():
 if line.startswith(('CXX_DEFINES =','CXX_INCLUDES =','CXX_FLAGS =')): opts+=shlex.split(line.split('=',1)[1])
link=shlex.split((flags/'link.txt').read_text())
link[link.index("-o")+1]=str(dest/target)
obj=dest/(target+'.o')
idx=next(i for i,s in enumerate(link) if s.endswith('run_loc_offline.cc.o'))
link[idx]=str(obj)
subprocess.run([link[0],*opts,'-c',str(cc),'-o',str(obj)],cwd=app,check=True)
subprocess.run(link,cwd=app,check=True)
subprocess.run([str(dest/target)],cwd=dest,check=True)
