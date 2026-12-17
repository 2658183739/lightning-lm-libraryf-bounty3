#!/bin/bash
set -eo pipefail
# Use an empty output directory, a locally unpacked cross toolchain and the
# generated flags in this same source tree. This does not link the ROS nodes.
src=$(cd "$(dirname "$0")/../../.." && pwd)
sys=$(realpath "${1:?path to cross sysroot}")
a=$(realpath -m "${2:?new output directory}")
mkdir "$a"
export PATH=$sys/usr/bin:$PATH
export LD_LIBRARY_PATH=$sys/usr/lib/x86_64-linux-gnu
cd "$a"
sed -n '/^#include "utils\/preview_budget.h"/,/^CPP$/p' "$src/scripts/libraryf_tests.sh" | sed '$d' > budget.cc
aarch64-linux-gnu-g++ --version|head -1
aarch64-linux-gnu-g++ --sysroot="$sys" -std=c++17 -Wall -Wextra -Werror -O2 -static -I"$src/src" budget.cc -o armtest
readelf -h armtest|grep Machine
qemu-aarch64 ./armtest
echo "QEMU preview budget passed"
export src sys
python3 - <<'PY'
from pathlib import Path
import shlex,os,sys,subprocess,time
s=Path(os.environ['src'])
ff={k:v for k,v in [line.split(' = ') for line in (s/'build/lightning/src/CMakeFiles/lightning.libs.dir/flags.make').read_text().splitlines() if line.startswith('CXX_')]}
args=['aarch64-linux-gnu-g++','--sysroot='+os.environ['sys'],'-std=c++17','-fopenmp','-fPIC','-O1','-w','-fmax-errors=2']
for k in ('CXX_DEFINES','CXX_INCLUDES'):args+=shlex.split(ff[k])
args+=['-idirafter','/usr/include']
files=sys.argv[1:] or ['core/lio/laser_mapping.cc','core/loop_closing/loop_closing.cc','core/system/slam.cc','core/localization/lidar_loc/lidar_loc.cc','app/run_slam_online.cc','app/run_loc_online.cc','app/run_slam_offline.cc','core/loop_closing/verified_revisits.cc']
for name in files:
    out=Path(name).stem+'.o'
    print(time.ctime(),name,flush=True)
    cmd=args+['-c',str(s/'src'/name),'-o',out]
    Path(out+'.cmd').write_text(shlex.join(cmd))
    r=subprocess.run(cmd,stderr=subprocess.PIPE,text=True)
    if r.returncode:
        print(r.stderr[-1000:]);sys.exit(1)
    subprocess.run(['file',out])
PY
sha256sum armtest *.o > arm2.sha256
