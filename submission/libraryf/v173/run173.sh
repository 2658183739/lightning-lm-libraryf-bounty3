#!/usr/bin/env bash
# Invoke once per stage, from the clean candidate source root, in a fresh shell.
set -eo pipefail
[[ $# == 1 ]] || { echo 'Run one stage at a time. See REPRODUCE.md.' >&2; exit 2; }
stage=$1
X=$(pwd -P)
T=$(cd -- "$(dirname -- "$0")" && pwd -P)
: "${OUT:?Set OUT}" "${M20_KIT:?Set M20_KIT}" "${BAG:?Set BAG}" "${LIB:?Set LIB}"
[[ -f "$X/package.xml" && -f "$BAG" && -f "$LIB" && -d "$M20_KIT" ]]
[[ "$OUT" == /* && "$BAG" == /* && "$LIB" == /* && "$M20_KIT" == /* ]]
[[ "$OUT" == "$(realpath -m "$OUT")" && "$OUT/" != "$X/"* && "$X/" != "$OUT/"* ]]
[[ "$T/" != "$OUT/"* && "$X$T$OUT$BAG$LIB$M20_KIT" != *[[:space:]]* ]]
Q="$OUT/official"
A="$OUT/formal"
OLD="$OUT/src172"
P="$A/v172"
R="$A/v173"
PANEL="$R/panel"
KIT="$Q/check/kit"
M="$T"
CPUS=6,7,8,9,10,11,12,13
export LF173_SOURCE="$X" ROS_LOCALHOST_ONLY=1 LF_MEASURE_POSE=1
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 M20_DOMAIN=83
export REV173=v1.73.0-rc1
unset M20_TMP_ROOT M20_MASK_DIR OMP_THREAD_LIMIT OMP_NUM_THREADS OMP_WAIT_POLICY PYTHONOPTIMIZE
if compgen -e | grep '^LF_EXPERIMENT_'; then echo 'Use a clean shell' >&2; exit 2; fi
source /opt/ros/humble/setup.bash
verify173() {
  (cd "$T" && sha256sum --check --quiet tools.sha256)
  (cd "$X" && sha256sum --check --quiet "$T/runtime.sha256")
}
verify172() {
  (cd "$OLD" && sha256sum --check --quiet "$T/previous/runtime.sha256")
}
verify173
if [[ "$stage" == build ]]; then mkdir "$OUT"; fi
exec 9<"$OUT"
flock -n 9 || { echo 'Another stage is active in OUT' >&2; exit 2; }
test ! -e "$OUT/$stage.done"
if [[ "$stage" != build ]]; then test -s "$OUT/build.done"; fi
if [[ "$stage" != build && "$stage" != check ]]; then test -s "$OUT/check.done"; fi
echo "== $stage ==" >&2

case "$stage" in
build)

verify173
for dir in build build-pangolin install .deps thirdparty/Pangolin-0.9.3; do
  if [[ -e "$dir" ]]; then echo "Fresh source needed for build: $dir exists" >&2; exit 2; fi
done
export CMAKE_GENERATOR='Unix Makefiles' CMAKE_BUILD_TYPE=Release LF_NO_OPENCV=ON
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-3}
bash scripts/build.sh
verify173


python3 -B "$T/previous.py" "$OLD"
verify172
(cd "$OLD" && bash scripts/build.sh)
verify172
mkdir "$Q"
printf '%s\n' "$REV173" >"$Q/revision"

;;
gate|returns|base|all|validation)
case "$stage" in
  base) CPUS=7,8,9,10,11,12,13 ;;
  all|validation) CPUS=0,1,2,3,4,5,6,7,12,13 ;;
esac
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_WAIT_POLICY=PASSIVE LF_PANEL_DOMAIN=151
unset LF_PANEL_SECONDS LF_SUBSET LF_PANEL_GAP LF_PANEL_JOINT LF_TEST_OFFSET LF_TO_END
unset LF_PANEL_SCHEDULING LF_PANEL_RUSAGE OMP_THREAD_LIMIT
unset LF_AUDIT_SINCE LF_PAST LF_COLD LF_DEEP LF_FAIL_TIME LF_FAIL_SIGN
export PYTHONPATH="$M${PYTHONPATH:+:$PYTHONPATH}"
set -C
python3 -B - "$CPUS" <<'PY'
import os, sys
if any(k.startswith('LF_EXPERIMENT_') for k in os.environ):
    raise SystemExit('Unset LF_EXPERIMENT_* and use a clean shell')
if not set(map(int, sys.argv[1].split(','))) <= os.sched_getaffinity(0):
    raise SystemExit('Required CPU list: '+sys.argv[1])
PY
panel() {
  python3 -B "$M/panel.py" "$BIN" "$KIT" "$BAG" "$R/$1" "$CPUS" "${@:2}"
}
challenge() {
  python3 -B "$M/challenges.py" "$BIN" "$KIT" "$BAG" "$1" "$CPUS" "${@:2}"
}
audit() {
  local name=$1 ref=$2
  shift 2
  python3 -B "$T/audit_writes.py" "$A" "$ref" "$@" >"$A/$name.csv"
  python3 -B "$M/summarize_writes.py" "$A/$name.csv" >"$A/$name-summary.csv"
}

paired() {
  python3 -B - "$P" "$R" "$1" "$2" "$A/$3.csv" <<'PY'
from pathlib import Path
import csv, json, sys
from score import trace, save
p, r, subset, table, dest = map(Path, sys.argv[1:])
def load(path):
    with path.open(newline='') as f:
        rows = list(csv.DictReader(f))
    assert len({row['case'] for row in rows}) == len(rows)
    return {row['case']:row for row in rows}
old = load(p/table)
new = load(r/table)
assert len(old) == len(new) and len(new) == (14 if str(subset)=='gate' else 74)
fields = 'group mask sequence config lidar_inputs imu_inputs'.split()
values = 'raw_abs_dz self_last self_peak self_mean fixed_last fixed_peak fixed_mean fixed_z_last'.split()
rows = []
for name, b in new.items():
    a = old[name]
    assert all(a[k] == b[k] for k in fields), name
    out = dict(case=name, group=b['group'])
    for k in values:
        out[k+'_172'], out[k+'_173'] = a[k], b[k]
        out[k+'_delta'] = round(float(b[k])-float(a[k]),6) if a[k] and b[k] else ''
    for k in ('frames','coverage_short','blocked','export','confirmed','within1','within3'):
        out[k+'_172'], out[k+'_173'] = a[k], b[k]
    rows.append(out)
    if name in ('clean','drop2','drop6'):
        print(name, 'raw_abs_dz', a['raw_abs_dz'], b['raw_abs_dz'],
              'self_last', a['self_last'], b['self_last'],
              'fixed_last', a['fixed_last'], b['fixed_last'],
              'same trajectory', trace(p/subset/(name+'-0.gz'))[0] ==
              trace(r/subset/(name+'-0.gz'))[0], flush=True)
save(dest, rows)
PY
}
count_pairs() {
  python3 -B - "$A/$1.csv" "$2" <<'PY'
import csv, sys
from collections import Counter
with open(sys.argv[1], newline='') as f:
    rows = list(csv.DictReader(f))
n = int(sys.argv[2])
assert Counter(row['version'] for row in rows) == {'v172':n,'v173':n}
print(sys.argv[1], n, 'paired cases', flush=True)
PY
}

verify172

case "$stage" in
  gate) mkdir "$A"; mkdir "$P" "$R" "$A/returns" "$A/returns/v172" "$A/returns/v173" ;;
  returns) test -s "$OUT/gate.done" ;;
  base) test -s "$OUT/returns.done" ;;
  all) test -s "$OUT/base.done" ;;
  validation) test -s "$OUT/all.done" ;;
esac
if [[ "$stage" != gate ]]; then sha256sum -c --quiet "$A/freeze.sha256"; fi
for v in v172 v173; do
  (
    R="$A/$v"
    BIN="$A/$v-lib"
    if [[ "$v" == v172 ]]; then cd "$OLD"; fi
    source scripts/setup.bash
    case "$stage" in
gate)
python3 -B "$M/panel_build.py" "$BIN"
panel gate clean drop2 drop6 blind_z2 blind_z5 past327 deep72 deep153 deep179 deep349 deep350 deep351 deep352 deep353
python3 -B "$T/score_pair.py" "$R/gate" "$R/gate.csv" --partial
panel fixed5 --outage
panel grid5 --grid-outage
challenge "$R" shadow block

;;
returns)
challenge "$A/returns/$v" returns

;;
base)
rest=$(python3 -B - "$R/gate" <<'PY'
from pathlib import Path
import sys
from score import cases, logpath
gate = Path(sys.argv[1])
todo = [n for n in cases if not logpath(gate,n).is_file()]
assert len(cases)==74 and len(todo)==60
print(','.join(todo))
PY
)
LF_SUBSET="$rest" panel panel
for file in "$R/gate"/*.gz "$R/gate"/*.json; do ln "$file" "$R/panel/"; done
python3 -B "$T/score_pair.py" "$R/panel" "$R/results.csv"
panel grid --grid
panel split imu2 imu6 lidar2 lidar6

;;
all)
groups=$(python3 -B -c "from challenges import primary; print(' '.join(g for g in primary if g not in ('shadow','block')))")
read -ra primary <<<"$groups"
[[ ${#primary[@]} == 16 ]]
challenge "$R" "${primary[@]}"

;;
validation)
challenge "$R" validation

;;
esac
)
done
case "$stage" in
gate)

sha256sum "$KIT/configs/v155.yaml" "$KIT/loopback.xml" \
  "$X"/install/lightning/lib/{lightning/run_slam_offline,liblightning.libs.so} \
  "$OLD"/install/lightning/lib/{lightning/run_slam_offline,liblightning.libs.so} \
  "$A"/{v172,v173}-lib/relock.cc \
  "$A"/{v172,v173}-lib/{fault,natural}/{laser_mapping.cc,liblightning.libs.so} \
  >"$A/freeze.sha256"
paired gate gate.csv gate-pairs
python3 -B "$M/shape.py" "$P/gate" "$R/gate" >"$A/shape-gate.csv"
audit gate "$R/gate" fixed5 grid5 shadow block
count_pairs gate 40
cat "$A/gate-summary.csv"

;;
returns)
python3 -B "$T/returns.py" "$A/returns" "$R/gate" >"$A/returns-gate.csv"
count_pairs returns-gate 16
ln "$A/returns-gate.csv" "$A/returns.csv"
echo 'Review gate-pairs, shape-gate, gate-summary and returns-gate before proceeding.'

;;
base)
paired panel results.csv panel-pairs
python3 -B "$T/outage.py" "$R/panel" "$P/fixed5" "$R/fixed5" >"$A/outage.csv"
python3 -B "$T/outage.py" "$R/panel" "$P/grid5" "$R/grid5" --grid-outage >"$A/grid-outage.csv"
python3 -B "$T/outage.py" "$R/panel" "$P/grid" "$R/grid" --grid >"$A/grid.csv"
count_pairs outage 8
count_pairs grid-outage 16
count_pairs grid 8
ln "$A/shape-gate.csv" "$A/shape.csv"
python3 -B - "$P" "$R" "$A/split.csv" <<'PY'
import json, sys
from pathlib import Path
from score import trace, metrics, save, reference
p,r,out = map(Path,sys.argv[1:])
rows = []
ref = reference()
for case in ('imu2','imu6','lidar2','lidar6'):
    first = None
    for version,path in (('v172',p),('v173',r)):
        file = path/'split'/(case+'-0.gz')
        meta = json.loads(file.with_suffix('.json').read_text())
        key = tuple(meta[k] for k in ('mask','sequence','config','lidar_inputs','imu_inputs','omitted'))
        assert first is None or first==key, case
        first = key
        tr = trace(file)[0]
        clean = trace(path/'panel/clean-0.gz')[0]
        assert meta['test']==case and len(tr)==meta['frames'] and not meta['exitcode'] and meta['exported']
        assert abs(tr[-1][0]-clean[-1][0])<1.5
        rows.append(dict(case=case,version=version,frames=len(tr),
                         raw_abs_dz=abs(tr[-1][3]-tr[0][3]), **metrics(tr,clean,'self'), **metrics(tr,ref,'fixed')))
save(out,rows)
PY

;;
all)
audit writes "$R/panel"
count_pairs writes 250
ln "$A/writes-summary.csv" "$A/write-summary.csv"

;;
validation)
audit validation "$R/panel" validation
count_pairs validation 80

;;
esac
sha256sum -c --quiet "$A/freeze.sha256"
verify172
;;
check)
source scripts/setup.bash


test ! -e "$Q/deploy.json"
bash "$T/bench.sh" check "$X" "$BAG" "$Q/check"
python3 -B "$T/check_qualification.py"
python3 -B "$T/deploy.py" check "$Q/check" > "$Q/deploy.json"

;;
workstation)
source scripts/setup.bash


test -s "$Q/deploy.json"
dest="$Q/workstation"
test ! -e "$dest"
rc=0
if [[ workstation == repeat4 ]]; then
  M20_DOMAIN=88 taskset -c 0-5 bash "$T/replay.sh" repeat4 "$X" "$BAG" "$dest"
  python3 -B "$T/inspect_replay.py" "$dest" --suite any > "$dest/review.csv" || test "$?" -eq 1
  python3 -B "$T/qualification.py" audit "$dest" any > "$dest/qualification.json" || rc=$?
else
  M20_DOMAIN=83 taskset -c 0-5 bash "$T/bench.sh" workstation "$X" "$BAG" "$dest" || rc=$?
fi
python3 -B - "$dest" "$rc" 5 <<'PY'
import json, sys
from pathlib import Path
dest = Path(sys.argv[1])
rc, count = map(int,sys.argv[2:])
report = json.loads((dest/'qualification.json').read_bytes())
if (rc,report['status']) not in ((0,'screen_only'),(1,'review')) or len(report['rows'])!=count:
    raise SystemExit('Incomplete run or invalid status: '+str(dest))
print(dest,report['status'], 'matching outputs:', report['matched_full_outputs'])
for row in report['rows']:
    print(row['run'],row['flags'])
PY
if [[ workstation == repeat4 ]]; then
  python3 -B "$T/timing.py" "$Q" > "$Q/timing-repeat.csv"
  python3 -B "$T/timebase.py" "$Q" > "$Q/timebase-repeat.csv"
fi

;;
single)
source scripts/setup.bash


test -s "$Q/deploy.json"
dest="$Q/single"
test ! -e "$dest"
rc=0
if [[ single == repeat4 ]]; then
  M20_DOMAIN=88 taskset -c 0-5 bash "$T/replay.sh" repeat4 "$X" "$BAG" "$dest"
  python3 -B "$T/inspect_replay.py" "$dest" --suite any > "$dest/review.csv" || test "$?" -eq 1
  python3 -B "$T/qualification.py" audit "$dest" any > "$dest/qualification.json" || rc=$?
else
  M20_DOMAIN=84 taskset -c 6 bash "$T/bench.sh" single "$X" "$BAG" "$dest" || rc=$?
fi
python3 -B - "$dest" "$rc" 7 <<'PY'
import json, sys
from pathlib import Path
dest = Path(sys.argv[1])
rc, count = map(int,sys.argv[2:])
report = json.loads((dest/'qualification.json').read_bytes())
if (rc,report['status']) not in ((0,'screen_only'),(1,'review')) or len(report['rows'])!=count:
    raise SystemExit('Incomplete run or invalid status: '+str(dest))
print(dest,report['status'], 'matching outputs:', report['matched_full_outputs'])
for row in report['rows']:
    print(row['run'],row['flags'])
PY
if [[ single == repeat4 ]]; then
  python3 -B "$T/timing.py" "$Q" > "$Q/timing-repeat.csv"
  python3 -B "$T/timebase.py" "$Q" > "$Q/timebase-repeat.csv"
fi

;;
library)
source scripts/setup.bash


test -s "$Q/deploy.json"
dest="$Q/library"
test ! -e "$dest"
rc=0
if [[ library == repeat4 ]]; then
  M20_DOMAIN=88 taskset -c 0-5 bash "$T/replay.sh" repeat4 "$X" "$BAG" "$dest"
  python3 -B "$T/inspect_replay.py" "$dest" --suite any > "$dest/review.csv" || test "$?" -eq 1
  python3 -B "$T/qualification.py" audit "$dest" any > "$dest/qualification.json" || rc=$?
else
  M20_DOMAIN=85 taskset -c 8-11 bash "$T/bench.sh" library "$X" "$LIB" "$dest" || rc=$?
fi
python3 -B - "$dest" "$rc" 1 <<'PY'
import json, sys
from pathlib import Path
dest = Path(sys.argv[1])
rc, count = map(int,sys.argv[2:])
report = json.loads((dest/'qualification.json').read_bytes())
if (rc,report['status']) not in ((0,'screen_only'),(1,'review')) or len(report['rows'])!=count:
    raise SystemExit('Incomplete run or invalid status: '+str(dest))
print(dest,report['status'], 'matching outputs:', report['matched_full_outputs'])
for row in report['rows']:
    print(row['run'],row['flags'])
PY
if [[ library == repeat4 ]]; then
  python3 -B "$T/timing.py" "$Q" > "$Q/timing-repeat.csv"
  python3 -B "$T/timebase.py" "$Q" > "$Q/timebase-repeat.csv"
fi

;;
library-live)
source scripts/setup.bash


test -s "$Q/deploy.json"
dest="$Q/library-live"
test ! -e "$dest"
rc=0
if [[ library-live == repeat4 ]]; then
  M20_DOMAIN=88 taskset -c 0-5 bash "$T/replay.sh" repeat4 "$X" "$BAG" "$dest"
  python3 -B "$T/inspect_replay.py" "$dest" --suite any > "$dest/review.csv" || test "$?" -eq 1
  python3 -B "$T/qualification.py" audit "$dest" any > "$dest/qualification.json" || rc=$?
else
  M20_DOMAIN=86 taskset -c 0-5 bash "$T/bench.sh" library-live "$X" "$LIB" "$dest" || rc=$?
fi
python3 -B - "$dest" "$rc" 1 <<'PY'
import json, sys
from pathlib import Path
dest = Path(sys.argv[1])
rc, count = map(int,sys.argv[2:])
report = json.loads((dest/'qualification.json').read_bytes())
if (rc,report['status']) not in ((0,'screen_only'),(1,'review')) or len(report['rows'])!=count:
    raise SystemExit('Incomplete run or invalid status: '+str(dest))
print(dest,report['status'], 'matching outputs:', report['matched_full_outputs'])
for row in report['rows']:
    print(row['run'],row['flags'])
PY
if [[ library-live == repeat4 ]]; then
  python3 -B "$T/timing.py" "$Q" > "$Q/timing-repeat.csv"
  python3 -B "$T/timebase.py" "$Q" > "$Q/timebase-repeat.csv"
fi

;;
maps)
source scripts/setup.bash


for suite in workstation single library library-live; do test -s "$Q/$suite/qualification.json"; done
test ! -e "$Q/cloud"
g++ -std=c++17 -O2 "$T/cloud.cc" -o "$Q/cloud" \
  -I"$(find /usr/include -maxdepth 1 -name 'pcl-*' -print -quit)" -I/usr/include/eigen3 -lpcl_io -lpcl_common
python3 -B "$T/maps.py" "$Q/cloud" "$Q/workstation" "$Q/single" > "$Q/maps.csv"
python3 -B "$T/maps.py" "$Q/cloud" "$Q/library" "$Q/library-live" > "$Q/library-map.csv"
python3 -B "$T/timing.py" "$Q" > "$Q/timing.csv"
python3 -B "$T/timebase.py" "$Q" > "$Q/timebase.csv"
python3 -B "$T/cpu_sample.py" "$Q" > "$Q/cpu173.csv"

;;
post)
source scripts/setup.bash
test -s "$OUT/maps.done"

for case173 in clean drop2 drop6; do
  test -s "$PANEL/$case173-0.gz" && test -s "$PANEL/$case173.xyz.csv.gz" || { echo "Missing panel data: $PANEL/$case173" >&2; exit 2; }
done
test ! -e "$Q/tables"
python3 -B "$T/tables.py" "$Q" "$PANEL" "$Q/tables"
python3 -B "$T/rigid.py" "$Q/cloud" "$PANEL" "$Q/workstation" "$Q/tables/replays.csv" > "$Q/rigid173.csv"

;;
loc)
source scripts/setup.bash


test -s "$Q/workstation/qualification.json"
test ! -e "$Q/loc"
M20_DOMAIN=91 taskset -c 8-11 python3 -B "$T/global_init.py" "$BAG" "$Q/workstation" "$Q/loc"

;;
repeat4)
source scripts/setup.bash
test -s "$Q/timing.csv"

test -s "$Q/deploy.json"
dest="$Q/repeat4"
test ! -e "$dest"
rc=0
if [[ repeat4 == repeat4 ]]; then
  M20_DOMAIN=88 taskset -c 0-5 bash "$T/replay.sh" repeat4 "$X" "$BAG" "$dest"
  python3 -B "$T/inspect_replay.py" "$dest" --suite any > "$dest/review.csv" || test "$?" -eq 1
  python3 -B "$T/qualification.py" audit "$dest" any > "$dest/qualification.json" || rc=$?
else
  M20_DOMAIN=88 taskset -c 0-5 bash "$T/bench.sh" repeat4 "$X" "$BAG" "$dest" || rc=$?
fi
python3 -B - "$dest" "$rc" 1 <<'PY'
import json, sys
from pathlib import Path
dest = Path(sys.argv[1])
rc, count = map(int,sys.argv[2:])
report = json.loads((dest/'qualification.json').read_bytes())
if (rc,report['status']) not in ((0,'screen_only'),(1,'review')) or len(report['rows'])!=count:
    raise SystemExit('Incomplete run or invalid status: '+str(dest))
print(dest,report['status'], 'matching outputs:', report['matched_full_outputs'])
for row in report['rows']:
    print(row['run'],row['flags'])
PY
if [[ repeat4 == repeat4 ]]; then
  python3 -B "$T/timing.py" "$Q" > "$Q/timing-repeat.csv"
  python3 -B "$T/timebase.py" "$Q" > "$Q/timebase-repeat.csv"
fi

;;
repeat1)
source scripts/setup.bash
test -s "$Q/timing.csv"

test -s "$Q/deploy.json"
dest="$Q/repeat1"
test ! -e "$dest"
rc=0
if [[ repeat1 == repeat1 ]]; then
  M20_DOMAIN=89 taskset -c 0-5 bash "$T/replay.sh" repeat1 "$X" "$BAG" "$dest"
  python3 -B "$T/inspect_replay.py" "$dest" --suite any > "$dest/review.csv" || test "$?" -eq 1
  python3 -B "$T/qualification.py" audit "$dest" any > "$dest/qualification.json" || rc=$?
else
  M20_DOMAIN=89 taskset -c 0-5 bash "$T/bench.sh" repeat1 "$X" "$BAG" "$dest" || rc=$?
fi
python3 -B - "$dest" "$rc" 1 <<'PY'
import json, sys
from pathlib import Path
dest = Path(sys.argv[1])
rc, count = map(int,sys.argv[2:])
report = json.loads((dest/'qualification.json').read_bytes())
if (rc,report['status']) not in ((0,'screen_only'),(1,'review')) or len(report['rows'])!=count:
    raise SystemExit('Incomplete run or invalid status: '+str(dest))
print(dest,report['status'], 'matching outputs:', report['matched_full_outputs'])
for row in report['rows']:
    print(row['run'],row['flags'])
PY
if [[ repeat1 == repeat1 ]]; then
  python3 -B "$T/timing.py" "$Q" > "$Q/timing-repeat1.csv"
  python3 -B "$T/timebase.py" "$Q" > "$Q/timebase-repeat1.csv"
fi

;;
micro)
source scripts/setup.bash

bash "$T/test_overlay.sh" "$OUT/test_overlay"
TMPDIR="$OUT" python3 -B "$T/check_kernels.py" "$X/src/core/lio/relock.cc"

;;
capture)
test -s "$OUT/base.done"
verify172
sha256sum -c --quiet "$A/freeze.sha256"
set -C
python3 -B "$T/events173.py" "$P/panel" "$R/panel" >"$A/events.csv"
bash "$T/capture_writes.sh" "$OLD" "$X" "$A/v172-lib" "$A/v173-lib" \
  "$KIT" "$BAG" "$OUT/capture" 7,8,9,10,11,12 144
python3 -B "$T/verify_capture.py" "$A" "$OUT/capture" >"$OUT/capture/check.csv"
python3 -B "$T/height173.py" "$P/panel" "$R/panel" "$OUT/capture/events.csv" >"$OUT/capture/height.csv"
python3 -B "$T/drift173.py" "$R/panel" "$OUT/capture/events.csv" >"$OUT/capture/drift.csv"
sha256sum -c --quiet "$A/freeze.sha256"
verify172

;;
abba|baab|serial)
source scripts/setup.bash

test -s "$OUT/returns.done"
verify172
sha256sum -c --quiet "$A/freeze.sha256"
cpus=7,9,11
libs=("$A/v172-lib" "$A/v173-lib")
if [[ "$stage" == baab ]]; then
  test -s "$OUT/abba.done"
  libs=("$A/v173-lib" "$A/v172-lib")
fi
if [[ "$stage" == serial ]]; then cpus=7; fi
python3 -B "$T/bench173.py" "${libs[@]}" "$KIT" "$BAG" "$OUT/$stage" \
  "$cpus" 196 --test "$T/test.py" --assets "$T"
sha256sum -c --quiet "$A/freeze.sha256"
verify172

;;
stair)
source scripts/setup.bash

: "${STAIR:?Set STAIR}"
echo "5813fba9d350becf6a6bce33c2b1b4f01f2f6cbaf0dcea705af773c52f0fa0ad  $STAIR" | sha256sum -c -
test ! -e "$OUT/stair.csv"
python3 -B "$T/stair.py" "$STAIR" "$KIT" "$OUT/stair" 8-11 92 >"$OUT/stair.csv"

;;
*) echo "Unknown stage $stage" >&2; exit 2 ;;
esac
verify173
date -Is >"$OUT/$stage.done"
echo "Completed $stage" >&2
