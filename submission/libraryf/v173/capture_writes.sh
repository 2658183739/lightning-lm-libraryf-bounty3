#!/bin/bash
# Use a built library pair. Additional logging only. Run once per pair in a fresh directory.
set -eo pipefail
if [[ $# != 9 ]];then
  echo 'bash capture_writes.sh SOURCE172 SOURCE173 LIB172 LIB173 KIT BAG NEW_DIR CPU_LIST DOMAIN' >&2
  exit 2
fi
T=$(cd -- "$(dirname -- "$0")" && pwd -P)
# Resolve all caller paths before entering the two independent source trees.
Y=$(realpath -e -- "$1")
X=$(realpath -e -- "$2")
old=$(realpath -e -- "$3")
new=$(realpath -e -- "$4")
kit=$(realpath -e -- "$5")
bag=$(realpath -e -- "$6")
dest=$7
cpus=$8
[[ -n "$dest" && "$old" != "$new" && -f "$bag" && -f "$kit/configs/v155.yaml" ]]
unset PYTHONOPTIMIZE OMP_THREAD_LIMIT LF_PANEL_SCHEDULING LF_PANEL_RUSAGE LF_SUBSET
unset LF_PANEL_SECONDS LF_PANEL_GAP LF_PANEL_JOINT LF_TEST_OFFSET LF_TO_END LF_AUDIT_SINCE
unset LF_PAST LF_COLD LF_DEEP LF_FAIL_TIME LF_FAIL_SIGN LF_MINI_PCD
if compgen -e | grep '^LF_EXPERIMENT_'; then echo 'Use a clean shell' >&2; exit 2; fi
export LF_PANEL_DOMAIN=$9 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_WAIT_POLICY=PASSIVE LF_MEASURE_POSE=1
test ! -e "$dest"
mkdir -- "$dest"
dest=$(realpath -e -- "$dest")
python3 -B - "$T" "$dest" <<'PY'
import sys
from pathlib import Path
t,d=map(Path,sys.argv[1:])
s=(t/'panel.py').read_text()
before="env.pop('LF_AUDIT_SINCE',None)"
assert s.count(before)==1
# Activate the existing GapWrite hook and identify this acquisition in each sidecar.
meta="info.update(storage_retry=storage_retry,"
assert s.count(meta)==1
s=s.replace(before,"env['LF_AUDIT_SINCE']='0'")
(d/'watch.py').write_text(s.replace(meta,"info.update(continuous_writes=True,storage_retry=storage_retry,"))
(d/'masks.json.gz').symlink_to(t/'masks.json.gz')
PY
capture() (
  cd "$1"
  source /opt/ros/humble/setup.bash
  source scripts/setup.bash
  PYTHONPATH="$T${PYTHONPATH:+:$PYTHONPATH}" python3 -B "$dest/watch.py" "$2" "$kit" "$bag" "$dest/$3" "$cpus" "${@:4}"
)
cases=(n3 n5 fresh_z2 post_z8 jitter_y6)
capture "$Y" "$old" v172 clean "${cases[@]}"
capture "$X" "$new" v173 clean "${cases[@]}"
python3 -B "$T/events173.py" "$dest/v172" "$dest/v173" --continuous > "$dest/events.csv"
