#!/usr/bin/env bash
# Run from any directory. Store build files, logs and maps outside the source tree.
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
src=$(realpath "$here/../../..")
r="$src/submission/libraryf/reproduce.sh"
db=$(realpath -e -- "${1:?Pass libraryf_0.db3, a new work directory and optionally a staircase db3}")
work=$(realpath -m -- "${2:?Choose a new work directory}")
if [[ -n ${3:-} ]]; then stair=$(realpath -e -- "$3"); fi
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
export PYTHONPATH="$here/tools:$src/submission/libraryf:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1
export JOBS=${JOBS:-2} LIBRARYF_V14=1
unset LIBRARYF_V13 LIBRARYF_V15 LIBRARYF_HALF_RATE
bash "$r" verify-bag "$db"
mkdir -- "$work"
cd "$work"
bash "$r" build "$src" build
bash "$r" offline "$src" build "$db" baseline baseline
bash "$r" offline "$src" build "$db" ref9 candidate
bash "$r" localize "$src" build "$db" ref9 loc9
LIBRARYF_HALF_RATE=1 bash "$r" offline "$src" build "$db" half14 candidate
for run in ref9 half14; do
    /usr/bin/python3 "$here/tools/compare.py" "$db" baseline "$run.json" "$run"
    /usr/bin/python3 "$here/windows/window_audit.py" "$db" "$run-win.json" "$run"
    /usr/bin/python3 "$here/tools/audit14.py" "$db" "$run" "$run-audit.json"
done
/usr/bin/python3 "$here/tools/assess-stable.py" ref9 loc9 loc9.json
if [[ -n ${stair:-} ]]; then
    bash "$r" offline "$src" build "$stair" stair9 candidate
    /usr/bin/python3 "$here/tools/stair_icp.py" "$stair" icp.json
    /usr/bin/python3 "$here/tools/audit14.py" "$stair" stair9 stair9-audit.json --icp icp.json
fi
