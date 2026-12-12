#!/usr/bin/env bash
# Run from any directory. Store build files, logs and maps outside the source tree.
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")/../v14" && pwd)
src=$(realpath "$here/../../..")
r="$src/submission/libraryf/reproduce.sh"
db=$(realpath -e -- "${1:?Pass libraryf_0.db3, a new work directory and optionally a staircase db3}")
work=$(realpath -m -- "${2:?Choose a new work directory}")
if [[ -n ${3:-} ]]; then stair=$(realpath -e -- "$3"); fi
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
export PYTHONPATH="$here/tools:$here/windows:$src/submission/libraryf:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1
export JOBS=${JOBS:-2} LIBRARYF_V18=1
unset LIBRARYF_V17 LIBRARYF_V16 LIBRARYF_V15 LIBRARYF_V13 LIBRARYF_V14 LIBRARYF_HALF_RATE LIBRARYF_INPUT_PHASE
export PYTHONDONTWRITEBYTECODE=1 LC_ALL=C.UTF-8
bash "$r" verify-bag "$db"
if [[ -n ${stair:-} ]]; then
    expected=5813fba9d350becf6a6bce33c2b1b4f01f2f6cbaf0dcea705af773c52f0fa0ad
    actual=$(sha256sum < "$stair")
    if [[ ${actual%% *} != "$expected" ]]; then
        echo "Unexpected M20 stair input (SHA-256 ${actual%% *})" >&2
        exit 1
    fi
fi
mkdir -- "$work"
cd "$work"
bash "$r" build "$src" build
bash "$r" offline "$src" build "$db" baseline baseline
bash "$r" offline "$src" build "$db" ref18 candidate
bash "$r" localize "$src" build "$db" ref18 loc18
bash "$r" localize "$src" build "$db" ref18 again
cmp loc18/trajectory.txt again/trajectory.txt
LIBRARYF_HALF_RATE=1 bash "$r" offline "$src" build "$db" half18 candidate
for phase in 0 1; do
    LIBRARYF_INPUT_PHASE="$phase" bash "$r" offline "$src" build "$db" "drop$phase" candidate
done
maps=(ref18 half18 drop0 drop1)
for run in "${maps[@]}"; do
    /usr/bin/python3 "$here/tools/compare.py" "$db" baseline "$run.json" "$run"
    /usr/bin/python3 "$here/windows/window_audit.py" "$db" "$run-win.json" "$run"
    /usr/bin/python3 "$here/tools/audit14.py" "$db" "$run" "$run-audit.json"
done
/usr/bin/python3 "$here/tools/assess-stable.py" ref18 loc18 loc18.json
/usr/bin/python3 "$here/../v15/paired.py" ref18 loc18 paired18.json
if [[ -n ${stair:-} ]]; then
    maps+=(stair18)
    bash "$r" offline "$src" build "$stair" stair18 candidate
    /usr/bin/python3 "$here/tools/stair_icp.py" "$stair" icp.json
    /usr/bin/python3 "$here/tools/audit14.py" "$stair" stair18 stair18-audit.json --icp icp.json
    /usr/bin/python3 "$here/../v15/stair_segments.py" stair18 icp.json stair-segments.json
fi
tools="$here/../v15"
/usr/bin/python3 "$tools/check_tiles.py" tiles.json "${maps[@]}"
/usr/bin/python3 "$tools/replay_info.py" "$db" "${maps[@]}" loc18
/usr/bin/python3 "$here/../v16/motion_check.py" ref18 loc18 motion18.json
/usr/bin/python3 "$here/../v16/head_to_head.py" "$db" ref18 ref18-win.json head-to-head.json
/usr/bin/python3 "$here/../v18/layers.py" ref18 loc18 again layers.json
/usr/bin/python3 "$here/../v18/verify.py" . --table > comparison.md
/usr/bin/python3 "$here/../v18/verify.py" .
