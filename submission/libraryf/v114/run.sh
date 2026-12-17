#!/usr/bin/env bash
# From a fresh Humble shell. PR mode takes its separate source and CMake build.
set -eo pipefail
if [[ $# -ne 5 && $# -ne 6 ]]; then
    echo "Usage: bash run.sh ours|pr SRC DB3 NEW_RUN m20|matched|corridor|mid360 [PR_BUILD]" >&2
    exit 2
fi
mode=$1
src=$(realpath "$2")
bag=$(realpath "$3")
out=$(realpath -m "$4")
profile=$5
root=$(cd "$(dirname "$0")/../../.." && pwd)
[[ -f $bag && -x $src/bin/run_slam_offline ]]
source /opt/ros/humble/setup.bash
for flag in ${!LF_EXPERIMENT_@}; do unset "$flag"; done
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 LC_ALL=C
case "$mode" in
    ours) source "$src/scripts/setup.bash" ;;
    pr)
        build=$(realpath "${6:?pass PR CMake build path}")
        pangolin=${PANGOLIN_PREFIX:-$src/.deps}
        export AMENT_PREFIX_PATH="$build/ament_cmake_index:${AMENT_PREFIX_PATH:-}"
        export LD_LIBRARY_PATH="$build/src:$build/thirdparty/livox_ros_driver:$build:$pangolin/lib:${LD_LIBRARY_PATH:-}"
        export PYTHONPATH="$build/rosidl_generator_py:${PYTHONPATH:-}"
        ;;
    *) exit 2 ;;
esac
mkdir "$out"
cd "$out"
case "$profile" in
    m20|mid360)
        preset=m20_pro
        if [[ $profile == mid360 ]]; then preset=mid360; fi
        sed -E 's/^(  (with_ui):) true/\1 false/' "$src/config/$preset.yaml" > test.yaml
        ;;
    matched|corridor)
        config="$root/config/m20_pro.yaml"
        if [[ $profile == corridor ]]; then
            python3 "$root/scripts/libraryf_corridor.py" "$config" "$out/corridor.yaml"
            config="$out/corridor.yaml"
        fi
        python3 "$root/scripts/onboard.py" --settings "$out/test.json" configure m20 \
          --domain 77 --libraryf --config "$config"
        if [[ $mode == ours ]]; then
            PYTHONPATH="$src/scripts:$PYTHONPATH" python3 - > env.sh <<'PY'
import shlex
from pathlib import Path
from libraryf_runtime import options
for k, v in options("slam", Path.cwd(), None, None).items():
    print('export', k + '=' + shlex.quote(v))
PY
            source env.sh
        fi
        ;;
    *) exit 2 ;;
esac
/usr/bin/time -v -o timing.txt "$src/bin/run_slam_offline" --config "$out/test.yaml" \
  --input_bag "$bag" --map_path "$out/map/" > console.log 2>&1 || { tail console.log; exit 1; }
sha256sum map/{global.pcd,places.bin} > map-sha256.txt
tail -1 console.log
