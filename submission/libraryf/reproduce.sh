#!/usr/bin/env bash
set -eo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)

usage() {
    cat <<'EOF'
bash reproduce.sh build SRC BUILD
bash reproduce.sh offline SRC BUILD DB3 NEW_RUN candidate|baseline
bash reproduce.sh online SRC BUILD BAG_DIR NEW_RUN
bash reproduce.sh localize SRC BUILD DB3 MAPPING_RUN NEW_RUN
bash reproduce.sh measure DB3 BASELINE_RUN CANDIDATE_RUN NEW_RESULTS
bash reproduce.sh verify-bag DB3

Set LIBRARYF_V17=1 for vertical plane constraints and robust tracking (includes v1.6).
Set LIBRARYF_V16=1 for shorter overlaps, motion-aware detail and geometric tracking checks (includes v1.5).
Set LIBRARYF_V15=1 for compact detail views with sliced map export and source-plane headings (includes v1.4).
Set LIBRARYF_V14=1 for adaptive input and map detail (includes v1.3).
Set LIBRARYF_INPUT_PHASE=0 or 1 to keep even or odd M20 scans before SLAM (offline only).
Set LIBRARYF_HALF_RATE=1 for the offline every-second-update stress test.
Set LIBRARYF_V110=1 for memory-bounded v1.9 geometry.
Set LIBRARYF_V112=1 for bounded late-scan history and localization startup.
Also set LIBRARYF_PLANAR_TRIAL=1 for experimental full-rate horizontal revisits (mapping only).
Set LIBRARYF_V19=1 for bounded export tilt and real upper returns from unused scans.
Set LIBRARYF_V18=1 for facade refinement, detail tilt and two map resolutions.
Set LIBRARYF_V13=1 for confidence-weighted candidate mapping and guarded
tracking refinement on localize. The default remains the released v1.
EOF
}

command=${1:-help}
if (( $# )); then shift; fi

case "$command" in
    help|--help|-h) usage; exit 0 ;;
    build|verify-bag|offline|online|localize|measure) ;;
    *) usage >&2; exit 2 ;;
esac

if [[ $command == verify-bag ]]; then
    [[ $# == 1 ]] || { usage >&2; exit 2; }
    expected=2d94aebf7d43c017c54a88d80d1420b68a8a0a9e542e912e8ef21fccfe9834a0
    actual=$(sha256sum < "$1")
    if [[ ${actual%% *} != "$expected" ]]; then
        echo "Unexpected SHA-256 for $1: ${actual%% *}" >&2
        exit 1
    fi
    echo "LibraryF input verified: $expected"
    exit 0
fi

source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"

if [[ $command == measure ]]; then
    [[ $# == 4 ]] || { usage >&2; exit 2; }
    bag=$(realpath -e -- "$1")
    base=$(realpath -e -- "$2")
    candidate=$(realpath -e -- "$3")
    if [[ ${base##*/} == "${candidate##*/}" || ${candidate##*/} == reference ]]; then
        echo "Use distinct run directory names and avoid naming the candidate reference." >&2
        exit 2
    fi
    mkdir -- "$4"
    result=$(realpath -e -- "$4")
    /usr/bin/python3 "$here/evaluate_native_walls.py" "$result/native-walls.json" \
        "$base/map/global.pcd" "$candidate/map/global.pcd"
    /usr/bin/python3 "$here/evaluate_fixed_libraryf_regions.py" --reference "$base" \
        --bag "$bag" --output "$result/fixed-regions.json" "$candidate"
    /usr/bin/python3 "$here/evaluate_common_cells.py" --reference "$base" --bag "$bag" \
        --plan "$result/fixed-regions.json" --output "$result/common-cells.json" "$candidate"
    /usr/bin/python3 "$here/plot_native_maps.py" "$base/map/global.pcd" \
        "$candidate/map/global.pcd" "$result"
    exit 0
fi

case "$command:$#" in
    build:2|offline:5|online:4|localize:5) ;;
    *) usage >&2; exit 2 ;;
esac

src=$(realpath -e -- "$1")
build=$(realpath -m -- "$2")
pangolin=$(realpath -m -- "${PANGOLIN_PREFIX:-$src/.deps}")

if [[ $command == build ]]; then
    export CCACHE_BASEDIR=${CCACHE_BASEDIR:-$src}
    launcher=()
    if command -v ccache >/dev/null; then
        launcher=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
    fi
    if [[ ! -f $pangolin/lib/cmake/Pangolin/PangolinConfig.cmake ]]; then
        mkdir -p -- "$build"
        unzip -DD -nq "$src/thirdparty/Pangolin-0.9.3.zip" -d "$build"
        cmake -S "$build/Pangolin-0.9.3" -B "$build/pangolin" \
            -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$pangolin" \
            -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF -DBUILD_PANGOLIN_PYTHON=OFF \
            -DBUILD_PANGOLIN_LIBOPENEXR=OFF "${launcher[@]}"
        cmake --build "$build/pangolin" --parallel "${JOBS:-2}"
        cmake --install "$build/pangolin"
    fi
    cmake -S "$src" -B "$build" -DCMAKE_BUILD_TYPE=Release \
        -DPangolin_DIR="$pangolin/lib/cmake/Pangolin" -DPython3_EXECUTABLE=/usr/bin/python3 \
        -DPYTHON_EXECUTABLE=/usr/bin/python3 "${launcher[@]}"
    cmake --build "$build" --target run_slam_offline run_slam_online run_loc_offline \
        livox_interfaces2__rosidl_typesupport_introspection_cpp \
        lightning__rosidl_typesupport_introspection_cpp lightning__rosidl_typesupport_fastrtps_cpp \
        lightning__rosidl_typesupport_c__pyext \
        --parallel "${JOBS:-2}"
    exit 0
fi

export AMENT_PREFIX_PATH="$build/ament_cmake_index${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export PYTHONPATH="$build/rosidl_generator_py${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="$build/src:$build/thirdparty/livox_ros_driver:$build:$pangolin/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export OMP_NUM_THREADS=2
for flag in ${!LF_EXPERIMENT_@}; do
    unset "$flag"
done
if [[ $command == offline && $5 != baseline && $5 != candidate ]]; then
    usage >&2
    exit 2
fi
if [[ ${LIBRARYF_V112:-0} == 1 && ( $command != offline || $5 == candidate ) ]]; then
    export LIBRARYF_V110=1 LF_EXPERIMENT_LATE_HISTORY=1
    if [[ $command == localize ]]; then
        export LF_EXPERIMENT_STARTUP_NDT=1 OMP_THREAD_LIMIT=2 OMP_WAIT_POLICY=PASSIVE
    fi
fi
if [[ ${LIBRARYF_V110:-0} == 1 ]]; then
    export MALLOC_ARENA_MAX=${MALLOC_ARENA_MAX:-2} MALLOC_TRIM_THRESHOLD_=${MALLOC_TRIM_THRESHOLD_:-131072}
    export LIBRARYF_V19=1
    if [[ ${LIBRARYF_PLANAR_TRIAL:-0} == 1 && $command == offline && $5 == candidate && ${LIBRARYF_HALF_RATE:-0} != 1 && -z ${LIBRARYF_INPUT_PHASE:-} ]]; then
        export LF_EXPERIMENT_REVISIT_XY=1
    fi
fi
if [[ ${LIBRARYF_V19:-0} == 1 ]]; then export LIBRARYF_V18=1; fi
if [[ ${LIBRARYF_V18:-0} == 1 && ( $command != offline || $5 == candidate ) ]]; then
    export LIBRARYF_V17=1 LF_EXPERIMENT_FACADE_TRACKS=1 LF_EXPERIMENT_DETAIL_TILT=1
    if [[ $command == localize ]]; then export LF_EXPERIMENT_TRACKING_CONTINUITY=1; fi
    if [[ $command == localize && ${LIBRARYF_V19:-0} == 1 ]]; then export LF_EXPERIMENT_TURN_SHOCK=1; fi
fi
if [[ ${LIBRARYF_V17:-0} == 1 && ( $command != offline || $5 == candidate ) ]]; then
    export LIBRARYF_V16=1 LF_EXPERIMENT_UPRIGHT_WALL=1 LF_EXPERIMENT_TRACKING_TRUST=1
fi
if [[ ${LIBRARYF_V16:-0} == 1 && ( $command != offline || $5 == candidate ) ]]; then
    export LIBRARYF_V15=1 LF_EXPERIMENT_MOTION_DETAIL=1 LF_EXPERIMENT_TRACKING_SUPPORT=1 LF_EXPERIMENT_SHORT_OVERLAP=1
fi
if [[ ${LIBRARYF_V15:-0} == 1 && ( $command != offline || $5 == candidate ) ]]; then
    export LIBRARYF_V14=1 LF_EXPERIMENT_COMPACT_DETAIL=1 LF_EXPERIMENT_SOURCE_HEADING=1
    export LF_EXPERIMENT_BOUNDED_IMU_GAP=1
fi
if [[ ${LIBRARYF_V14:-0} == 1 && ( $command != offline || $5 == candidate ) ]]; then
    export LIBRARYF_V13=1 LF_EXPERIMENT_ADAPTIVE_INPUT=1
fi
if [[ $command == online || ( $command == offline && $5 == candidate ) ]]; then
    export LF_EXPERIMENT_VERIFIED_REVISITS=1 LF_EXPERIMENT_LOCAL_PLANES=1
    export LF_EXPERIMENT_LOCAL_NORMALS=1 LF_EXPERIMENT_MEDIUM_PLANES=1
    export LF_EXPERIMENT_WALL_HEADING=1
    if [[ ${LIBRARYF_V13:-0} == 1 ]]; then export LF_EXPERIMENT_PLANE_CONFIDENCE=1; fi
fi

input_args=()
if [[ -n ${LIBRARYF_INPUT_PHASE:-} ]]; then
    if [[ $command != offline || ${LIBRARYF_HALF_RATE:-0} != 0 || ! $LIBRARYF_INPUT_PHASE =~ ^[01]$ ]]; then
        echo "Choose input phase 0 or 1 for offline mapping without HALF_RATE" >&2
        exit 2
    fi
    input_args+=(--lidar_phase="$LIBRARYF_INPUT_PHASE")
    if [[ $5 == candidate && ${LIBRARYF_V15:-0} == 1 ]]; then export LF_EXPERIMENT_SPARSE_INPUT=1; fi
fi
bag=$(realpath -e -- "$3")
destination=$4
if [[ $command == localize ]]; then
    if [[ ${LIBRARYF_V13:-0} == 1 ]]; then export LF_EXPERIMENT_TRACKING_POINTS=1; fi
    mapping=$(realpath -e -- "$4")
    destination=$5
fi
mkdir -- "$destination"
cd -- "$destination"
run=$PWD
if [[ $command == offline && ${LIBRARYF_V18:-0} == 1 && $5 == candidate ]]; then
    export LF_EXPERIMENT_STRUCTURE="$run/dense.pcd"
    if [[ ${LIBRARYF_V19:-0} == 1 ]]; then export LF_EXPERIMENT_RESERVE="$run/uniform.pcd"; fi
fi
config="$run/m20_pro.yaml"
sed -E 's/^(  (with_ui|optimize_on_every_keyframe):) true/\1 false/' \
    "$src/config/m20_pro.yaml" > "$config"
# Same sampling budget for either phase of the sparse-input test.
if [[ ${LF_EXPERIMENT_SPARSE_INPUT:-0} == 1 ]]; then
    sed -i -E 's/^(  (filter_size_scan|filter_size_map):) 0\.5$/\1 0.425/' "$config"
fi
if [[ $command == offline && ${LIBRARYF_HALF_RATE:-0} == 1 ]]; then
    sed -i -E 's/^(  skip_lidar_num:) 0/\1 2/' "$config"
    grep -q '^  skip_lidar_num: 2$' "$config"
fi
if [[ $command == online ]]; then
    sed -i -E 's/^(  sensor_qos:) best_effort/\1 reliable/' "$config"
fi
{
    sha256sum "$config"
    if [[ -n ${LIBRARYF_INPUT_PHASE:-} ]]; then echo "LIBRARYF_INPUT_PHASE=$LIBRARYF_INPUT_PHASE"; fi
    (env | LC_ALL=C sort | grep '^LF_EXPERIMENT_' || true)
} > run-config.txt

case "$command" in
    offline)
        [[ -f $bag ]]
        exe="$src/bin/run_slam_offline"
        status=0
        /usr/bin/time -v -o timing.txt "$exe" --config "$config" \
            --input_bag "$bag" --map_path "$run/map/" "${input_args[@]}" > console.log 2>&1 || status=$?
        printf '%s\n' "$status" > exit-code.txt
        [[ $status == 0 ]] || exit "$status"
        sha256sum map/global.pcd map/places.bin > map-sha256.txt
        ;;
    online)
        [[ -f $bag/metadata.yaml ]]
        /usr/bin/python3 -c '
from lightning.srv import SaveMap
from rclpy.type_support import check_for_type_support
check_for_type_support(SaveMap)
' || { echo 'SaveMap Python type support is unavailable. Run reproduce.sh build.' >&2; exit 1; }
        export ROS_DOMAIN_ID=${LIBRARYF_ROS_DOMAIN_ID:-84} ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1
        export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
        export FASTRTPS_DEFAULT_PROFILES_FILE="$here/online_shm.xml"
        "$src/bin/run_slam_online" --config "$config" > console.log 2>&1 &
        server=$!
        stop_server() {
            if kill -0 "$server" 2>/dev/null; then kill -INT "$server"; fi
            wait "$server" || true
        }
        trap stop_server EXIT
        ready=false
        for attempt in $(seq 1 30); do
            if ! kill -0 "$server" 2>/dev/null; then
                echo "Online mapping exited during startup. See $run/console.log" >&2
                exit 1
            fi
            if timeout 4 ros2 service type /lightning/save_map 2>/dev/null |
                grep -q 'lightning/srv/SaveMap'; then
                ready=true
                break
            fi
            sleep 1
        done
        if ! "$ready"; then
            echo "SaveMap service timed out. See $run/console.log" >&2
            exit 1
        fi
        date --iso-8601=seconds > playback-start.txt
        /usr/bin/time -v -o timing.txt ros2 bag play "$bag" --rate 1.0 \
            --read-ahead-queue-size 2500 --topics /LIDAR/POINTS /IMU \
            --qos-profile-overrides-path "$here/online_qos_keep_all.yaml" > playback.log 2>&1
        date --iso-8601=seconds > playback-end.txt
        # The player can exit while messages are still in the subscriber queues.
        # Require a fresh status sample with neither sensor receiving data.
        settle_from=$(( $(wc -l < console.log) + 1 ))
        settle_deadline=$(( SECONDS + 90 ))
        until tail -n "+$settle_from" console.log |
            grep -F ' | input paused | ' |
            grep -F 'Hz (wall): LiDAR 0.0 | IMU 0.0 ' > input-idle.txt; do
            if ! kill -0 "$server" 2>/dev/null || (( SECONDS >= settle_deadline )); then
                echo "Mapping input did not settle after playback. See $run/console.log" >&2
                exit 1
            fi
            sleep 1
        done
        timeout 240 ros2 service call /lightning/save_map lightning/srv/SaveMap \
            '{map_id: map}' > save.log 2>&1
        grep -Eq 'response[=:][[:space:]]*0\b' save.log
        timeout 240 ros2 service call /lightning/save_map lightning/srv/SaveMap \
            '{map_id: map_repeated}' > save-repeated.log 2>&1
        grep -Eq 'response[=:][[:space:]]*0\b' save-repeated.log
        for artifact in data/{map,map_repeated}/{global.pcd,places.bin}; do
            if [[ ! -s $artifact ]]; then
                echo "SaveMap did not produce $artifact. See $run/console.log" >&2
                exit 1
            fi
        done
        sha256sum data/{map,map_repeated}/{global.pcd,places.bin} > map-sha256.txt
        if cmp -s data/{map,map_repeated}/global.pcd && cmp -s data/{map,map_repeated}/places.bin; then
            printf 'Map and localization index are byte-identical.\n' > repeat-check.txt
        else
            # Some PCD exports vary in fields unused by spatial comparison.
            # The place index embeds an eight-byte fingerprint of its own PCD.
            /usr/bin/python3 - "$here" > repeat-check.txt <<'PYTHON'
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, sys.argv[1])
from pcd_io import read_pcd_xyz

first = Path("data/map")
second = Path("data/map_repeated")
if not np.array_equal(read_pcd_xyz(first / "global.pcd"), read_pcd_xyz(second / "global.pcd")):
    sys.exit("Repeated map point coordinates differ. See map-sha256.txt.")
index_a = (first / "places.bin").read_bytes()
index_b = (second / "places.bin").read_bytes()
fingerprint = slice(20, 28)
if index_a[:fingerprint.start] != index_b[:fingerprint.start] or index_a[fingerprint.stop:] != index_b[fingerprint.stop:]:
    sys.exit("Repeated map index data differ. See map-sha256.txt.")
print("File hashes differ. XYZ coordinates and place index data excluding the embedded cloud fingerprint match.")
PYTHON
        fi
        ln -s data/map map
        printf '0\n' > exit-code.txt
        ;;
    localize)
        [[ -f $bag ]]
        sha256sum "$mapping"/map/{global.pcd,places.bin} > map-sha256-before.txt
        exe="$src/bin/run_loc_offline"
        status=0
        /usr/bin/time -v -o timing.txt "$exe" --global_init --config "$config" \
            --input_bag "$bag" --map_path "$mapping/map/" --trajectory "$run/trajectory.txt" \
            > console.log 2>&1 || status=$?
        printf '%s\n' "$status" > exit-code.txt
        sha256sum "$mapping"/map/{global.pcd,places.bin} > map-sha256-after.txt
        cmp map-sha256-{before,after}.txt
        [[ $status == 0 ]] || exit "$status"
        [[ -s trajectory.txt ]]
        ;;
esac
