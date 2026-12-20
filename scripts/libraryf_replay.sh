#!/usr/bin/env bash
# Workstation only. Use an idle, private ROS 2 domain, never a robot's domain.
set -eo pipefail
if [[ $# -lt 4 || $# -gt 6 || ! $3 =~ ^(5|10)$ || ! $4 =~ ^[0-9]{1,3}$ || ! ${5-1} =~ ^(1|2)$ ||
      ( $# -eq 6 && ! $6 =~ ^--(resident-map|tiled|legacy)$ ) ]] || (( 10#$4 < 1 || 10#$4 > 101 )); then
  echo "usage: bash scripts/libraryf_replay.sh BAG_DIR NEW_DIR 5|10 UNUSED_DOMAIN_1_TO_101 [1|2 [--resident-map|--tiled|--legacy]]" >&2
  exit 1
fi
root=$(cd "$(dirname "$0")/.." && pwd)
bag=$(realpath "$1")
reference=
if [[ -n ${LIBRARYF_REFERENCE_MAP:-} ]]; then
  if [[ ${LIBRARYF_SLAM_ONLY:-0} == 1 ]]; then
    echo "Reference map and SLAM-only mode are mutually exclusive." >&2
    exit 1
  fi
  reference=$(realpath -- "$LIBRARYF_REFERENCE_MAP")
  test -s "$reference/index.txt"
  dest=$(realpath -m -- "$2")
  [[ $dest != "$reference" && $dest != "$reference/"* ]] || {
    echo "Choose an output directory outside the map." >&2
    exit 1
  }
fi
[[ -f $bag/metadata.yaml && -x $root/bin/run_slam_online && -x $root/bin/run_loc_online ]] || {
  echo "Expected a rosbag2 directory and both online binaries under bin/" >&2
  exit 1
}
export ROS_DOMAIN_ID=$((10#$4)) ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$root/config/fastdds.xml"
export PYTHONPATH="$root/scripts:${PYTHONPATH:-}"
for key in ${!LF_EXPERIMENT_@}; do unset "$key"; done
rate=${5-1}
# Configure both ends together. Never request reliable delivery from live drivers.
default_qos=best_effort
if [[ $rate == 2 ]]; then default_qos=reliable; fi
reliability=${LIBRARYF_REPLAY_QOS:-$default_qos}
ack=()
case $reliability in
  reliable) ack=(--wait-for-all-acked 3000);;
  best_effort) ;;
  *) echo "LIBRARYF_REPLAY_QOS must be reliable or best_effort" >&2; exit 2;;
esac
mkdir -- "$2"
cd -- "$2"
printf '%s\n' "$reliability" > reliability.txt
printf '%s\n' "$rate" > rate.txt
out=$PWD
player_env=()
if [[ -n ${LIBRARYF_PLAYER_SHM_MIB:-} ]]; then
  profile="$out/player-fastdds.xml"
  python3 "$root/scripts/libraryf_player_profile.py" "$root/config/fastdds.xml" "$profile" "$LIBRARYF_PLAYER_SHM_MIB"
  player_env=(env "FASTRTPS_DEFAULT_PROFILES_FILE=$profile" "FASTDDS_DEFAULT_PROFILES_FILE=$profile")
fi
mkdir slam loc
extra=()
if [[ $3 == 10 ]]; then extra=(--config "$root/config/m20_pro.yaml"); fi
python3 "$root/scripts/onboard.py" --settings "$out/test.json" configure m20 --domain "$ROS_DOMAIN_ID" --libraryf "${extra[@]}"
python3 - "$bag/metadata.yaml" "$reliability" <<'PY'
import sys, yaml
from pathlib import Path
import rclpy
meta = yaml.safe_load(Path(sys.argv[1]).read_text())['rosbag2_bagfile_information']
msgs = {t["topic_metadata"]["name"]: t for t in meta["topics_with_message_count"]}
topics = ["/LIDAR/POINTS", "/IMU"]
counts = [int(msgs[t]["message_count"]) for t in topics]
if min(counts) < 1:
    sys.exit("Empty sensor stream")
Path('counts.txt').write_text('%d %d\n' % tuple(counts))
# Keep reliable writer history aligned with both replay readers.
depths = [64,1600] if sys.argv[2] == "reliable" else [16,1000]
qos = {t:dict(reliability=sys.argv[2],history='keep_last',depth=d) for t,d in zip(topics,depths)}
Path('qos.yaml').write_text(yaml.safe_dump(qos))
rclpy.init(args=[])
n = rclpy.create_node('libraryf_check_domain')
try:
    for _ in range(20):
        rclpy.spin_once(n,timeout_sec=.1)
    if any(n.count_publishers(t) for t in topics+['/lightning/pose','/lightning/tf']) or any(
            name == '/lightning/save_map' for name, _ in n.get_service_names_and_types()):
        sys.exit("ROS domain is already in use")
finally:
    n.destroy_node()
    rclpy.shutdown()
PY
read -r lidar imu < counts.txt
affinity=()
helpers=()
if [[ -n ${LIBRARYF_APP_CPUS:-} ]]; then
  taskset -c "$LIBRARYF_APP_CPUS" true
  affinity=(taskset -c "$LIBRARYF_APP_CPUS")
  # Keep the player and observer off the constrained application cores
  # whenever the caller has spare CPUs. Never widen the helper cpuset.
  spare=$(python3 - "$LIBRARYF_APP_CPUS" <<'PY'
import os, subprocess, sys
assigned = subprocess.check_output(["taskset", "-c", sys.argv[1], sys.executable, "-c",
                                    "import os; print(*os.sched_getaffinity(0))"])
print(",".join(map(str, sorted(os.sched_getaffinity(0) - set(map(int, assigned.split()))))))
PY
)
  if [[ -n $spare ]]; then helpers=(taskset -c "$spare"); fi
fi
app=
player=
watcher=
stop_child() {
  local child=$1
  [[ -n $child ]] || return 0
  if [[ $child == "$watcher" ]]; then
    : > "$out/loc/observer.stop"
  else
    kill -INT "$child" 2>/dev/null || true
  fi
  for i in {1..100}; do
    if ! kill -0 "$child" 2>/dev/null; then break; fi
    sleep .2
  done
  if kill -0 "$child" 2>/dev/null; then
    kill -TERM "$child" 2>/dev/null || true
    echo "Timed out waiting for $child" >&2
    return 1
  fi
  wait "$child"
}
trap 'stop_child "$player" || true; stop_child "$app" || true; stop_child "$watcher" || true' EXIT
fingerprint() {
  (cd "$1"; find . -type f -print0 | sort -z | xargs -0 sha256sum)
}
map=$out/slam/data/map
config=$out/test.yaml
result=0
modes=(slam localize)
if [[ ${LIBRARYF_SLAM_ONLY:-0} == 1 ]]; then modes=(slam); fi
if [[ -n $reference ]]; then
  map=$reference
  modes=(localize)
  fingerprint "$map" > "$out/slam/map.sha"
  printf '%s\n' "$map" > "$out/reference-map.txt"
fi
for mode in "${modes[@]}"; do
  args=()
  audit=()
  if [[ $mode == slam ]]; then
    cd "$out/slam"
    binary=run_slam_online
  else
    cd "$out/loc"
    binary=run_loc_online
    python3 - "$config" "$map" "${6:-}" <<'PY'
import sys, json
from pathlib import Path
from libraryf_runtime import select_map
policy = {"": "auto", "--resident-map": "resident", "--tiled": "tiled", "--legacy": "legacy"}[sys.argv[3]]
updated, plan = select_map(Path(sys.argv[1]).read_text(), Path(sys.argv[2]), True, policy)
Path("runtime.yaml").write_text(updated)
Path("map-plan.json").write_text(json.dumps(plan, indent=2))
PY
    config=$PWD/runtime.yaml
    args=(--global_init --map_path "$map" --trajectory "$PWD/traj.tum" -- --ros-args
          -r /tf:=/lightning/tf -r /initialpose:=/lightning/initialpose)
    audit=(--trajectory traj.tum --outputs outputs.csv)
    "${helpers[@]}" python3 "$root/scripts/libraryf_observe.py" outputs.csv observer.stop > observer.log 2>&1 &
    watcher=$!
  fi
  # Keep the live preset intact for the next stage's configuration checks.
  sensor_config=$config
  if [[ $reliability == reliable ]]; then
    python3 - "$config" "$reliability" <<'PY'
import sys
from pathlib import Path
from libraryf_runtime import replay_config
Path("replay.yaml").write_text(replay_config(Path(sys.argv[1]).read_text(), sys.argv[2]))
PY
    sensor_config=$PWD/replay.yaml
  fi
  mkdir log
  python3 - "$mode" > env.sh <<'PY'
import sys, shlex
from pathlib import Path
from libraryf_runtime import options
import json, os
plan = json.loads(Path("map-plan.json").read_text()) if sys.argv[1] == "localize" else None
for key,value in options(sys.argv[1],Path.cwd(),os.getenv("LIBRARYF_APP_CPUS"),plan).items():
    print('export',key+'='+shlex.quote(value))
PY
  if [[ $mode == slam && ${LIBRARYF_FINAL_SAVE:-0} == 1 ]]; then args+=(--final_save); fi
  (source env.sh; export LF_EXPERIMENT_REPLAY_MATCH=1; exec "${affinity[@]}" "$root/bin/$binary" --config "$sensor_config" --rviz --console=plain "${args[@]}") > console.log 2>&1 &
  app=$!
  for i in {1..60}; do
    kill -0 "$app"
    if grep -q 'Hz (wall): LiDAR 0.0' console.log; then break; fi
    sleep 1
  done
  grep -q 'Hz (wall): LiDAR 0.0' console.log
  if [[ -n $watcher ]]; then kill -0 "$watcher"; fi
  grep Cpus_allowed_list "/proc/$app/status" > affinity.txt
  if [[ $reliability == best_effort && -x $root/bin/libraryf_player && ${LIBRARYF_PLAYER:-auto} != cli ]]; then
    echo rosbag2_transport_grace > player-mode.txt
    "${helpers[@]}" "${player_env[@]}" "$root/bin/libraryf_player" "$bag" "$rate" > playback.log 2>&1 &
  else
    echo ros2_cli > player-mode.txt
    "${helpers[@]}" "${player_env[@]}" ros2 bag play "$bag" --start-paused --rate "$rate" --read-ahead-queue-size 2500 \
      "${ack[@]}" --topics /LIDAR/POINTS /IMU --qos-profile-overrides-path "$out/qos.yaml" > playback.log 2>&1 &
  fi
  player=$!
  "${helpers[@]}" python3 "$root/scripts/libraryf_ready.py" "$mode"
  # Wait until taskset has exec'd the player. A short bag may be finished.
  if ! grep Cpus_allowed_list "/proc/$player/status" > player-affinity.txt 2>/dev/null; then
    echo unavailable > player-affinity.txt
  fi
  wait "$player"
  player=
  n=$(( $(wc -l <console.log) + 1 ))
  for i in {1..90}; do
    kill -0 "$app"
    if tail -n "+$n" console.log | grep -F 'Hz (wall): LiDAR 0.0 | IMU 0.0 ' > idle.txt; then break; fi
    sleep 1
  done
  test -s idle.txt
  if [[ $mode == slam ]]; then
    for id in map map_repeated; do
      timeout 240 ros2 service call /lightning/save_map lightning/srv/SaveMap "{map_id: $id}" > "$id.log" 2>&1
      grep -Eq 'response[=:][[:space:]]*0\b' "$id.log"
      fingerprint "data/$id" > "$id.sha"
      for f in uniform.pcd dense.pcd; do if [[ -f $f ]]; then sha256sum "$f" >> "$id.views"; fi; done
    done
    diff -u map.sha map_repeated.sha
    if [[ -f map.views || -f map_repeated.views ]]; then diff -u map.views map_repeated.views; fi
  fi
  stop_child "$app"
  app=
  if [[ -n $watcher ]]; then
    stop_child "$watcher"
    watcher=
    fingerprint "$map" > after.sha
    diff -u "$out/slam/map.sha" after.sha
  fi
  rc=0
  python3 "$root/scripts/libraryf_audit.py" console.log --map "$map" --expected "$lidar" "$imu" \
    --global-init --source-bag "$bag" "${audit[@]}" > audit.json || rc=$?
  cat audit.json
  case $rc in 0) ;; 2) result=2 ;; *) exit 1 ;; esac
done
trap - EXIT
exit "$result"
