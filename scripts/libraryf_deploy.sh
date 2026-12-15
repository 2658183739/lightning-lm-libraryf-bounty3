#!/usr/bin/env bash
# Offline, no changes to the firmware, ROS installation, services or CPU policy.
set -eo pipefail
usage() {
  echo "Usage: bash scripts/libraryf_deploy.sh [--check|--build|--verify|--prepare DOMAIN NEW.json|--sensors SETTINGS.json]"
}
mode=${1:---check}
case "$mode" in
  --check|--build|--verify) [[ $# -le 1 ]] || { usage; exit 2; } ;;
  --prepare)
    [[ $# == 3 && $2 =~ ^[0-9]{1,3}$ && $3 == *.json ]] && (( 10#$2 <= 232 )) || { usage; exit 2; }
    settings=$(realpath -m -- "$3")
    for file in "$settings" "${settings%.json}.yaml"; do
      if [[ -e $file || -L $file ]]; then echo "Keep existing file $file. Choose a fresh profile." >&2; exit 2; fi
    done ;;
  --sensors) [[ $# == 2 && -f $2 ]] || { usage; exit 2; }; settings=$(realpath -- "$2") ;;
  --help|-h) usage; exit 0 ;;
  *) usage; exit 2 ;;
esac
cd "$(dirname "$0")/.."
stage=environment
trap 'echo "FAILED during $stage (line $LINENO). Inspect the preceding diagnostic." >&2' ERR
case "${ROS_DISTRO:-}" in
  humble|jazzy|foxy) ;;
  *) echo "Source a matching /opt/ros/<distro>/setup.bash in a fresh terminal first." >&2; exit 1 ;;
esac
echo "Linux $(uname -m) / ROS $ROS_DISTRO / $(nproc) CPUs"
df -h .
grep -E '^(MemAvailable|SwapFree)' /proc/meminfo
stamp=install/lightning/share/lightning/ros_distro
if [[ -f $stamp && $(cat "$stamp") != "$ROS_DISTRO" ]]; then
  echo "Use a separate clean checkout for each ROS distribution." >&2
  exit 1
fi
if [[ $mode == --check || $mode == --build || $mode == --prepare ]]; then
  stage=dependencies
  bash scripts/build_robot.sh --check
  [[ $mode != --check ]] || exit 0
  stage=build
  bash scripts/build_robot.sh
fi
stage=overlay
source scripts/setup.bash
prefix=$(ros2 pkg prefix lightning)
[[ $(realpath "$prefix") == "$PWD/install/lightning" ]]
stage=runtime
python3 -c 'import rclpy, yaml, sensor_msgs.msg, geometry_msgs.msg, tf2_msgs.msg, lightning.srv'
expected="$PWD/install/lightning/lib/liblightning.libs.so"
built=build/lightning/src/liblightning.libs.so
if [[ -f $built ]] && command -v readelf >/dev/null; then
  build_id() { LC_ALL=C readelf -n "$1" | awk '/Build ID:/ {print $NF}'; }
  current=$(build_id "$built")
  installed=$(build_id "$expected")
  if [[ -n $current && $current != "$installed" ]]; then
    echo "The build and installed library differ. Run bash scripts/build_robot.sh to reinstall." >&2
    exit 1
  fi
fi
for file in bin/run_slam_online bin/run_loc_online; do
  [[ -x $file ]]
  linked=$(ldd "$file")
  if grep -F 'not found' <<< "$linked"; then echo "Missing runtime library for $file" >&2; exit 1; fi
  if ! grep -Fq "liblightning.libs.so => $expected (" <<< "$linked"; then
    echo "Unexpected Lightning library for $file. Check the installed workspace and LD_LIBRARY_PATH." >&2
    exit 1
  fi
done
echo "OK: local ROS prefix, Python interfaces and both online executables."
if [[ $mode == --prepare ]]; then
  stage=profile
  python3 scripts/onboard.py --settings "$settings" configure m20 --libraryf --domain "$2"
elif [[ $mode == --sensors ]]; then
  stage=sensors
  python3 scripts/onboard.py --settings "$settings" status --json
fi
