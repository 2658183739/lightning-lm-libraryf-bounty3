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
# Canonicalize the checkout too: the ROS prefix is a physical path.
cd -P -- "$(dirname "$0")/.."
# Isolate OpenCV's optional preview dependency from the onboard runtime.
export LF_NO_OPENCV=${LF_NO_OPENCV:-ON}
export LIBRARYF_STRICT_TBB=${LIBRARYF_STRICT_TBB:-1}
probe_target() (
  set -e
  local tmp
  tmp=$(mktemp -d ./.lf-abi.XXXXXXXX)
  trap 'rm -f -- "$tmp/probe"; rmdir -- "$tmp"' EXIT
  "${CXX:-c++}" -std=c++17 -O2 -Isrc scripts/libraryf_target.cc -ltbb -pthread -o "$tmp/probe"
  LD_BIND_NOW=1 timeout -k 2 20 "$tmp/probe"
)
stage=environment
trap 'echo "FAILED during $stage (line $LINENO). Inspect the preceding diagnostic." >&2' ERR
python3 scripts/libraryf_elf.py --host-only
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
  stage=tbb-probe
  probe_target
  [[ $mode != --check ]] || exit 0
  stage=build
  bash scripts/build_robot.sh
fi
stage=architecture
python3 scripts/libraryf_elf.py
stage=overlay
source scripts/setup.bash
stage=target-runtime
probe_target
stage=overlay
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
for file in bin/run_{slam,loc}_{online,offline}; do
  stage=runtime
  [[ -x $file ]]
  linked=$(LC_ALL=C timeout -k 2 15 ldd "$file")
  python3 scripts/libraryf_elf.py --runtime "$file" <<< "$linked"
  if grep -F 'not found' <<< "$linked"; then echo "Missing runtime library for $file" >&2; exit 1; fi
  loaded=$(sed -n 's/^[[:space:]]*liblightning\.libs\.so => \(.*\) (0x[[:xdigit:]]*)$/\1/p' <<< "$linked")
  if [[ ! -f "$loaded" || ! "$loaded" -ef "$expected" ]]; then
    echo "Unexpected Lightning library for $file. Check the installed workspace and LD_LIBRARY_PATH." >&2
    exit 1
  fi
  # Resolve lazy symbols now and stop in gflags before ROS or sensor setup.
  stage=loader
  case "$file" in
    *offline) flag=input_bag ;;
    *loc_online) flag=global_init ;;
    *) flag=final_save ;;
  esac
  rc=0
  usage_text=$(LD_BIND_NOW=1 timeout -k 2 15 "$file" --help 2>&1) || rc=$?
  if (( rc > 1 )) || [[ $usage_text != *" -config ("* || $usage_text != *" -$flag ("* ]]; then
    echo "Loader check failed for $file (exit $rc)" >&2
    tail -12 <<< "$usage_text" >&2
    exit 1
  fi
  echo "Loader OK: $file"
done
echo "OK: local ROS prefix, Python interfaces and all four online/offline nodes."
if [[ $mode == --prepare ]]; then
  stage=profile
  python3 scripts/onboard.py --settings "$settings" configure m20 --libraryf --domain "$2"
elif [[ $mode == --sensors ]]; then
  stage=sensors
  python3 scripts/onboard.py --settings "$settings" status --json
fi
