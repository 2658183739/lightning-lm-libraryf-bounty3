#!/usr/bin/env bash
# Observe a live localization process. Never launch, signal or reconfigure it.
set -euo pipefail
mode=arm64
if [[ ${1:-} == --workstation ]]; then mode=workstation; shift; fi
if [[ $# != 3 || ! $1 =~ ^[1-9][0-9]*$ ]]; then
  echo "Usage: bash scripts/libraryf_soak.sh [--workstation] PID ACTIVE_TUM NEW_OUTPUT_DIR" >&2
  exit 2
fi
args=()
if [[ $mode == arm64 ]]; then
  case "$(uname -m)" in arm64|aarch64) ;; *) echo 'ARM64 host required' >&2; exit 2;; esac
  export LIBRARYF_TARGET_ARCH=arm64
  args+=(--require-arm64)
fi
pid=$1
root=$(cd -P -- "$(dirname "$0")/.." && pwd)
traj=$(realpath -e -- "$2")
out=$(realpath -m -- "$3")
check_node() {
  [[ /proc/$pid/exe -ef $root/bin/run_loc_online || /proc/$pid/exe -ef $root/bin/run_loc_offline ]] ||
    { echo "Expected a live localization executable from this build" >&2; exit 1; }
  local fd
  for fd in /proc/"$pid"/fd/*; do
    if [[ -f $traj && -s $traj && $traj -ef $fd ]]; then return 0; fi
  done
  echo 'The node must hold the active, nonempty TUM file open' >&2
  exit 1
}
check_node
mkdir -- "$out"
cd "$root"
export LIBRARYF_STRICT_TBB=1
bash scripts/libraryf_deploy.sh --verify > "$out/preflight.log" 2>&1 ||
  { tail -20 "$out/preflight.log" >&2; exit 1; }
check_node
[[ -z ${LF_SOAK_TEMP_C:-} ]] || args+=(--max-temp-c "$LF_SOAK_TEMP_C")
[[ -z ${LF_SOAK_RSS_MIB:-} ]] || args+=(--max-rss-mib "$LF_SOAK_RSS_MIB")
[[ -z ${LF_SOAK_GROWTH_MIB:-} ]] || args+=(--max-growth-mib "$LF_SOAK_GROWTH_MIB")
args+=(--seconds "${LF_SOAK_SECONDS:-3600}" --warmup "${LF_SOAK_WARMUP:-300}"
       --stall "${LF_SOAK_STALL:-30}" --trajectory "$traj" --samples "$out/samples.jsonl")
{
  date -u +%FT%TZ
  echo "mode=$mode machine=$(uname -m) ROS=$ROS_DISTRO pid=$pid"
  printf ' %q' "${args[@]}"; echo
  sha256sum "/proc/$pid/exe" scripts/libraryf_health.py scripts/libraryf_soak.sh
} > "$out/manifest.txt"
python3 scripts/libraryf_health.py "$pid" "${args[@]}" | tee "$out/health.json"
