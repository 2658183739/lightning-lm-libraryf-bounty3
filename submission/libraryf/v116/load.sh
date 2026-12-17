#!/usr/bin/env bash
# Isolated workstation only. Start and reap only our own busy workers.
set -eo pipefail
if [[ $# != 4 || ! $4 =~ ^(0|6|10)$ ]]; then
  echo 'usage: bash load.sh OFFICE_BAG NEW_DIRECTORY UNUSED_DOMAIN 0|6|10' >&2
  exit 1
fi
here=$(realpath "$(dirname "$0")")
export LIBRARYF_APP_CPUS=${LIBRARYF_APP_CPUS:-1,2,3,4}
: "${LIBRARYF_REFERENCE_MAP:?set the absolute path of the shared map directory}"
taskset -c "$LIBRARYF_APP_CPUS" true
workers=()
cleanup() {
  local p
  for p in "${workers[@]}"; do kill "$p" 2>/dev/null || true; done
  for p in "${workers[@]}"; do wait "$p" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for ((i=0; i<$4; ++i)); do
  taskset -c "$LIBRARYF_APP_CPUS" python3 -c 'while True: pass' &
  workers+=("$!")
done
timeout 200 bash "$here/match-replay.sh" "$1" "$2" 10 "$3" 2
