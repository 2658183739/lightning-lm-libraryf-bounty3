#!/usr/bin/env bash
# Static recording replay only. The ROS domain must be reserved for this test.
set -eo pipefail
if [[ $# != 4 ]]; then
  echo "Usage: bash bench.sh check-aos|aos|check|workstation|single|library|library-live SOURCE RECORDING.db3 FRESH_OUT" >&2
  exit 2
fi
here=$(cd "$(dirname "$0")" && pwd)
mode=$1
case "$mode" in
  aos|check-aos)
    [[ "$(uname -m)" == aarch64 ]] || { echo "AOS needs a native aarch64 target" >&2;exit 3; }
    [[ "$ROS_DISTRO" == foxy ]] || { echo "Source the Foxy setup first" >&2;exit 3; }
    [[ -n "$M20_DOMAIN" && "$M20_DOMAIN" =~ ^[0-9]+$ ]] || { echo "Reserve an isolated M20_DOMAIN" >&2;exit 3; }
    ;;
  workstation|single|library|library-live|check) [[ "$ROS_DISTRO" == humble ]] || exit 3;;
  *) exit 2;;
esac
# The official adapter sets the mapping features. Discard inherited experiment overrides.
while IFS= read -r name; do
    if [[ "$name" == LF_EXPERIMENT_* ]];then unset "$name";fi
done < <(compgen -e)
export ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
dest=$(realpath -m "$4")
if [[ -e "$dest" ]];then echo "Pick a new output path" >&2;exit 2;fi
python3 -B "$here/qualification.py" host "$2" "$mode"
bash "$here/replay.sh" "$@"
python3 -B "$here/qualification.py" host "$2" "$mode" >"$dest/host.json"
if [[ "$mode" == check* ]];then exit 0;fi
suite=$mode
if [[ "$suite" == library* ]];then suite=any;fi
python3 -B "$here/inspect_replay.py" "$dest" --suite "$suite" >"$dest/review.csv" || { code=$?; [[ $code == 1 ]] || exit "$code"; }
python3 -B "$here/qualification.py" audit "$dest" "$suite" >"$dest/qualification.json"
