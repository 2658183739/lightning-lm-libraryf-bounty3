#!/usr/bin/env bash
# Run only recorded data. Workstation runs all nine cases; AOS uses idle CPU 7/6.
set -eo pipefail
base=$(cd "$(dirname "$0")" && pwd)
action=${1:-help}
target=${2:-workstation}
if [[ $# -lt 3 || ! $action =~ ^(prepare|build|run)$ || ! $target =~ ^(workstation|aos)$ ]]; then
  echo 'bash replay.sh {prepare|build|run} {workstation|aos} WORK [BAG_FOLDER] [domain]' >&2
  exit 2
fi
work=$(realpath -m "$3")
if [[ $action == prepare ]]; then
  : "${M20_KIT:?Set M20_KIT to the official kit directory}"
  repo=$(git -C "$base" rev-parse --show-toplevel)
  mkdir "$work"
  cp -r "$M20_KIT" "$work/kit"
  git -C "$repo" archive --prefix=fixed/ HEAD | tar -xf - -C "$work"
  git -C "$repo" rev-parse HEAD > "$work/fixed/SOURCE_COMMIT"
  python3 -B "$base/prepare.py" "$work"
  echo 'Ready for build'
  exit 0
fi
if [[ $target == aos ]];then
  source /opt/ros/foxy/setup.bash
  cases=(offline-1 online-1 drop2-1 drop6-1)
  extra=(--aos)
  rounds=2
else
  source /opt/ros/humble/setup.bash
  cases=(offline-4 online-4 online-1 drop2-4 drop6-4 imu2-4 lidar2-4 imu6-4 lidar6-4)
  extra=()
  rounds=1
fi
if [[ $action == run ]];then
  [[ $# -ge 4 ]] || { echo "Missing field/ directory" >&2; exit 2; }
  bag=$(realpath "$4")
fi
cd "$work/fixed"
if [[ $action == build ]];then
  export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-1}
  export LF_NO_OPENCV=ON
  bash scripts/libraryf_deploy.sh --build
  exit 0
fi
domain=${5:-87}
[[ $domain =~ ^[0-9]{1,3}$ && $domain -le 101 ]] || exit 2
source scripts/setup.bash
test -f "$bag/field_0.db3"
test -f "$bag/metadata.yaml"
(cd "$bag"; sed 's|  field/|  |' "$work/kit/BAG.sha256" | sha256sum -c -)
if [[ $target == aos ]];then
  [[ $(uname -m) == aarch64 && ${AOS_STATIONARY_IDLE:-} == yes ]] || {
    echo 'AOS requires an idle stationary M20, a free domain and CPU 6/7. Set AOS_STATIONARY_IDLE=yes after checking.' >&2
    exit 2
  }
fi
out=$(mktemp -d "$work/replay-XXXXXXXX")
echo "$out"
for ((i=1;i<=rounds;i++));do
 for spec in "${cases[@]}";do
  d="$out/$i-$spec"
  python3 -B "$base/meter.py" python3 -B "$work/local-kit/run.py" --source "$work/fixed" --version v130 --bag "$bag" \
    --case "${spec%-*}" --cores "${spec#*-}" --domain "$domain" "${extra[@]}" --out "$d"
  python3 -B "$work/local-kit/windows.py" "$d" > "$d/windows.csv"
 done
done
echo "Results: $out"

