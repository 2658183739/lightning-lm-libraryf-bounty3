#!/usr/bin/env bash
# Rebuild from a clean tree before using this wrapper. Replay only. No device control.
set -eo pipefail
if [[ $# != 4 ]];then
 echo "Usage: bash replay.sh workstation|repeat4|repeat1|aos|library|library-live|single|smoke|check|check-aos SOURCE RECORDING.db3 FRESH_OUT" >&2
 exit 2
fi
here=$(cd "$(dirname "$0")" && pwd)
mode=$1
src=$(realpath -e "$2")
bag=$(realpath -e "$3")
dest=$(realpath -m "$4")
[[ "$dest" != *' '* && "$src" != *' '* && "$here" != *' '* ]] || { echo "Use Linux paths without spaces"; exit 2; }
[[ -f "$bag" && ! -e "$dest" ]] || { echo "Expected a .db3 file and a new output location"; exit 2; }
aos=()
kind=field
tree=runtime.sha256
revision=v1.73.0-rc1
official=$(realpath -e "${M20_KIT:?Set M20_KIT to the official kit directory}")
case "$mode" in
  workstation) cases=(offline-4 online-4 online-1 drop2-4 drop6-4);;
  smoke) cases=(drop6-4);;
  repeat4) cases=(online-4);;
  repeat1) cases=(online-1);;
  single) cases=(offline-1 imu2-1 lidar2-1 imu6-1 lidar6-1 drop2-1 drop6-1);;
  library-live) cases=(online-4); kind=library;;
  library) cases=(offline-4); kind=library;;
  aos|check-aos) cases=(online-1 repeat2/online-1 repeat3/online-1 offline-1 drop2-1); aos=(--aos)
      [[ "$(uname -m)" == aarch64 ]] || { echo "AOS replay requires native aarch64"; exit 3; }
      python3 -c 'import os; assert {6,7} <= os.sched_getaffinity(0), "CPU 6 and 7 must be available"' ;;
  check) cases=();;
  *) echo "Invalid mode" >&2;exit 2;;
esac
cd "$src"
sha256sum --check --quiet "$here/$tree"
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
source scripts/setup.bash
lib="$src/install/lightning/lib/liblightning.libs.so"
test -s "$lib"
export LD_LIBRARY_PATH="$(dirname "$lib"):${LD_LIBRARY_PATH:-}" ROS_LOCALHOST_ONLY=1
if ldd "$lib" | grep 'not found';then echo "Missing run-time dependencies"; exit 4;fi
python3 - "$kind" "$bag" "$dest" <<'PY'
import sys,pathlib,hashlib,shutil
kit,bag,dest=map(pathlib.Path,sys.argv[1:])
expected={'field': 'c055ac9532bcfda4afc98306590d3d73b5f53c6c048ef8cf5fd7bdd3bdc2cd99', 'library': '2d94aebf7d43c017c54a88d80d1420b68a8a0a9e542e912e8ef21fccfe9834a0'}[str(kit)]
h=hashlib.sha256()
with bag.open('rb') as f:
    for b in iter(lambda:f.read(4<<20),b''):h.update(b)
if h.hexdigest()!=expected:raise SystemExit('Wrong recording or damaged db3')
p=next(p for p in dest.parents if p.exists())
if shutil.disk_usage(p).free<8_000_000_000:raise SystemExit('Keep 8 GB free for temporary copies and outputs')
print('Input verified:',expected)
PY
mkdir -p "$(dirname "$dest")"
mkdir "$dest" "$dest/masks"
kit="$dest/kit"
python3 -B "$here/prepare.py" "$official" "$kit" "$kind" "$src"
if [[ "$mode" == check* ]];then echo "Preflight only. No replay started.";exit 0;fi
export M20_MASK_DIR="${M20_TMP_ROOT:-$dest/masks}"
mkdir -p "$M20_MASK_DIR"
sha256sum "$lib" > "$dest/lib.sha256"
cp "$here/$tree" "$dest/"
printf '%s local replay, mode %s\nConfig alias v155 is inherited from the baseline kit. See kit/versions.json for the source revision.\n' "$revision" "$mode" > "$dest/revision.txt"
for entry in "${cases[@]}";do
    spec=${entry##*/}
    out="$dest/$entry"
    mkdir -p "$(dirname "$out")"
    test ! -e "$out"
    observer=()
    if [[ $spec == online-* && "${LF_MEASURE_POSE:-0}" == 1 ]];then
        observer=(python3 -B "$here/watch_pose.py" sample "${M20_DOMAIN:-87}" "$kit/loopback.xml" "$out")
    fi
    "${observer[@]}" python3 -B "$here/measure.py" python3 -B "$kit/run.py" \
       --source "$src" --version v155 --bag "$bag" --case "${spec%-*}" --cores "${spec#*-}" \
       "${aos[@]}" --domain "${M20_DOMAIN:-87}" --out "$out"
    cmp <(cut -d' ' -f1 "$out/mapped.sha") <(cut -d' ' -f1 "$dest/lib.sha256")
    cp "$dest/revision.txt" "$dest/$tree" "$out/"
    python3 -B "$kit/windows.py" "$out" > "$out/windows.csv"
    if [[ $spec == online-* ]];then
       mkdir "$out/map"
       ln "$out"/data/map/{places.bin,global.pcd,keyframe_heights.csv,sensor_counts.csv} "$out/map/"
    fi
    ln "$out/map/places.bin" "$out/"
    gzip -c "$out"/log/*/details.* > "$out/details.gz"
    sha256sum "$out"/map/{places.bin,global.pcd} > "$out/output.sha"
    if (( ${#observer[@]} ));then python3 -B "$here/watch_pose.py" report "$out";fi
    echo "$spec complete"
done
