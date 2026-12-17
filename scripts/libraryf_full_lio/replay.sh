#!/usr/bin/env bash
# Offline only. The optional --hour test creates one competing process on the selected CPU.
set -eo pipefail
if [[ ! ( $# == 5 || ( $# == 6 && $6 == --hour ) ||
          ( $# == 7 && ( $6 == --sessions || $6 == --observe ) && $7 =~ ^[1-9][0-9]{0,3}$ ) ) || ! $5 =~ ^[0-9]+$ ]]; then
  echo "Usage: bash replay.sh BUILT_REPO INPUT.db3 MAP_DIR NEW_OUTPUT_DIR CPU [--hour | --sessions N | --observe N]" >&2
  exit 2
fi
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(realpath -e -- "$1")
bag=$(realpath -e -- "$2")
map=$(realpath -e -- "$3")
out=$(realpath -m -- "$4")
cpu=$5
[[ -x "$repo/bin/run_loc_offline" && -r "$repo/scripts/setup.bash" && -f "$bag" && "$bag" == *.db3 && -s "$map/index.txt" && -s "$map/places.bin" && -s "$here/full-lio.yaml" ]] || {
 echo 'Check the built repository, SQLite bag, full-lio.yaml and map with global initialization index.' >&2; exit 2; }
[[ "$out" != "$map" && "$out" != "$map/"* && ! -e "$out" && ! -L "$out" ]] || { echo 'Use a new directory outside the original map.' >&2; exit 2; }
[[ -z "${!LF_EXPERIMENT_*}" ]] || { echo 'Start from a clean shell without LF_EXPERIMENT_* variables.' >&2; exit 2; }
taskset -c "$cpu" true
source "$repo/scripts/setup.bash"
source "$here/pilot.sh"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87
mkdir -- "$out"
cd "$out"
cp -- "$here/full-lio.yaml" test.yaml
mkdir map
# Dereference links so the node cannot write changes through to the input map.
cp -RL -- "$map/." map/
sha256sum test.yaml map/* "$repo/bin/run_loc_offline" > before.sha256
echo "Logging to $out/console.log"
rc=0
cmd=("$repo/bin/run_loc_offline" --global_init --config "$out/test.yaml" --map_path "$out/map" \
  --input_bag "$bag" --trajectory "$out/tum.txt")
export LF_REPEATS=1
unset LF_TRIM_BETWEEN_RUNS
if [[ $# == 7 ]]; then
  # A dedicated repeat executable, no modifications to the deployed node or the build tree.
  export LF_REPEATS="$7"
  if [[ $6 == --sessions ]]; then
    export LF_TRIM_BETWEEN_RUNS=1
  fi
  mkdir driver
  python3 "$here/session_build.py" "$repo" "$repo/build/lightning" "$out/driver"
  cmd[0]="$out/driver/repeat"
fi
if [[ $# == 6 ]]; then
  python3 "$here/hour.py" "$cpu" "$out" "${cmd[@]}" || rc=$?
else
  /usr/bin/time -v -o timing.txt taskset -c "$cpu" "${cmd[@]}" >console.log 2>&1 || rc=$?
fi
[[ ! -f console.log ]] || tail -n 1 console.log
echo "$rc" > exit.txt
(( rc == 0 )) || exit "$rc"
sha256sum -c before.sha256 > check.txt
python3 - "$bag" <<'PY'
from pathlib import Path
import math,os,re,sqlite3,sys,hashlib,json
n=int(os.environ['LF_REPEATS'])
if Path('driver').is_dir():
    stages=['before','finished','destroyed']
    if os.environ.get('LF_TRIM_BETWEEN_RUNS'):
        stages.append('trimmed')
    rows=Path('lifetime.tsv').read_text().splitlines()
    if [tuple(x.split('\t')[:2]) for x in rows]!=[(str(i),s) for i in range(1,n+1) for s in stages]:
        raise SystemExit('Incomplete session samples. Use glibc on Linux for --sessions.')
    paths=[Path(f'tum.txt{i}') for i in range(1,n+1)]
    hashes=[hashlib.sha256(p.read_bytes()).hexdigest() for p in paths]
    Path('sessions.sha256').write_text(''.join(f'{h}  {p}\n' for h,p in zip(hashes,paths)))
    if len(set(hashes))!=1:
        raise SystemExit('Different trajectories across sessions. See sessions.sha256')
    Path('tum.txt').write_bytes(paths[0].read_bytes())
    print(f'{n} complete, identical trajectories. RSS and allocator samples in lifetime.tsv.')
log=Path('console.log').read_text().splitlines()[-1]
times=[]
for line in Path('tum.txt').read_text().splitlines():
    row=list(map(float,line.split()))
    if len(row)!=8 or not all(map(math.isfinite,row)) or (times and times[-1]>=row[0]):
        raise SystemExit('Check trajectory values and timestamp order')
    times.append(row[0])
if not times or 'stopped' not in log or not re.search(r'errors 0\b',log):
    raise SystemExit('Review the offline localization log and trajectory')
# Query the actual SQLite rows, not the metadata or the node's own counters.
with sqlite3.connect(Path(sys.argv[1]).as_uri()+'?mode=ro',uri=True) as db:
    expected=[]
    for name,kind in [('/LIDAR/POINTS','PointCloud2'),('/IMU','Imu')]:
        expected.append(db.execute(
            'SELECT count(*) FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name=? AND t.type=?',
            (name,'sensor_msgs/msg/'+kind)).fetchone()[0])
expected=[i*n for i in expected]
counts=re.search(r'received (\d+)/(\d+)\b',log)
if counts is None or min(expected)<=0 or list(map(int,counts.groups()))!=expected:
    raise SystemExit(f'Input count mismatch: expected {expected}, see console.log')
Path('counts.txt').write_text(f'{expected[0]} {expected[1]} {len(times)}\n')
print(len(times),'finite poses in order. Input totals match. Review warnings and map agreement separately.')
if Path('result.json').is_file():
    info=json.loads(Path('result.json').read_text())
    if (info.get('contended') or 0)<3600:
        raise SystemExit('Insufficient CPU contention duration')
    peak=info['peak_kib']
else:
    peak=int(re.search(r'Maximum resident set size \(kbytes\):\s+(\d+)',Path('timing.txt').read_text())[1])
print(f'Peak RSS {peak/1024:.3f} MiB, TUM SHA256', hashlib.sha256(Path('tum.txt').read_bytes()).hexdigest())
if peak>430*1024:
    raise SystemExit('Peak RSS over 430 MiB')
PY
