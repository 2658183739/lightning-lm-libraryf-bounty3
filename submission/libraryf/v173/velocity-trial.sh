#!/usr/bin/env bash
# Historical experiment on v172 after run173 base. Never patch the candidate.
set -eo pipefail
T=$(cd -- "$(dirname -- "$0")" && pwd -P)
: "${OUT:?Set OUT}" "${BAG:?Set BAG}"
[[ "$OUT" == /* && -d "$OUT/formal/v172/panel" && "$BAG" == /* && -f "$BAG" ]]
cd -- "$OUT/src172"
[[ -f build/lightning/src/CMakeFiles/lightning.libs.dir/flags.make ]]
(cd "$T" && sha256sum --check --quiet tools.sha256)
sha256sum --check --quiet "$T/previous/runtime.sha256"
exec 9<"$OUT"
flock -n 9
D="$OUT/velocity-trial"
mkdir "$D"
source /opt/ros/humble/setup.bash
source scripts/setup.bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 OMP_WAIT_POLICY=PASSIVE
export ROS_LOCALHOST_ONLY=1 LF_MEASURE_POSE=1 PYTHONDONTWRITEBYTECODE=1
unset LF_SUBSET LF_TEST_OFFSET LF_AUDIT_SINCE LF_DEEP LF_COLD LF_PAST PYTHONOPTIMIZE
patch -s --batch --fuzz=0 -o "$D/mapping.cc" src/core/lio/laser_mapping.cc <"$T/velocity-experiment.patch"
python3 -B - "$D" "$T" <<'PY'
from pathlib import Path
import sys
d, t = map(Path, sys.argv[1:])
src = (t / 'panel_build.py').read_text()
marker = "(repo/'src'/mapping).read_text()"
assert src.count(marker) == 1
(d / 'build.py').write_text(src.replace(marker, f"Path({str(d/'mapping.cc')!r}).read_text()"))
PY
python3 -B "$D/build.py" "$D/lib"
LF_PANEL_DOMAIN=176 python3 -B "$T/panel.py" "$D/lib" "$OUT/official/check/kit" "$BAG" "$D/panel" 7,8,9,10,11,12,13
python3 -B "$T/score_velocity.py" "$OUT/formal/v172/panel" "$D/panel" "$D/velocity.csv"
sha256sum --check --quiet "$T/previous/runtime.sha256"
