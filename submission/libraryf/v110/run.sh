#!/usr/bin/env bash
# Keep the inherited v1.9 schema, with the v1.10 memory settings and new audits.
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
db=$(realpath -e -- "${1:?Pass libraryf_0.db3, a new work directory and optionally a staircase db3}")
work=$(realpath -m -- "${2:?Choose a new work directory}")
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
export LIBRARYF_V110=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export PYTHONPATH="$here/../v14/tools:$here/..:${PYTHONPATH:-}"
unset LIBRARYF_PLANAR_TRIAL LF_EXPERIMENT_REVISIT_XY
if [[ -n ${PR6_RUN:-} ]]; then
    ref=$(realpath -e -- "$PR6_RUN")
    export PR6_MAP="${PR6_MAP:-$ref/map/global.pcd}"
fi
bash "$here/../v19/run.sh" "$@"
if [[ -n ${PR6_MAP:-} ]]; then
    /usr/bin/python3 "$here/density.py" "$PR6_MAP" "$work/ref19/dense.pcd" "$work/density.json"
else
    /usr/bin/python3 "$here/density.py" "$work/ref19/uniform.pcd" "$work/ref19/dense.pcd" "$work/density.json"
fi
if [[ -n ${PR6_RUN:-} ]]; then
    /usr/bin/python3 "$here/support.py" "$db" "$ref" "$work/ref19" "$work/support.json"
fi
