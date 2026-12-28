#!/usr/bin/env bash
# Build against the flags of this checkout, with assertions enabled.
set -eo pipefail
[[ $# = 1 ]] || { echo 'Usage: bash test_overlay.sh NEW_EXE' >&2; exit 2; }
export SOURCE="$(cd -- "$(dirname -- "$0")" && pwd -P)"
export EXE="$(realpath -m "$1")"
[ ! -e "$EXE" ] || exit 2
cd build/lightning/src
make -f - <<'MAKE'
include CMakeFiles/lightning.libs.dir/flags.make
all:
	@/usr/bin/c++ $(CXX_DEFINES) $(CXX_INCLUDES) $(CXX_FLAGS) -Wno-unused-parameter -O1 -g0 -UNDEBUG "$(SOURCE)/test_overlay.cc" -o "$(EXE)" -lglog -ltbb -pthread
MAKE
"$EXE"
