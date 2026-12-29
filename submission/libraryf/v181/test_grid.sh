#!/bin/bash
# Run inside a Unix Makefiles build tree's source root with both git refs.
set -eo pipefail
source scripts/setup.bash
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
tmp=$(mktemp -d)
trap 'rm -f "$tmp/base" "$tmp/shard" "$tmp/baseline.h" "$tmp/Makefile"; rmdir "$tmp"' EXIT
git -C "$repo" show v1.80.0-rc1:src/core/ivox3d/ivox3d.h >"$tmp/baseline.h"
cat > "$tmp/Makefile" <<'EOF'
include build/lightning/src/CMakeFiles/lightning.libs.dir/flags.make
check:
	$(CXX) $(CXX_DEFINES) -I"$(DIR)" -I"$(HERE)/../../../src" -I"$(HERE)/../../../src/core/ivox3d" $(CXX_INCLUDES) $(CXX_FLAGS) -std=c++17 -O2 -UNDEBUG $(EXTRA) -ffunction-sections -fdata-sections -Wl,--gc-sections "$(HERE)/test_grid.cc" -lglog -lpthread -llz4 -lfmt -o "$(TEST)"
EOF
make -s -f "$tmp/Makefile" DIR="$tmp" TEST="$tmp/base" HERE="$here" EXTRA=-DBASELINE
make -s -f "$tmp/Makefile" DIR="$tmp" TEST="$tmp/shard" HERE="$here"
echo "iteration,index,digest,peak_frame,cpu_p99_ms,cpu_max_ms,wall_max_ms"
for i in 1 2 3 4 5; do
  seq="base shard"
  if ((i % 2 == 0)); then seq="shard base"; fi
  for idx in $seq; do
    row=$(taskset -c "${CORE:-6}" "$tmp/$idx")
    digest=${digest:-${row%%,*}}
    test "${row%%,*}" = "$digest"
    echo "$i,$idx,$row"
  done
done
