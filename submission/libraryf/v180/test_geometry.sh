#!/bin/bash
# Run from repo root after building with Unix Makefiles.
set -eo pipefail
source scripts/setup.bash
here=$(cd "$(dirname "$0")" && pwd)
test -r build/lightning/src/CMakeFiles/lightning.libs.dir/flags.make
tmp=$(mktemp -d)
trap 'rm -f "$tmp/check" "$tmp/Makefile"; rmdir "$tmp"' EXIT
cat > "$tmp/Makefile" <<'EOF'
include build/lightning/src/CMakeFiles/lightning.libs.dir/flags.make
check:
	$(CXX) $(CXX_DEFINES) -I"$(HERE)/../../../src" $(CXX_INCLUDES) $(CXX_FLAGS) -std=c++17 -O1 -UNDEBUG -ffunction-sections -fdata-sections -Wl,--gc-sections "$(HERE)/test_geometry.cc" -lglog -lpthread -llz4 -lfmt -o "$(TEST)"
EOF
make -s -f "$tmp/Makefile" TEST="$tmp/check" HERE="$here"
"$tmp/check"
echo "Bounded search and pitch checks passed"
