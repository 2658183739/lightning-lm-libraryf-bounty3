#!/bin/bash
# Run after building from the repository root.
set -eo pipefail
source scripts/setup.bash
flags=build/lightning/src/CMakeFiles/lightning.libs.dir/flags.make
test -r "$flags"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/Makefile" <<'EOF'
include build/lightning/src/CMakeFiles/lightning.libs.dir/flags.make
check:
	$(CXX) $(CXX_DEFINES) $(CXX_INCLUDES) $(CXX_FLAGS) -std=c++17 -O1 -UNDEBUG -w scripts/test_wide_revisit.cc -Linstall/lightning/lib -llightning.libs -lglog -lpthread -o $(TEST)
EOF
make -s -f "$tmp/Makefile" TEST="$tmp/check"
"$tmp/check"
