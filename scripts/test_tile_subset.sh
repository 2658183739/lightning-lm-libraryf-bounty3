#!/bin/bash
set -eo pipefail
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
flags=build/lightning/src/CMakeFiles/lightning.libs.dir/flags.make
includes=$(sed -n 's/^CXX_INCLUDES = //p' "$flags")
c++ -std=c++17 -O1 -UNDEBUG $includes -Isrc scripts/test_tile_subset.cc -Lbuild/lightning/src -llightning.libs $(pkg-config --libs pcl_filters) -o "$tmp/check"
LD_LIBRARY_PATH="$PWD/build/lightning/src:$LD_LIBRARY_PATH" "$tmp/check"
echo "tile subset checks passed"
