#!/bin/bash
set -eo pipefail
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
c++ -std=c++17 -O1 -UNDEBUG -Isrc scripts/test_pcd_stream.cc $(pkg-config --cflags --libs pcl_io) -o "$tmp/check"
"$tmp/check" "$tmp/cloud.pcd"
