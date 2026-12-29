#!/bin/bash
set -eu
here=$(cd "$(dirname "$0")" && pwd)
bin=$(mktemp)
trap 'rm -f -- "$bin"' EXIT
"${CXX:-c++}" -std=c++17 -Wall -Wextra -Werror -O2 -UNDEBUG -I"$here/../../../src" "$here/test_seal.cc" -o "$bin"
"$bin"
echo "RecoverySeal cases passed"
