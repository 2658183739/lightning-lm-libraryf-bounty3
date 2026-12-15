#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
for script in scripts/*.{bash,sh}; do bash -n "$script"; done
python3 -m compileall -q scripts
python3 scripts/test_libraryf_runtime.py
tmp=$(mktemp -d)
trap 'rm -f "$tmp/test"; rmdir "$tmp"' EXIT
g++ -std=c++17 -Wall -Wextra -Werror -I src -x c++ -o "$tmp/test" - <<'CPP'
#include "utils/preview_budget.h"
#include <cassert>
int main() {
    lightning::PreviewBudget b;
    assert(b.AllowScan(99, 0));
    for (int i = 1; i <= 10; ++i) assert(b.AllowScan(100, 0) == (i % 5 == 0));
    for (int i = 0; i < 4; ++i) assert(!b.AllowScan(0, 0));
    assert(b.limited);
    assert(b.AllowScan(0, 0) && !b.limited);
    assert(!b.AllowScan(0, 16 * 1024 * 1024));
    assert(b.peak_messages == 100 && b.peak_bytes == 16 * 1024 * 1024);
}
CPP
"$tmp/test"
echo "Preview budget test passed"
