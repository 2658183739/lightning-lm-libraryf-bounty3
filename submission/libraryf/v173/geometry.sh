#!/usr/bin/env bash
# Run after bench.sh library and library-live. The stock controls use v160/stock.sh.
set -eo pipefail
if [[ $# != 5 ]];then echo 'Usage: bash geometry.sh LIBRARY_DB FORMAL_ROOT STOCK_DEFAULT STOCK_SKIP2 FRESH_OUT' >&2;exit 2;fi
lib=$(realpath "$1");formal=$(realpath "$2");stock=$(realpath "$3");same=$(realpath "$4")
out=$(realpath -m "$5")
base=$(realpath "${V160_TOOLS:-$(dirname "$0")/../v160}")
test -d "$base/geo"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
sha=2d94aebf7d43c017c54a88d80d1420b68a8a0a9e542e912e8ef21fccfe9834a0
test "$(sha256sum "$lib" | cut -d' ' -f1)" == "$sha"
for p in "$stock" "$same";do
    test "$(cat "$p/revision")" = 9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf
    grep -q "^$sha " "$p/input.sha"
done
grep -Eq 'skip_lidar_num: +0([[:space:]]|$)' "$stock/run.yaml"
grep -Eq 'skip_lidar_num: +2([[:space:]]|$)' "$same/run.yaml"
mkdir "$out"
mkdir "$out/inputs"
ln -s "$formal/library/offline-4" "$out/inputs/Offline"
ln -s "$formal/library-live/online-4" "$out/inputs/Online"
ln -s "$same" "$out/inputs/StockSkip2"
(cd "$out/inputs"
ln -s "$stock" Stock
sha256sum {Stock,StockSkip2,Offline,Online}/map/{global.pcd,places.bin} >../geometry.sha256
python3 -B "$base/geo/geometry.py" "$lib" Stock ../geometry.json Offline Online StockSkip2
for run in Offline Online;do
    python3 -B "$base/geo/coverage.py" "$lib" "$run" "$base/geo/fixed-regions.json" "../$run-coverage.csv"
done
python3 -B "$base/geo/wider.py" "$lib" .. Offline Online
)
