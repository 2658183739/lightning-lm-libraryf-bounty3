#!/bin/bash
# Re-run the untouched upstream offline binary. Keep native sensor parameters.
set -eo pipefail
source /opt/ros/humble/setup.bash
src=$(realpath "$1")
out=$(realpath -m "$2")
DB=$(realpath "$3")
skip=${4:-2}
[[ "$skip" == 2 || "$skip" == 0 ]]
cd "$src"
test "$(git rev-parse HEAD)" = 9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf
git diff --exit-code --ignore-space-at-eol HEAD -- src config CMakeLists.txt cmake
source scripts/setup.bash
mkdir "$out"
git rev-parse HEAD > "$out/revision"
git show HEAD:config/m20_pro.yaml |sed "s/with_ui: true/with_ui: false/;s/optimize_on_every_keyframe: true/optimize_on_every_keyframe: false/;s/skip_lidar_num: 0/skip_lidar_num: $skip/" > "$out/run.yaml"
grep -q "skip_lidar_num: $skip" "$out/run.yaml"
exe=$src/install/lightning/lib/lightning/run_slam_offline
cd "$out"
export OMP_NUM_THREADS=2 ROS_DOMAIN_ID=82 ROS_LOCALHOST_ONLY=1
ldd "$exe" > linked.txt
sha256sum "$exe" "$src/install/lightning/lib/liblightning.libs.so" "$DB" > input.sha
date -Iseconds > wall.txt
taskset -c 2,3,4,5 "$exe" --config "$out/run.yaml" --input_bag "$DB" --map_path "$out/map/" > console.txt 2>&1
date -Iseconds >> wall.txt
sha256sum map/global.pcd map/places.bin > output.sha
gzip -c log/*/details.* >details.gz
