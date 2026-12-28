# v1.74.0-rc1 本地候选

基于 [v1.73.0-rc1](../v173/README.md) 的提交 `4d2130c`。目标是减少长时间雷达缺测引起的高度误差，约束长回环引入的轨迹形变，并让使用地图的人能发现一部分高风险输出。未在 M20 或其他 ARM64 主机上完成实机验证。

## 改动的作用范围

1. 前端根据雷达累计缺测占比增加重力观测权重，最大 1.75 倍。IMU 缺测时减弱这项补偿。无缺测的正常路段保留原权重。
2. 长回环候选增加竞争变换、留出点双向覆盖、空间分布、内层残差比例和偏置检查。仅在接受长回环后，利用沿路程平滑的重力方向约束区间内部姿态，限制改动并保护端点。这一步只影响建图结果，无法修正已经发布的实时里程计。
3. [review_route.py](review_route.py) 读取一次建图的日志，在使用已导出的地图前发出复核提示。它不会中止写图或自主找回位置。

## M20 Pro 室外录包

下表取单核回放。每版丢包结果分别与本版完整输入比较，四条轨迹按原生时间戳取交集，最大配对差 0.2 ms。只计实际缺测区间内仍有共同输出的时刻，未插值，未做空间配准。旧版 → 新版，单位为米。

| 单传感器工况 | 原始前端峰值 | 配对数 | 存图轨迹峰值 | 配对数 |
|---|---:|---:|---:|---:|
| IMU 轻 | 1.048 → 1.048 | 175 | 1.857 → 0.719 | 106 |
| IMU 重 | 1.390 → 1.390 | 564 | 2.368 → 1.199 | 332 |
| 雷达轻 | 0.995 → 0.995 | 34 | 1.882 → 0.904 | 21 |
| 雷达重 | 1.978 → 1.471 | 70 | 4.559 → 1.370 | 54 |

完整输入的原始前端首尾高差仍约 0.98 m。轻、重雷达缺测时分别从 1.85、3.20 m 变为 0.84、0.48 m。重雷达缺测时前端水平峰值在缺测区间内从 0.265 m 升至 0.304 m。上述指标衡量回放一致性，不能替代真值误差。IMU 丢包时的在线偏差仍需改善。

七组录包回放保留原长回环，224 个注入偏移的候选均被拒绝。它们来自同一路线，无法代表陌生场地的误闭环率。改变缺测位置后仍出现严重错误，包括相对完整轨迹偏离约 150 m 且地图仍被导出的案例。使用此版本时请保留原始日志和上一份可靠地图。

## 复现入口

录包、标定、依赖和官方工具来源见 [v1.73 复现说明](../v173/REPRODUCE.md)。在干净的 Linux 源码根目录使用 LF 换行，按该说明设置 `M20_KIT`、`BAG`、`LIB`，另设全新输出目录 `OUT`。不要运行旧版的构建或归档命令。此处只进行本机录包回放。

```bash
set -eo pipefail
source /opt/ros/humble/setup.bash
export M20_KIT BAG LIB OUT
test -d "$M20_KIT" && test -s "$BAG" && test -s "$LIB" && test -n "$OUT" || exit 2
T="$PWD/submission/libraryf/v174"
R="$OUT/review"
python3 -B "$T/stage_replay.py" "$R"
export CMAKE_GENERATOR='Unix Makefiles' CMAKE_BUILD_TYPE=Release LF_NO_OPENCV=ON
export CMAKE_BUILD_PARALLEL_LEVEL=3
bash scripts/build.sh
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 LF_MEASURE_POSE=1 OPENBLAS_NUM_THREADS=1
export M20_TMP_ROOT="$OUT/scratch"
mkdir -p "$M20_TMP_ROOT"
c++ -std=c++17 -I src scripts/test_revisit_validation.cc -o "$OUT/check-revisit"
"$OUT/check-revisit"
bash scripts/test_wide_revisit.sh
bash "$R/bench.sh" check "$PWD" "$BAG" "$OUT/check"
python3 -B "$R/check_qualification.py"
```

以下四组逐个执行。先用 `taskset -pc $$` 确认允许的 CPU，再按机器调整核号。单核测试固定在一个逻辑核上。保留每组的 `qualification.json`、`review.csv` 和退出码。检查出现复核项时先阅读原因，不要把进程正常结束当成验收通过。

```bash
M20_DOMAIN=83 taskset -c 0-5 bash "$R/bench.sh" workstation "$PWD" "$BAG" "$OUT/workstation"
M20_DOMAIN=84 taskset -c 6 bash "$R/bench.sh" single "$PWD" "$BAG" "$OUT/single"
M20_DOMAIN=85 taskset -c 8-11 bash "$R/bench.sh" library "$PWD" "$LIB" "$OUT/library"
M20_DOMAIN=86 taskset -c 0-5 bash "$R/bench.sh" library-live "$PWD" "$LIB" "$OUT/library-live"
```

单次输出复核示例

```bash
python3 -B "$T/review_route.py" "$OUT/single/lidar6-1/details.gz"
```

返回 0 表示没有触发这两条提示，1 表示需要人工复核，2 表示日志不完整或无法解析。0 不能作为自动放行凭据。复核时重点看轨迹中段能否与静态参照重合、楼体是否重影、错误回环是否改变楼层。运行时清单见 [runtime.sha256](runtime.sha256)。
