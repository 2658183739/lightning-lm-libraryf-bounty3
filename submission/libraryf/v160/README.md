# M20 LibraryF · v1.60.0-rc1 复现说明

[项目源码](../../../) · [完整报告及失败样例](REPORT.md) · [五项统计与扩展测试](results/runs.csv) · [主楼与上弯测量](geometry/geo.json)

本次申请复核第 6 楼提出的高度变化、单核积压及中断恢复。下表记录本地工作站结果。M20 户外和 LibraryF 是两份不同的录包。没有沿途真值，不能用首尾距离代表轨迹精度。

| 复核项 | 观测结果 | 证据 |
|---|---|---|
| LibraryF 主楼 | 上游默认采样与 RC1 相比，四角最大直角偏差 2.948° → 0.450°，长短边比 1.0574 → 1.0142 | [原始地图俯视](figures/01-library.png) |
| LibraryF 上弯 | 合并网格高度差 P90 从 89.57 降至 7.54 cm，两版各有 14/15 对可测。RC1 最差单对 14.15 cm | [同位置剖面](figures/02-bend.png) · [全部扫描对](figures/03-bend-pairs.png) |
| LibraryF 1× 在线 | 收到 11,098 帧点云和 213,167 条 IMU，在线离线 19 个地图文件中 12 个相同 | [逐帧对照](inspection/library-delta.json) |
| 户外完整输入 | 原始前端、独立重力里程计和回环后存图首尾 Δz 分别为 +5.592、+1.474、+0.536 m | [三路输出](figures/07-height.png) |
| 户外单核原速 | 接收 3,575 帧点云和 71,464 条 IMU，进程峰值 312.93 MiB，最长校正日志间隔 456.10 ms | [间隔与异常](results/cadence.csv) |
| 户外中断 | 改变中断位置后，满足持续 2 秒回到完整轨迹 1 m 内的窗口仍只有 16/132 | [窗口明细](results/recovery-windows.csv) |
| 单核离线循环 | 同进程 83 轮，约 3,612 秒。每轮重建会话，未覆盖连续行走 | [资源图](figures/05-hour.png) · [逐轮记录](results/hour-cycles.csv) |

![来自完整输入与固定中断清单的五张 M20 户外地图](figures/06-field.png)

## 1. 准备官方输入

从[赛道三公告](https://developer.deeprobotics.cn/community/t/3-15-000-libraryf/338)获取 LibraryF，从[原帖第 6 楼](https://developer.deeprobotics.cn/community/t/3-libraryf/390/6)获取户外复测材料及指南。保留原工具目录 `kit/` 和每份录包旁的 `metadata.yaml`。录包、第三方工具、完整日志和原生地图不在代码仓库内。以下路径按实际解压位置调整。

| 文件 | SHA-256 |
|---|---|
| `field_0.db3` | `c055ac9532bcfda4afc98306590d3d73b5f53c6c048ef8cf5fd7bdd3bdc2cd99` |
| `libraryf_0.db3` | `2d94aebf7d43c017c54a88d80d1420b68a8a0a9e542e912e8ef21fccfe9834a0` |

实测为 Intel Core Ultra 5 225H，WSL2 Ubuntu 22.04 x86-64，ROS 2 Humble，Fast DDS。使用系统 Python 3、PyYAML、NumPy、SciPy、Matplotlib、中文字体、colcon、rosbag2、PCL、TBB、Eigen、gflags 和 glog 等。使用可访问 CPU 0–5 的环境、空闲的 ROS 域和 Linux 本地文件系统，路径避免空格。单套 M20 建议另留 20 GB，图书馆与上游对照需要更多空间。每次回放写入新目录。

## 2. 构建和快速复核

打开未加载其他 Lightning-LM 版本的 Bash 终端。依赖预检未通过时，先按[安装脚本](../../../scripts/install_dep.sh)补齐所列依赖。下面的命令按顺序执行。

```bash
set -eo pipefail
git clone --branch v1.60.0-rc1 --single-branch https://github.com/2658183739/lightning-lm-libraryf-bounty3.git lf160
cd lf160
export SOURCE="$PWD" T="$PWD/submission/libraryf/v160"
export NEW="$HOME/lf160-outputs" M20_KIT="$HOME/m20-study/kit"
export FIELD_DB="$HOME/m20-study/field/field_0.db3"
export LIBRARY_DB="$HOME/data/libraryf/libraryf_0.db3"
export ROS_DISTRO=humble ROS_LOCALHOST_ONLY=1 M20_DOMAIN=87 OPENBLAS_NUM_THREADS=1
source /opt/ros/humble/setup.bash
export LF_NO_OPENCV=ON ROBOT_BUILD_CPUS=0,1,4,5 CMAKE_BUILD_PARALLEL_LEVEL=3
sha256sum -c --quiet "$T/runtime.sha256"
bash scripts/build_robot.sh --check
bash scripts/build_robot.sh
mkdir "$NEW"
bash "$T/replay.sh" check "$SOURCE" "$FIELD_DB" "$NEW/check"
bash "$T/replay.sh" smoke "$SOURCE" "$FIELD_DB" "$NEW/smoke"
python3 -B "$T/inspect_replay.py" "$NEW/smoke"
```

`check` 只检查文件，`smoke` 运行一次 `drop6-4`。本地公开脚本复跑时，保留 2,392 帧点云和 47,501 条 IMU，保存轨迹首尾距离 0.839569 m，高度差 +0.520383 m。`global.pcd` 和 `places.bin` 均与封存结果逐字节一致。不同机器和线程调度下需要另行检查数值及覆盖。

## 3. 工作站五项、原速与单传感器回放

```bash
bash "$T/replay.sh" workstation "$SOURCE" "$FIELD_DB" "$NEW/ws"
python3 -B "$T/inspect_replay.py" "$NEW/ws" --suite workstation | tee "$NEW/ws.csv"
bash "$T/replay.sh" library "$SOURCE" "$LIBRARY_DB" "$NEW/library"
python3 -B "$T/inspect_replay.py" "$NEW/library"
bash "$T/replay.sh" library-live "$SOURCE" "$LIBRARY_DB" "$NEW/live"
python3 -B "$T/inspect_replay.py" "$NEW/live"
# 可选的七项单核诊断
bash "$T/replay.sh" single "$SOURCE" "$FIELD_DB" "$NEW/single"
python3 -B "$T/inspect_replay.py" "$NEW/single" --suite single
```

- 按户外指南第 3 节依次执行 `offline-4`、`online-4`、`online-1`、`drop2-4`、`drop6-4`。在线按原速发布。丢包使用原清单离线剔除，不重写保留消息的时间戳。
- [适配程序](prepare.py)校验原文件和生成文件的 SHA-256，在新目录生成工具副本。`configs/390.yaml` 逐字节沿用，别名 `v155` 是运行器的配置索引。请结合 `kit/versions.json`、`lib.sha256`、`mapped.sha` 和 `run.yaml` 核对版本。户外沿用原播放器。LibraryF 另适配话题 ID、预读和数据量。
- 每次保留 `run.json`、`run.yaml`、`summary.json`、`cpu.csv`、`windows.csv`、地图及节点日志。检查器退出码 2 表示用例或记录不完整，1 表示运行异常，0 仅表示脚本检查通过。遇到异常先留存现场，独立新目录重测，不覆盖失败记录。

## 4. 同数据对照和重新绘图

以下运行[上游版本](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/tree/9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf)的原始代码。上游两次均关闭 UI 和逐关键帧优化，保留各自原生建图流程，第一遍使用上游默认采样，第二遍只把 `skip_lidar_num` 从 0 改为 2。后者的墙带与上弯覆盖不足，缺失的指标不计作零。对比只用于评估两套流程的表现。

```bash
git clone https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics.git "$NEW/upstream"
git -C "$NEW/upstream" checkout --detach 9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf
(cd "$NEW/upstream" && bash scripts/build.sh)
bash "$T/stock.sh" "$NEW/upstream" "$NEW/stock" "$LIBRARY_DB" 0
bash "$T/stock.sh" "$NEW/upstream" "$NEW/stockMatched" "$LIBRARY_DB" 2
source "$SOURCE/scripts/setup.bash"
ln -s "$NEW/library/offline-4" "$NEW/RC1"
ln -s "$NEW/live/online-4" "$NEW/Live"
python3 -B "$T/geo/geometry.py" "$LIBRARY_DB" "$NEW/stock" "$NEW/comparison.json" "$NEW/RC1" "$NEW/Live" "$NEW/stockMatched"
# 有需要时指定支持中文的字体文件，例如 export FIG_FONT=/path/to/font.ttc
python3 -B "$T/views.py" "$LIBRARY_DB" "$NEW/stock" "$NEW/RC1" "$NEW/comparison.json" "$NEW/plots"
python3 -B "$T/views.py" "$LIBRARY_DB" "$NEW/stock" "$NEW/Live" "$NEW/comparison.json" "$NEW/plots" --live
(cd "$NEW" && python3 -B "$T/charts.py" field)
```

在 `comparison.json` 各个 `runs` 中，`native.corner_max_deg` 为四角最大偏差，`native.max_angle_deviation_deg` 另含两组平行度，`native.longest_over_shortest_side` 为边长比。`height.pooled_p90_m` 为上弯共同网格高度差 P90，单位是米。只使用[固定区域和扫描对](geo/fixed-regions.json)。俯视图直接读取 `global.pcd`，剖面按各自保存的轨迹投影共同位置的原始点云。

从本次存档统计重绘附加试验图，可在新目录执行以下命令。它们读取的是随仓库提供的结果表，复现图形时不会重新运行 W3 或一小时试验。

```bash
(cd "$NEW" && python3 -B "$T/charts.py" shifts soak && python3 -B "$T/height_chart.py")
```

## 5. 申请 M20 AOS 协测

本节为待执行步骤。先按官方指南确认 Ubuntu 20.04、ROS 2 Foxy、原生 aarch64、CPU 7 运行应用、CPU 6 运行播放器。使用独立测试域，机器人保持静止。确认同一输入没有重复发布者，保留原有系统配置。使用设备本地目录重设第 2 节中的源码、工具、录包和输出路径，另开干净终端，在设备上重新编译。下列命令仅做离线数据与本机 ROS 回放，不发运动指令。

```bash
set -eo pipefail
cd "$SOURCE"
export ROS_DISTRO=foxy ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
source /opt/ros/foxy/setup.bash
export LF_NO_OPENCV=ON ROBOT_BUILD_CPUS=7 CMAKE_BUILD_PARALLEL_LEVEL=1
bash scripts/build_robot.sh --check
bash scripts/build_robot.sh
bash "$T/replay.sh" check-aos "$SOURCE" "$FIELD_DB" "$NEW/check-aos"
bash "$T/replay.sh" aos "$SOURCE" "$FIELD_DB" "$NEW/bench"
python3 -B "$T/inspect_replay.py" "$NEW/bench" --suite aos | tee "$NEW/bench.csv"
```

先保留 3 次 `online-1`、1 次 `offline-1` 和 1 次 `drop2-1` 的完整结果，核对输入计数、首次溢出、队列等待、IMU 时间异常、零匹配、闭环前后高度和回访约束，再由主办方安排未见路线测试。工作站回放无法代替这两项。
