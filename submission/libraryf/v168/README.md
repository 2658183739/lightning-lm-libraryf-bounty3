# v1.68.0-rc1 复现说明

正式候选标识为 `v1.68.0-rc1`。使用这个标签的完整目录或同名源码包，避免从旧版本单独复制二进制或配置。[结果和失败记录](REPORT.md) · [基线](baseline.csv) · [本次测试](results.csv) · [工作站复测](replays.csv) · [点云一致性](maps.csv)

## 1. 输入和对照

| 录包 | 取得方式 | SHA-256 |
|---|---|---|
| M20 Pro 室外闭环 `field_0.db3`，约 357 秒 | [原帖第 6 楼的复测材料与测试工具](https://developer.deeprobotics.cn/community/t/3-libraryf/390/6) | `c055ac9532bcfda4afc98306590d3d73b5f53c6c048ef8cf5fd7bdd3bdc2cd99` |
| 图书馆 `libraryf_0.db3` | [LibraryF 赛道公告](https://developer.deeprobotics.cn/community/t/3-15-000-libraryf/338) | `2d94aebf7d43c017c54a88d80d1420b68a8a0a9e542e912e8ef21fccfe9834a0` |

每份录包旁保留原 metadata.yaml。源码包不附录包和外部测试工具。保留官方原始 kit 目录，脚本按摘要校验并在结果目录创建副本。输入 SHA-256 不符会在回放前中止。

本版继续使用 kit 的 `390.yaml` 标定。适配器内部的 `v155` 是旧版工具配置键。实际版本以 `revision.txt`、`kit/versions.json`、运行时源码清单和进程实际加载的库摘要为准。[prepare.py](prepare.py) 列出了所有适配，包括掩码临时路径、索引读取、版本选择和 LibraryF 的独立话题适配。工作站按官方方法安排五项，本地扩展单核、图书馆和故障注入测试。所有筛查阈值均为本项目自检。未取得主办方验收结果。

## 2. 工作站编译与检查

在 Linux 文件系统中使用无空格的绝对路径。从仓库根目录的干净终端开始。测试环境为 x86-64 Ubuntu 22.04、ROS 2 Humble、GCC、PCL、Eigen、CMake、colcon、Fast DDS 与 Python 3。系统依赖见仓库 scripts 目录。运行完整工作站套件需可用 CPU 0 至 5，临时输出位置至少保留 8 GB 空间。使用空闲本地 ROS 域。所有输出目录都要新建。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 M20_DOMAIN=83 LF_NO_OPENCV=ON CMAKE_BUILD_PARALLEL_LEVEL=3
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export M20_KIT="$HOME/m20-study/kit"
FIELD="$HOME/m20-study/field/field_0.db3"
LIB="$HOME/data/libraryf/libraryf_0.db3"
S="$PWD"
T="$S/submission/libraryf/v168"
OUT="$HOME/lf168-review"
mkdir "$OUT"
sha256sum -c --quiet "$T/runtime.sha256" && bash scripts/build.sh
source scripts/setup.bash
bash "$T/bench.sh" check "$S" "$FIELD" "$OUT/check"
python3 -B "$T/deploy.py" check "$OUT/check"
python3 -B "$T/check_qualification.py"
g++ -std=c++17 -O2 -UNDEBUG -Isrc -Ithirdparty -I/usr/include/eigen3 scripts/test_place165.cc -o "$OUT/test_place"
"$OUT/test_place"
```

`deploy.py` 校验源码、主机与四个建图和定位程序的架构、依赖及实际解析到的运行库，并以 Python 3.8 语法解析测试脚本。此检查不能替代在 Foxy 上实际构建运行。

压缩包只包括本次复现所需的工程、脚本和记录，历史说明内的其他版本文件保留在本地 Git 仓库。

## 3. 先查失败场景，再扩大测试

仅限工作站。保留 colcon 构建目录，临时编译隔离的测试库，不替换 install 内的库。选择空闲 CPU 列表和相应数量的独立 ROS 域。下例需要 CPU 6 和 7，可按机器调整。读包器逐条核对时间戳，只跳过 [masks.json.gz](masks.json.gz) 中指定的记录，不写衍生录包。每个用例结束只保留压缩轨迹和输入、掩码、库摘要。未指定用例时一次跑完 74 组。

```bash
export OMP_NUM_THREADS=1 OMP_WAIT_POLICY=PASSIVE LF_PANEL_DOMAIN=155
python3 -B "$T/panel_build.py" "$OUT/instrument"
python3 -B "$T/panel.py" "$OUT/instrument" "$OUT/check/kit" "$FIELD" "$OUT/gate" 6,7 \
  clean closed_z4 fresh_z7 blind_z5 blind_z2 past327 deep350 deep353
python3 -B "$T/score.py" "$OUT/gate" "$OUT/gate.csv" --partial
# 核对反例与原有优势后，再跑以下两步
python3 -B "$T/panel.py" "$OUT/instrument" "$OUT/check/kit" "$FIELD" "$OUT/panel" 6,7
python3 -B "$T/score.py" "$OUT/panel" "$OUT/results.csv"
unset OMP_NUM_THREADS OMP_WAIT_POLICY
```

`baseline.csv` 是 v1.67.0-exp1 的 72 组记录，其中失锁注入使用该版源码补测。两组半频为新增项。固定参照 [v163-clean.csv.gz](v163-clean.csv.gz) 仅含时间和三维位置。每组同时给出对固定轨迹和对本版干净轨迹的偏差。以时间戳插值，不做事后刚体对齐，不在超过 1 秒的间隙内插值。均值按可对齐的前端样本计算，汇总时每组等权。旧报告按时间积分的数字不直接混用。采样不等间隔，重复录包不能代表独立路线。

## 4. 使用正式二进制回放

按顺序逐条执行。结果为 review 时，先核验有效的资格报告再执行下一条命令。使用不同域时执行前重设 M20_DOMAIN。每组使用独立输出，建议保留压缩日志、输入输出摘要和汇总，核验地图后按需保留点云。临时 DB 默认放在当前结果目录的 masks 下。如指定 M20_TMP_ROOT，确保该处有足够可用空间，避免同时生成多个丢包录包。

```bash
bash "$T/bench.sh" workstation "$S" "$FIELD" "$OUT/workstation"
M20_DOMAIN=84 bash "$T/bench.sh" single "$S" "$FIELD" "$OUT/single"
M20_DOMAIN=85 bash "$T/bench.sh" library "$S" "$LIB" "$OUT/library"
g++ -std=c++17 -O2 "$T/cloud.cc" -o "$OUT/cloud" \
  -I"$(find /usr/include -maxdepth 1 -name 'pcl-*' -print -quit)" -I/usr/include/eigen3 -lpcl_io -lpcl_common
python3 -B "$T/maps.py" "$OUT/cloud" "$OUT/workstation" "$OUT/single" > "$OUT/maps.csv"
python3 -B "$T/maps.py" "$OUT/cloud" "$OUT/library" > "$OUT/library-map.csv"
python3 -B "$T/tables.py" "$OUT" "$OUT/panel" "$OUT/tables"
```

- `workstation` 跑四核离线、四核在线、单核在线、四核 drop2 和 drop6。单核扩展使用 offline、imu2、lidar2、imu6、lidar6、drop2、drop6。图书馆使用独立的四核完整离线录包。它没有室外录包的闭环前提。
- 查看每次的 `qualification.json`。若返回 1 且报告中有 `status=review`，逐行检查 flags 以及完整输入地图是否相同。若无有效报告，必须排查脚本或进程错误，不能按成功计。返回 0 仅代表该次自检完成。报告的原始高度取前端首末 z 之差，保存端距离取存图姿态的首尾三维距离。CPU 采样、日志输出间隔和播放器迟到量各自独立。
- `maps.py` 核对分块、点数、索引和全局点云指纹，再以同录包 offline-4 的点云为参照，在原坐标系下用 25 cm、50 cm 三维体素计算交并比。单组 LibraryF 只能检查自身结构，不能从自比得到精度结论。

## 5. 原生 ARM64 待验证

仅在已授权、静止的 M20 上进行无运动指令的隔离回放。先确认 Ubuntu 20.04、ROS 2 Foxy、aarch64 和可用 CPU 6、7。使用设备本地源码单独编译，重设上面的 S、T、M20_KIT、FIELD、OUT。使用新的空输出目录，确保 ROS 域无其他发布者。播放器使用 CPU 6，应用使用 CPU 7。

```bash
source /opt/ros/foxy/setup.bash
export ROS_LOCALHOST_ONLY=1 M20_DOMAIN=87 LF_NO_OPENCV=ON CMAKE_BUILD_PARALLEL_LEVEL=2
sha256sum -c --quiet "$T/runtime.sha256" && bash scripts/build.sh
source scripts/setup.bash
bash "$T/bench.sh" check-aos "$S" "$FIELD" "$OUT/check-aos" &&
python3 -B "$T/deploy.py" check-aos "$OUT/check-aos" &&
bash "$T/bench.sh" aos "$S" "$FIELD" "$OUT/aos"
```

设备套件包括三次单核在线、一次单核离线和一次单核 drop2。记录主机信息、实收计数、CPU、内存、输出间隔和地图摘要。当前本地仅验证了在 x86 上会拒绝 AOS 模式。
