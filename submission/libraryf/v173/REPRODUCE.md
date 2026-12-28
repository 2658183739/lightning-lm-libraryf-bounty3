# v1.73.0-rc1 本地复现说明

本说明以 `v1.73.0-rc1` 为候选，`v1.72.0-rc1` 为对照。从断流恢复、原始前端高度和错误写图的失败样本开始，确认改善后再扩展。下文是复测步骤，实际完成项和未解决的反例以[当前记录](README.md)及逐项证据为准。人工注入、观测构建、按主办方方法进行的本地回放和机载实测分开报告。

## 1. 确认版本、录包和环境

在 Linux 下使用固定标签，保留 LF 换行和执行权限。直接解压该标签的源码包也可复现。

```bash
git -c core.autocrlf=false clone --depth 1 --branch v1.73.0-rc1 https://github.com/2658183739/lightning-lm-libraryf-bounty3.git
cd lightning-lm-libraryf-bounty3
git rev-parse HEAD
git status --short
```

各清单核验的范围如下。

| 文件 | 核验对象 |
|---|---|
| `REPRODUCE.sha256` | 复现附件中的报告、工具和证据，须在附件目录校验 |
| `tools.sha256`、`geometry-tools.sha256` | 主流程工具及固定输入、另列的几何工具。前一项在附件目录校验，后一项在源码根目录校验 |
| `runtime.sha256` | 候选 291 个构建输入，清单自身 SHA-256 为 `7b5822094eb77e5ba6c4c3a0dca78959f006af42c72aae6b2c80911714f36814` |
| `previous/runtime.sha256` | 基线 291 个构建输入，清单自身 SHA-256 为 `c9e79c6ee1b436cb73989caba4cdedefbcc54357c94e74bcad0a6e67e388117d` |

基线提交为 `483a6b0f56aafac034f8e825eaf3aa3d8351c8d5`。如需核对旧版归档，旧版 `REPRODUCE.sha256` 自身的 SHA-256 应为 `a526b5d9ddd512870314125f320e03b796d5b8e40cccdf2207a2fccaf67cd653`。`previous/` 另存 `ivox3d.h`、`laser_mapping.cc`、`relock.cc` 的旧版内容，其他构建输入从候选取用。重建基线只需本版完整包。

| 录包 | 用途和来源 | DB3 的 SHA-256 |
|---|---|---|
| `field_0.db3` | M20 Pro 室外闭环，[复测材料与官方工具](https://developer.deeprobotics.cn/community/t/3-libraryf/390/6) | `c055ac9532bcfda4afc98306590d3d73b5f53c6c048ef8cf5fd7bdd3bdc2cd99` |
| `libraryf_0.db3` | 图书馆室内，[LibraryF 公告](https://developer.deeprobotics.cn/community/t/3-15-000-libraryf/338) | `2d94aebf7d43c017c54a88d80d1420b68a8a0a9e542e912e8ef21fccfe9834a0` |
| `m20-front-stairs_0.db3` | M20 前楼梯，仅用于第 5 节补充回归 | `5813fba9d350becf6a6bce33c2b1b4f01f2f6cbaf0dcea705af773c52f0fa0ad` |

每份录包保留各自相邻的 `metadata.yaml`。`M20_KIT` 指向原版官方工具目录。`prepare.py` 核验后仅在输出目录适配工具副本，沿用 `390.yaml` 标定和配置别名 `v155`。复核版本时核对 `revision.txt`、`kit/versions.json`、运行时清单、实际加载库 `mapped.sha` 与 `lib.sha256`，不要按配置别名推断版本。

本地环境为 x86-64 Ubuntu 22.04、ROS 2 Humble、Bash、GCC、GNU Make、CMake、colcon、PCL、Eigen、Fast DDS、Git、unzip、python3-matplotlib、NumPy、SciPy 和 ROS 2 Python 消息包。依赖见 `scripts/install_dep.sh`。准备支持软硬链接和 `flock` 的 Linux 文件系统及 CPU 0–13。每次正式回放预检要求至少 8 GB 可用空间，另需为两份构建和生成的地图预留空间。

在全新 Bash 中进入未构建的源码根目录，不加载其他工程或 `LF_EXPERIMENT_*`。所有路径使用无空白的绝对路径。`T` 也可指向独立的完整附件目录。`OUT` 取源码和附件目录以外的新路径，父目录须存在。所有 `run173` 阶段都需要 `M20_KIT`、`BAG` 和 `LIB`。

```bash
S=$(pwd -P)
T="$S/submission/libraryf/v173"
export M20_KIT="$HOME/m20-study/kit"
export BAG="$HOME/m20-study/field/field_0.db3"
export LIB="$HOME/data/libraryf/libraryf_0.db3"
export OUT="$HOME/lf173-review"
export CMAKE_BUILD_PARALLEL_LEVEL=3
A="$OUT/formal"
Q="$OUT/official"
run173() { (cd "$S" && bash "$T/run173.sh" "$1"); }
(cd "$T" && sha256sum --check --quiet REPRODUCE.sha256 &&
 sha256sum --check --quiet tools.sha256) &&
sha256sum --check --quiet "$T/runtime.sha256" &&
run173 build && run173 check
```

`build` 拒绝已有 `build`、`build-pangolin`、`install`、`.deps` 或 `thirdparty/Pangolin-0.9.3` 的源码目录。它在原目录构建候选，再用 `previous.py` 在 `$OUT/src172` 复原、逐文件核验并构建基线。`check` 预检官方工具、室外录包和部署配置，执行资格判定器的合成自检。查看 `$Q/deploy.json`。后文复用同一组变量和函数。

每个阶段独占 `OUT`，正常结束后写 `$OUT/<阶段>.done`。标记仅表示阶段结束。中断后先保留日志并定位失败，不改动标记，不混入其他批次的库、配置或输出。避免同一 ROS 域有其他发布器。

## 2. 先核对失败场景

```bash
run173 micro && run173 gate && run173 returns &&
python3 -B "$T/compare173.py" "$A" --gate
```

- `micro` 执行 `test_overlay.sh` 和 `check_kernels.py` 的局部测试。`gate`、`returns` 使用 CPU 6–13。`gate` 分别构建两版 `natural` 与 `fault` 观测库。`$A/freeze.sha256` 锁定本轮可执行文件、观测库及相关源码和配置，含本机路径，仅供该批次校验。
- 每版先跑 14 组基础场景，逐项检查 `$A/{v172,v173}/gate.csv`、`$A/gate-pairs.csv` 和 `$A/shape-gate.csv`。另有 40 对写图检查，明细 `$A/gate.csv` 有 80 行数据，汇总见 `gate-summary.csv`。`returns` 另查 16 对返回场景，见 `returns-gate.csv`。
- 成对核对输入顺序、掩码、配置和条数。区分自然断流与人工位姿扰动，注意扰动可能晚于首帧恢复。逐项查覆盖、确认、确认前写图、恢复用时、拒绝导出、原始首末高差和内部形变。若偏差下降伴随轨迹缩短或拒绝导出，单独报告，不能记为零误差。
- `masks.json.gz` 固定输入掩码。`self_*` 以各版无丢包前端为参照，`fixed_*` 以共同历史轨迹 `v163-clean.csv.gz` 为参照。写图审计对两版统一采用候选完整输入的参考。以上均为估计轨迹，不能据此证明绝对定位精度。

确认目标反例确有改善、关键对照没有不可接受的退步，再继续。检查脚本不会替代这项判断。

## 3. 扩展回放、交叉检查和资源对照

```bash
run173 base && run173 all && run173 validation &&
python3 -B "$T/compare173.py" "$A" --save &&
python3 -B "$T/write_references.py" "$A" > "$A/write-references.csv" &&
python3 -B "$T/reference_peaks.py" "$A" "$A/references"
```

`base` 用 CPU 7–13，经硬链接复用 14 组，再跑 60 组，每版共 74 组。另做断流 8 对、网格断流 16 对、网格 8 对、单传感器丢包 4 对。查看 `$A/{v172,v173}/results.csv`、`panel-pairs.csv`、`outage.csv`、`grid-outage.csv`、`grid.csv`、`split.csv`。`all` 与 `validation` 用 CPU 0–7、12–13，分别审计 250 对和 80 对。查看 `writes.csv`、`validation.csv`、`coverage.csv`、`return-pairs.csv` 及存在差异时生成的 `*-changes.csv`。部分场景在多张表复用，不合并分母。

对同一批写图调用，交叉核对无丢包原始前端和存图参考。`$A/references/clean.csv` 给出两条参考的差异。候选写图位置相对存图参考超过 3 m 时，`peaks.csv` 才列出相同时刻的前端差异。`GapWrite` 在调用 `MapIncremental()` 前记录，无法据此确认实际插入点数。普通日志的首条记录只给出首次调用时刻的上界，轨迹时间也不能作为计算耗时。

### 3.1 复查历史反例

对固定的 `sample_joint680/loss130` 检查两传感器同时中断 6.8 秒后的姿态与位置。首帧对齐仅用于离线诊断，时间匹配容差为 5 ms。加速度方向还会受到运动影响。用本次候选原始观测日志生成下表。

```bash
(
  set -eo pipefail
  source /opt/ros/humble/setup.bash
  python3 -B "$T/loss130.py" "$A/v173" > "$A/loss130.csv"
  for f in validation writes; do
    python3 -B "$T/accel_check.py" "$A/v173" "$BAG" "$A/$f.csv" > "$A/accel-$f.csv"
  done
)
```

以下三项有固定的历史假设，不纳入必跑链。

- `plot_gap.py` 要求该例存在写图记录且已导出，并使用旧案例的标题和坐标范围。先查上述三表，只有数据和标题仍匹配时才用 `FIG_FONT=/path/to/font.ttc python3 -B "$T/plot_gap.py" "$A"`。若本轮阻止写图或拒绝导出，直接报告该结果。
- `run173 capture` 沿用 `n3`、`n5`、`fresh_z2`、`post_z8`、`jitter_y6` 和 `clean`。`events173.py` 对比两版完整轨迹和变化事件，`height173.py` 要求两版完整轨迹相同、五例各有一次目标事件、时间戳和事件前的位置前缀相同。只有条件成立才执行固定样本连续捕获，查 `$OUT/capture/{check,events,height,drift}.csv`。事件集合改变时应重新定义对照，不能拿上一轮的表代替。
- `bash "$T/velocity-trial.sh"` 是历史速度修正消融。它在 `base` 后使用 `$OUT/src172` 和独立观测库，依赖 GNU patch，结果写入 `$OUT/velocity-trial/velocity.csv`。不要将其当作本版候选或混入正式回放。

### 3.2 并发与单核资源对照

在机器空闲时单独执行，`/dev/shm` 需容纳三路临时回放。设 A 为 v172、B 为 v173，先按 ABBA 顺序并发，再交换输入库按 BAAB 顺序并发，最后单核串行执行 ABBA。

```bash
run173 abba && run173 baab && run173 serial &&
python3 -B "$T/paired_resources.py" --mode parallel --out "$OUT/parallel-stats" "$OUT/abba" "$OUT/baab" &&
python3 -B "$T/paired_resources.py" --mode serial --out "$OUT/serial-stats" "$OUT/serial"
```

`bench173.py` 固定使用候选的 `run_slam_offline` 和同目录 `test.py`，交替加载两版独立构建的 `natural` 观测库，检查进程实际映射的库与 CPU 绑定。两轮并发分别在 CPU 7、9、11 上执行 drop6、imu6、clean，单核用 CPU 7，域均从 196 起。`$OUT/{abba,baab,serial}/` 下的 `inputs.csv` 记录版本绑定，`runs.csv` 按场景和轮次排列，可用 `run`、`start_ns` 和 `end_ns` 复核执行顺序，`summary.csv` 提供汇总。每个目录的原始 A/B 标签按本轮参数位置分配，第二轮会对调。

`paired_resources.py` 用第一轮的库摘要恢复版本标识，每个场景并发有 4 对、单核有 2 对，分别输出 `pairs.csv` 和 `summary.csv`。核对输入、重叠时长、帧数和 `pose_sha256`。默认要求跨版本位姿一致。仅在已确认算法改变轨迹且同版重复一致时，可另用新输出目录附加 `--allow-pose-change`，保留并单列 `poses_equal=0` 的结果。`cpu_process_s` 来自子进程 `wait4` 用户态加内核态，`peak_kib` 是单进程峰值，`elapsed` 是启动至退出的墙钟时间。三进程各自峰值之和不能当作同一时刻的内存占用。

如另有完整资源记录，其中的 `cross1/`、`cross2/`、`solo/` 分别对应复跑的 `abba/`、`baab/`、`serial/`，`cross/` 与 `serial/` 对应复跑的 `parallel-stats/`、`serial-stats/`。

## 4. 官方方法回放及候选扩展测试

在同一份未注入的候选构建上执行。`bench.sh` 通过官方工具副本使用 `libraryf_runtime.py` 的 `slam` 入口。各阶段逐一检查 `$Q/<阶段>/qualification.json` 中的 `status`、`flags`、匹配数和原始文件。`screen_only` 只表示本地筛查结束，`review` 必须逐条复核。脚本允许带完整报告的 review 继续汇总以保留失败。报告缺失或退出码异常会中止。

```bash
run173 workstation && run173 single && run173 library && run173 library-live &&
run173 maps && run173 post && run173 loc
```

| 阶段 | CPU 可用范围 | ROS 域 | 内容 |
|---|---|---|---|
| workstation | 0–5 | 83 | M20 四核离线和在线、单核在线、四核 drop2 与 drop6 |
| single | 6 | 84 | M20 单核离线及 IMU、雷达、混合丢包各两档 |
| library | 8–11 | 85 | LibraryF 四核离线 |
| library-live | 0–5 | 86 | LibraryF 四核在线 |
| loc | 8–11 | 91 | M20 从完整、drop2、drop6 既有地图分别无起点先验定位 |

工作站五项和九项扩展分开报告，在线单核只限制建图进程，发布器另占核。`maps` 生成 `$Q/maps.csv`（M20 共 12 行）、`library-map.csv`（LibraryF 共 2 行）、`timing.csv`、`timebase.csv` 和 `cpu173.csv`。`post` 还需要第 3 节 `base` 的前端轨迹，校验 14 次回放并生成 `$Q/tables/replays.csv`、`$Q/tables/maps.csv`、`$Q/rigid173.csv`。检查以下差异。

- `raw_dz_m` 是前端末帧高度减首帧高度，`gap_m` 是存图首末位姿的三维距离。重度混合丢包比较同录包 `drop6-4` 和 `offline-4` 的原坐标系 25/50 cm 体素 IoU。另报刚体配准后的双向最近邻，区分整体偏移和内部形变。
- `$Q/loc/localize.csv` 记录既有地图上的定位。建图过程中断流后恢复是另一项测试。`first_minus_first_db_s` 混合时间基准，不能直接作计算耗时。定位须与其他占用同 CPU 的诊断错开。
- `delivery.json` 为 `/lightning_slam/gravity_pose` 相邻输出的送达间隔，含调度和 DDS 影响。结合 `player.json` 区分传感器时间戳、播放晚点和接收间隔。
### 4.1 两次在线复测

```bash
run173 repeat4 && run173 repeat1
```

在首轮 `maps` 结束后，依次复测 M20 室外四核在线和单核在线。两轮均使用 CPU 0–5，ROS 域依次为 88、89。结果在 `$Q/repeat4/online-4`、`$Q/repeat1/online-1`，各自的 `qualification.json` 位于上一级套件目录。与首轮同条件对照，逐次核对 `delivery.json`、匹配计数、传感器间隔和最长送达间隔。

两次复测分别生成 `timing-repeat.csv`、`timebase-repeat.csv` 及 `timing-repeat1.csv`、`timebase-repeat1.csv`。这些表是执行当时已有在线目录的累计快照，按套件和运行名区分。保留两次复测和首轮，不替换原有 14 次回放或重复计数。

### 4.2 同口径的历史资源对照

如已留存 v1.72.0-rc1 同条件的 14 组正式回放，可额外比较两版资源。将 `BASELINE172` 指向含 `replays.csv` 或 `tables/replays.csv`、对应逐项证据和计时表的旧版复核目录。第 3 节的 `$A/v172` 只含观测回放，不能充当这份输入。按 `resource_pairs.csv` 中的缺失项和条件差异保留限制。

```bash
python3 -B "$T/resource_summary.py" "$BASELINE172" "$Q" --out "$OUT/official-resources"
```

若两版的完整回放输出仍在，并已做两次在线复测，可用下面的命令比较配置和送达。这里旧版路径需指向含每轮 `run.yaml`、`observations.csv.gz` 的原始输出，精简归档只提供汇总表。

```bash
python3 -B "$T/online_check.py" "$OLD_OFFICIAL" "$Q" > "$OUT/online-check.csv"
```

`online_check.py` 读取旧版的三次在线原始目录和候选首轮三次加两次复测，校验两版配置、逐帧时间和送达间隔。若只保留汇总表，可复核已报指标，无法重新生成逐次送达检查。`resource_summary.py` 按首轮 14 项配对。三次在线的 CPU 百分比按播放期间 1 秒分箱，100% 表示占满一个核。七次单核离线的 `sampled_cpu_s` 取最后一次进程采样，另四次离线没有相同的 CPU 记录。三种情况须分列，也不能与第 3.2 节的进程退出计时混用。

附件若提供 `vs172.csv`，它是对历史结果的跨批次比较。`run173.sh` 不含 `compare` 阶段，`compare173.py` 也只处理第 2、3 节的观测回放。复核时，按录包、套件和运行名配对两版 `replays.csv` 和 `maps.csv`，另按同一数据集、配置与既有地图条件配对 `localize.csv`，核对 CPU 绑定、播放模式和输入计数。差值按候选减基线，高度同时比较绝对值。

## 5. 独立楼梯短片段和 LibraryF 几何

楼梯包为可选的 M20 前楼梯数据，保留相邻 `metadata.yaml`。`stair` 按脚本内摘要核验，使用 CPU 8–11、域 92。检查 `$OUT/stair.csv` 中的连续性和覆盖。楼梯存在真实高差，同段建图和定位只能作为短片段回归。

```bash
export STAIR="$HOME/data/m20-half-stair/m20-front-stairs/m20-front-stairs_0.db3"
run173 stair
```

几何对照使用上游提交 `9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf` 的独立、干净、已编译工程，保留 `.git`。当前项目自带的 `v160/geo` 固定取点和区域。两组上游对照均关闭 UI 及逐关键帧优化，分别跳帧 0 和 2，CPU 2–5，OMP=2。可以复用已核验版本和输入摘要的同批对照。在第 4 节完成后执行，`FIG_FONT` 可指定本地中文字体路径。

```bash
(
  set -eo pipefail
  cd "$S"
  source /opt/ros/humble/setup.bash
  export V160_TOOLS="$S/submission/libraryf/v160"
  export ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
  sha256sum --check --quiet "$T/geometry-tools.sha256"
  UPSTREAM="$HOME/lightning-upstream"
  bash "$V160_TOOLS/stock.sh" "$UPSTREAM" "$OUT/stock" "$LIB" 0
  bash "$V160_TOOLS/stock.sh" "$UPSTREAM" "$OUT/stockMatched" "$LIB" 2
  bash "$T/geometry.sh" "$LIB" "$Q" "$OUT/stock" "$OUT/stockMatched" "$OUT/geometry"
  python3 -B "$T/views.py" "$LIB" "$OUT/stock" "$Q/library-live/online-4" "$OUT/geometry/geometry.json" "$OUT/figures" --live
  python3 -B "$T/views.py" "$LIB" "$OUT/stock" "$Q/library/offline-4" "$OUT/geometry/geometry.json" "$OUT/figures-offline"
)
```

## 6. 原生 ARM64 复测入口

本说明给出待验证的机载入口，尚无本版 ARM64 实机验收结果。仅在获授权的 aarch64 Ubuntu 20.04 / ROS 2 Foxy 设备上使用原生环境。另开干净终端，准备同版未构建源码和上文的 `S`、`T`、`BAG`、`M20_KIT`。按第 1 节导出 `M20_KIT`、`BAG` 和新的 `OUT`，只做离线录包和本地 ROS 回放，不连接机器人控制链路。

```bash
(
  set -eo pipefail
  cd "$S"
  export LF173_SOURCE="$S" M20_DOMAIN=87 ROS_LOCALHOST_ONLY=1
  export LF_NO_OPENCV=ON CMAKE_BUILD_PARALLEL_LEVEL=2 PYTHONDONTWRITEBYTECODE=1
  export LF_MEASURE_POSE=1 OPENBLAS_NUM_THREADS=1
  mkdir "$OUT"
  source /opt/ros/foxy/setup.bash
  (cd "$T" && sha256sum --check --quiet tools.sha256)
  sha256sum --check --quiet "$T/runtime.sha256"
  bash scripts/build.sh
  source scripts/setup.bash
  bash "$T/bench.sh" check-aos "$S" "$BAG" "$OUT/check-aos"
  python3 -B "$T/deploy.py" check-aos "$OUT/check-aos"
  bash "$T/bench.sh" aos "$S" "$BAG" "$OUT/aos"
)
```

机载套件使用 CPU 6 播放、CPU 7 建图，含三次单核在线、一次单核离线和一次单核 drop2。检查同样的资格报告。实机传感器并发、长时热稳定、现场闭环、错误写图及失锁再定位必须另行验证。以上回放不能替代主办方验收。
