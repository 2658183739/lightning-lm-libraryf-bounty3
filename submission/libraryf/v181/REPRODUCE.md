# v1.81.0-rc1 离线复测和地图交接

使用下方运行脚本加载传感器处理和回环选项。直接调用二进制文件会绕过这些选项，可能产生错误轨迹。异常里程拦截只是一道防护，无法保证地图正确。

在独立的 Linux 测试环境中操作。没有控制机器人、重启节点或切换在线坐标系的步骤。在 x86-64 和目标板上分别保存构建记录，勿混用二进制。参考环境为 Ubuntu 22.04，ROS 2 Humble，Release，LF 行尾。先按仓库说明安装依赖，切到仓库根目录，确认 Git 标签和工作树，使用不含其他任务文件的新输出目录。

提前设置 `M20_KIT` 为原始官方测试工具目录，`BAG` 为 M20 Pro 室外录包的 db3 文件，`LIB` 为 Library F 录包的 db3 文件，`OUT` 为源码树外的新目录。保持录包只读，确保运行目录及临时目录容量充足。单个带丢包的临时录包可能超过 6 GiB。内存不足时避免用 tmpfs 保存它，按顺序执行各组。运行标识由 295 项清单生成。同一版本号下应继续核对清单摘要，见 [版本说明](README.md)。

```bash
set -eo pipefail
source /opt/ros/humble/setup.bash
export M20_KIT BAG LIB OUT
test -d "$M20_KIT" && test -s "$BAG" && test -s "$LIB" && test -n "$OUT" || exit 2
T="$PWD/submission/libraryf/v181"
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
c++ -std=c++17 -I src scripts/test_map_integrity.cc -o "$OUT/check-map"
"$OUT/check-map"
c++ -std=c++17 -O2 -I src -I thirdparty -I /usr/include/eigen3 scripts/test_gravity_anchor.cc -lfmt -o "$OUT/check-level"
"$OUT/check-level"
python3 -B "$T/verify.py" --source
python3 -B "$T/test_registry.py"
python3 -B "$T/test_height.py"
python3 -B "$T/test_search.py"
python3 -B "$T/test_search.py" --sanitize
bash scripts/test_wide_revisit.sh
bash "$T/../v180/test_geometry.sh"
bash "$T/test_seal.sh"
bash "$T/test_grid.sh"
python3 -B "$T/test_search.py" --scalar
bash "$R/bench.sh" check "$PWD" "$BAG" "$OUT/check"
python3 -B "$R/check_qualification.py"

```

以下四组为完整回放命令，先准备用于失败复核的 single，再做下文的断流复核，再运行其余各组。已有匹配 kit 时可以直接从断流复核开始。确认允许占用的逻辑核与 ROS 域。下列例子采用本次的 CPU 亲和性。逐条运行并保留退出码。发现 `review` 需查看原因，勿自动当作通过。请逐项核对返回码、qualification.json 及 review.csv。若上一步脚本返回非零导致终端退出，重新加载环境后再继续复核。实速订阅的间隔以独立订阅进程的单调时钟计算。单核组用 taskset 限制建图进程，外部播放、订阅和系统调度仍会消耗资源。

```bash
M20_DOMAIN=43 taskset -c 0-5 bash "$R/bench.sh" workstation "$PWD" "$BAG" "$OUT/workstation"
M20_DOMAIN=44 taskset -c 6 bash "$R/bench.sh" single "$PWD" "$BAG" "$OUT/single"
M20_DOMAIN=45 taskset -c 8-11 bash "$R/bench.sh" library "$PWD" "$LIB" "$OUT/library"
M20_DOMAIN=46 taskset -c 0-5 bash "$R/bench.sh" library-live "$PWD" "$LIB" "$OUT/library-live"
```


## 断流优先和正式对照

本轮先比较姿态观测与历史轨迹补偿等方案。随后用正式算法对象加输入过滤器，复核 121、142、330、349、351 秒五处同时断流、extra 的 drop6_early83、lidar6_early63、lidar6_early83 三次高度拦截以及 holdout 的 lidar6_early59 负对照。见 [九次复核](evidence/pilot.csv)。核对掩码、消息序列和输入数量，再检查局部跟踪、恢复全局输出、隔离及实际写回。另有六组用正式程序复查，见下文。

四套回放之外，再各做一次在线回放、三图定位与楼梯检查。先设置 STAIR 为 M20 前楼梯的 db3。工具的 review 状态和非零退出要查明原因，逐条执行。保留退出码与原始计数。

```bash
for k in repeat4 repeat1; do
  domain=48
  if [ "$k" = repeat1 ]; then domain=49; fi
  M20_DOMAIN="$domain" taskset -c 0-5 bash "$R/replay.sh" "$k" "$PWD" "$BAG" "$OUT/$k"
  python3 -B "$R/inspect_replay.py" "$OUT/$k" --suite any > "$OUT/$k/review.csv" || test "$?" -eq 1
  python3 -B "$R/qualification.py" audit "$OUT/$k" any > "$OUT/$k/qualification.json"
done
M20_DOMAIN=51 taskset -c 8-11 python3 -B "$R/global_init.py" "$BAG" "$OUT/workstation" "$OUT/loc"
python3 -B "$R/stair.py" "$STAIR" "$OUT/check/kit" "$OUT/stair" 8-11 52 > "$OUT/stair.csv"
```

若有本轮开发归档，可从保留的四套回放目录、原始地图计分表和诊断程序日志重建 14 组汇总。设置 `ARCHIVE` 指向其中包含 official 和 gate 的根目录，`$OUT/tables` 必须尚不存在。此命令不重复建图。

```bash
python3 -B "$R/tables.py" "$ARCHIVE/official" "$ARCHIVE/gate" "$OUT/tables"
cmp "$OUT/tables/maps.csv" "$T/evidence/maps.csv"
cmp "$OUT/tables/replays.csv" "$T/evidence/replays.csv"
```

## 复核在线内存

保留两版各自的官方工具输出根目录。每版需同时包含 workstation 下的 online-1 和 online-4、repeat1/online-1、repeat4/online-4、library-live/online-4。每次都需要同一轮的 `cpu.csv` 和 `observations.csv.gz`。设置 `OLD_OFFICIAL`、`NEW_OFFICIAL`，指定一个尚不存在的结果文件。

```bash
python3 -B "$T/memory_phases.py" "$OLD_OFFICIAL" "$NEW_OFFICIAL" "$OUT/memory.csv"
```

脚本以独立订阅端收到最后一个位姿的单调时间为界。末帧前的最大值包括启动阶段。末帧后的额外峰值可能含收尾、回环或存图，不能单独归因于某一个模块。若缺少原始输出，可检查 [分段记录](evidence/memory.csv) 和 [订阅记录](evidence/subscribers.csv) 的样本数和全程峰值是否一致。

## 如何解释附加压力试验

官方工具的固定掩码与附加的移位、断流和状态扰动分开统计。保留原始时间戳，以删去对应消息的方式构造缺失，在新进程中重新回放。对比时核对两版的 mask、输入序列及计数。不得从参考轨迹读取位置或姿态作为重定位先验。正式构建不包含强行改变位姿的注入代码。

- `paired.csv` 中 gate 为完整输入及六个标准删包输入。shift、extra、fresh、holdout 为 74 个已用于开发或复查的移位输入，组名沿用旧版，均来自同一录包。只对同样输出地图的组比较存图。保留拒绝和未恢复的组。
- long 采用 24 秒双传感器同时中断，end 和 near 采用 6.8 秒。以按 timestamp、id 排序的第一条消息的记录时间为相对原点，结束点见 loss 后的秒数。near 只看恢复后约 15 秒，不能用于判定整段地图安全。原始前端、重力里程计和优化后存图分开，严禁用存图结果替代实时输出。
- `post_gap.csv` 中 exact 保留原生共同时间戳。interpolated 只在参考时间间隔不超过 220 ms 时做线性插值，无外推、无空间对齐。按每个窗口独立计数，不能将无点计作零偏差。level_vs_map 跨越两个坐标表达，只作为辅助检查。

- unseen-rc、future-rc 和 blind-rc 是旧版 12、16、16 组附加移位。这一版与 74 组合并成 118 组，均为已知开发输入。另有 10+5+14 组同时断流。录包重复使用，不能按独立实机样本计算概率。
- `island.csv` 记录恢复与写回。`entry_s` 用完整输入原始轨迹估算，取断流后第一次回到断流前路线 3 m 范围内的时间。距离按 3D 位置最近邻计算，不能保证此时场景可见、位置真实或具备重定位条件。`since_entry_s` 只解释记录中的等待分布。算法不访问此参考。
- `tracks.csv` 对两版逐帧观测取时间交集。只要一侧重建子图就分段，参考轨迹取距采样 5 ms 内最近的原始位置，缺失时只允许在 220 ms 内插值。在同段内比较起点到各点的三维距离、相隔 50 个局部跟踪序号的弦长和整段刚体对齐后的 RMSE。刚体拟合不缩放，只用于离线评估，不能当作未来位置的预测。空栏无足够样本。`height_checks.csv` 保留非断流样本的高度检查和导出决定，`prior_max_m` 是旧版历史对照，不能作为地面真值。
- 沿用三组 45 秒双传感器断流，复用同一条路线。结果在 `extended.csv`，不计入原 154 组。以 `Gravity odometry` 首帧、第五帧和后续样本测量可信输出。状态解除等待与实际输出等待分开统计。逐帧子图和拦截原因分析需要开发期诊断日志，标准工具回放和六组正式断流复查可单独执行。

可以从只读的 M20 Pro 数据库与工具生成的掩码复查所有 118 个移位输入，包含两个各 16 组的追加试验。对消息按 timestamp、id 排序，分别在雷达和 IMU 自己的样本序列中把原缺测位置提前 N×10 和 N×200 个样本，N 取文件名中 early 后的数值。未改动消息时间或回卷至末尾。下列命令检查删除集合的摘要、删除数量、逐时间戳保留标志和跨组唯一性，只读取索引，不复制点云。该检查不能代替算法回放。

```bash
python3 -B "$T/../v178/check_shifted_inputs.py" "$BAG" "$OUT/single/kit"
```

### 正式程序复核双传感器断流

先完成上面的 single 回放，确认已经生成 `$OUT/single/kit`。脚本使用本次构建的离线程序、运行库和已经准备好的测试配置。单次需要约一份原始录包大小再加 400 MiB 以上的临时空间。每次只生成一个临时输入，完成后释放，并保留程序返回码、导出检查和恢复后的逐帧输出。请先确认空闲内存，再选用 tmpfs。

```bash
for end in 180 330 349; do
  python3 -B "$T/outage_replay.py" --kit "$OUT/single/kit" --bag "$BAG" \
    --source "$PWD" --scratch "$M20_TMP_ROOT" --end "$end" \
    --result "$OUT/probe-181-$end.json"
done
for end in 90 218 337; do
  python3 -B "$T/outage_replay.py" --seconds 45 --end "$end" \
    --kit "$OUT/single/kit" --bag "$BAG" --source "$PWD" --scratch "$M20_TMP_ROOT" \
    --result "$OUT/gap45-181-$end.json"
done
python3 -B "$T/verify.py" --hashes
```

比较旧版时，用旧版独立构建、环境、输出和对应的 kit，执行同一份 `outage_replay.py`。不要让两个版本共享安装目录。两次输入的 mask、记录数、时间轴及配置应一致。当前样本中 180 秒组由程序拒绝导出，330 和 349 秒组有存图。保留被拒绝组的返回码。校验命令只核查随版本保留的文件，对本次新跑结果仍需按上面的方法逐项比对。

## 高度、收尾与交接

从同一次运行的原始里程计、逐帧重力姿态和导出轨迹提取同时间戳的观测。先检查拆分是否闭合，再核对锚点分段、两条高度曲线和数据缺口。需要 Python 3 与 NumPy。逐次对比使用各自的日志，禁止用另一版的姿态补点。

```bash
python3 -B "$T/decompose.py" "$OUT/library/offline-4"
python3 -B "$T/decompose.py" "$OUT" --suite-csv "$OUT/heights.csv"
python3 -B "$T/inspect_height.py" "$OUT/single/offline-1"
python3 -B "$T/inspect_height.py" "$OUT/library/offline-4"
```

最后一条在本轮返回 2，需要人工复查。登记保留 v1.79 的高度、时间缺口、同源轨迹与文件完整性要求，额外检查同一重力方向下的行程。如果同版本库未输出完整配对记录，应停用登记。拒绝登记不删除导出目录。

开发归档中，PREV_DIAG 与 NEW_DIAG 分别指向两版诊断根目录，内含 official。SERIAL 是本轮 NEW_DIAG/ab，在两版各自构建环境中串行生成 180/library/offline-4 和 181/library/offline-4。运行 `M20_DOMAIN=67 taskset -c 0-3 bash "$R/bench.sh" library "$PWD" "$LIB" "$SERIAL/$v/library"`。保留计时与运行清单，注意区分标准回放与额外对照。

```bash
# 这部分依赖本轮开发日志和 SciPy，标准回放及上面的六组断流可单独运行。
mkdir -p "$OUT/paired"
python3 -B "$T/panels.py" "$PREV_DIAG" "$NEW_DIAG" "$OUT/paired"
python3 -B "$T/tracks.py" "$PREV_DIAG/gate/clean-0.gz" "$NEW_DIAG/d2run" "$OUT/tracks.csv" "$PREV_DIAG/d2run"
python3 -B "$T/heading.py" "$PREV_DIAG/gate/clean-0.gz" "$PREV_DIAG/d2run" "$NEW_DIAG/d2run" "$OUT/heading.csv"
python3 -B "$T/surveys.py" "$PREV_DIAG/long" "$NEW_DIAG/long" "$OUT/survey_long.csv"
python3 -B "$T/resumption.py" "$PREV_DIAG" "$NEW_DIAG" "$OUT/resumption.csv"
python3 -B "$T/extended.py" "$NEW_DIAG" "$OUT/extended.csv" --reference "$PREV_DIAG"
python3 -B "$T/search_clock.py" "$PREV_DIAG" "$NEW_DIAG" "$OUT/search_repeat.csv"
python3 -B "$T/coverage.py" "$NEW_DIAG" "$OUT/paired/paired.csv" "$OUT/coverage.csv"
python3 -B "$T/finish.py" "$PREV_DIAG/official" "$NEW_DIAG/official" "$OUT/finish.csv" --repeat "$SERIAL"
python3 -B "$T/rollback.py" "$NEW_DIAG" "$OUT/rollback.csv"
for task in segment_check endpoint_recovery; do
  python3 -B "$T/$task.py" "$PREV_DIAG" "$NEW_DIAG" "$T/evidence/endpoint.csv" "$OUT/$task.csv"
done
```

诊断库只用于测试。用独立副本将 `probe.instrument(src, "rel")` 作用于 relock.cc 的源码文本，重新编译并核对加载路径。其余算法对象保持一致。仅在注入组设置一个环境变量，生产构建没有注入开关。断流终点 157 秒使用 6.8 秒缺口，正常、证明偏移、锚点偏移日志分别存入 z5end、z5no、z5bad。330、349、351 秒使用 24 秒缺口，分别存入 d2run、bad、no。每个目录保留 loss终点-0.gz 和同名 .json。证明组设置 LF_PROOF_FAULT=1，锚点组设置 LF_ANCHOR_FAULT=1。每组三次使用相同的输入掩码。比较隔离时和提交或丢弃前的历史栅格、关键帧内容指纹，并检查最终导出。回滚指丢弃未验证的候选层，失败后停止本次导图。不能据此推断主定位器已恢复或任意错误都能被检测出来。

搜索耗时复测绑逻辑核 6，顺序为 ref121、main121、main142、ref142、ref330、main330。沿用 24 秒断流掩码，开启进程 CPU 计时，归档在 NEW_DIAG/clock/各次名称。ref 是用上一标签重建的诊断库。核对各版与自身对照的轨迹与非计时字段，再比较耗时。未导出场景同样保留。

`coverage.py` 以本版 gate/clean 的存图为参考，在两个方向分别核对所有导图组。先用 0.2 ms 容差匹配，再仅对尚未匹配的点在另一条轨迹的相邻关键帧间插值，最大间隔 220 ms。分段采用完整参考行程的时间四等分。统计每段的样本、未覆盖点和两侧端点差距。该检查不能改变地图登记决策。

复核 Library F 在线延迟时，两份诊断目录下的 `official` 分别指向各自的标准回放结果。用同一套 v1.81 二进制、同一份原始数据和同一绑核，等其他回放退出后依次重跑两次。第二次的环境变量只对该命令生效。比较内存、原始轨迹摘要、独立订阅的位姿间隔、回放器迟到时间和同帧的建图日志。日志时间包含进程被调度出去的时间。

```bash
for mode in default arena2; do
  (
    unset MALLOC_ARENA_MAX
    if [ "$mode" = arena2 ]; then export MALLOC_ARENA_MAX=2; fi
    dest="$NEW_DIAG/profile/$mode"
    mkdir -p "$dest"
    M20_DOMAIN=46 taskset -c 0-5 bash "$R/bench.sh" library-live "$PWD" "$LIB" "$dest/library-live" || test "$?" = 1
    test -s "$dest/library-live/qualification.json"
  )
done
python3 -B "$T/online_audit.py" "$PREV_DIAG" "$NEW_DIAG" "$OUT/online_audit.csv"
python3 -B "$T/arrival.py" "$PREV_DIAG" "$NEW_DIAG" "$OUT/arrival.csv"
python3 -B "$T/slow_gaps.py" "$PREV_DIAG" "$NEW_DIAG" "$OUT/slow_gaps.csv"
```

收尾时间以本轮末个有效位姿为参照，受模式、线程调度和并行任务影响。未提供诊断日志时可核对证据清单及其内部关系，不能据汇总表重建原始点云。

首次登记必须自行确认参考图可靠。用独立的新登记目录，首次轨迹与校验值会留在 state.json。之后每次替换都要同时和首次及当前的同录包轨迹比较。只接受 v1 格式的 places.bin，按导出日志里的关键帧序号逐一取时间，要求时间严格递增且可唯一匹配。匹配容差 0.2 ms，至少 12 对，每个四分之一时段至少有一对，任意一对位置差大于 2 m 就保留旧图。这个条件是本地选择的复查阈值。它无法验证不同趟采集、首次建图或参考图本身的正确性。登记失败先核对原因，不能通过重建空登记目录绕过。

先在静止的设备上离线检查轨迹中段、楼体双影、楼层关系和回环。复核原始里程计、校正轨迹以及地图点云。拒绝导出的会话需要重新采集或重放，不能在同一会话里反复保存来绕过隔离。

下面演示独立的登记目录。每一组登记只用一个参考录包，保持输出目录、父目录的库签名及检查日志不可变。仅允许当前用户写登记目录。命令返回的绝对路径供人工核对。仅在下一次离线启动时读取经过核对的路径。已有节点不会自动切换地图。

```bash
DB="$OUT/private-registry"
python3 -B "$T/map_store.py" "$DB" promote "$OUT/single/offline-1"
python3 -B "$T/map_store.py" "$DB" current
# 复查另一轮同源地图以后才能启用
python3 -B "$T/map_store.py" "$DB" promote "$OUT/workstation/offline-4"
# 若需要退回上一张
python3 -B "$T/map_store.py" "$DB" rollback
python3 -B "$T/map_store.py" "$DB" current
```

登记程序在 Linux 上加文件锁，校验原录包标识、运行清单、实际加载库、传感器计数、回环日志、索引和所有地图文件的散列。指针以临时文件、fsync 和原子替换落盘。只保留一个上版指针，回滚后的目录禁止重复启用。若文件不完整、校验失败或没有可回滚的上版，停止切换，保留日志。哈希用来检测意外改动，无法证明点云几何正确，也不能抵御可改写整个工作目录的人。

## 代码回退

在已有 v1.80.0-rc1 基线的本地仓库中用 `git bundle verify "$BUNDLE"` 检查增量包。若只保留了基线，使用 `git fetch "$BUNDLE" refs/tags/v1.81.0-rc1:refs/tags/v1.81.0-rc1` 导入本地标签。包内不含录包、编译缓存或地图。验明标签和运行清单后，在单独目录恢复，保留当前工作树。

```bash
git worktree add --detach "$OUT/baseline" v1.80.0-rc1
git worktree add --detach "$OUT/candidate" v1.81.0-rc1
```

分别构建并核对加载库。代码退回不会改变地图登记状态。按上节核对待用地图，勿混用不同版本的中间文件。

ARM64 和 M20 仍需在指定设备上独立构建、检查 USB / 网络时间、CPU 限频和传感器外参，再做隔离的录包复测与现场验收。离线回放结果无法替代这些步骤。
