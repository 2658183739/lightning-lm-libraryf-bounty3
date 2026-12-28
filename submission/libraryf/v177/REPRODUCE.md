# v1.77.0-rc1 离线复测和地图交接

使用下方运行脚本加载传感器处理和回环选项。直接调用二进制文件会绕过这些选项，可能产生错误轨迹。异常里程拦截只是一道防护，无法保证地图正确。

在独立的 Linux 测试环境中操作。没有控制机器人、重启节点或切换在线坐标系的步骤。在 x86-64 和目标板上分别保存构建记录，勿混用二进制。参考环境为 Ubuntu 22.04，ROS 2 Humble，Release，LF 行尾。先按仓库说明安装依赖，切到仓库根目录，确认 Git 标签和工作树，使用不含其他任务文件的新输出目录。

提前设置 `M20_KIT` 为原始官方测试工具目录，`BAG` 为 M20 Pro 室外录包的 db3 文件，`LIB` 为 Library F 录包的 db3 文件，`OUT` 为源码树外的新目录。保持录包只读，确保运行目录及临时目录容量充足。单个带丢包的临时录包可能超过 6 GiB。内存不足时避免用 tmpfs 保存它，按顺序执行各组。运行标识由 293 项清单生成。同一版本号下应继续核对清单摘要，见 [版本说明](README.md)。

```bash
set -eo pipefail
source /opt/ros/humble/setup.bash
export M20_KIT BAG LIB OUT
test -d "$M20_KIT" && test -s "$BAG" && test -s "$LIB" && test -n "$OUT" || exit 2
T="$PWD/submission/libraryf/v177"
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
python3 -B "$T/test_map_store.py"
python3 -B "$T/test_refine.py"
python3 -B "$T/test_refine.py" --sanitize
bash scripts/test_wide_revisit.sh
bash "$R/bench.sh" check "$PWD" "$BAG" "$OUT/check"
python3 -B "$R/check_qualification.py"

```

确认允许占用的逻辑核与 ROS 域。下列例子采用本次的 CPU 亲和性。逐条运行并保留退出码。发现 `review` 需查看原因，勿自动当作通过。请逐项核对返回码、qualification.json 及 review.csv。若上一步脚本返回非零导致终端退出，重新加载环境后再继续复核。实速订阅的间隔以独立订阅进程的单调时钟计算。单核组用 taskset 限制建图进程，外部播放、订阅和系统调度仍会消耗资源。

```bash
M20_DOMAIN=43 taskset -c 0-5 bash "$R/bench.sh" workstation "$PWD" "$BAG" "$OUT/workstation"
M20_DOMAIN=44 taskset -c 6 bash "$R/bench.sh" single "$PWD" "$BAG" "$OUT/single"
M20_DOMAIN=45 taskset -c 8-11 bash "$R/bench.sh" library "$PWD" "$LIB" "$OUT/library"
M20_DOMAIN=46 taskset -c 0-5 bash "$R/bench.sh" library-live "$PWD" "$LIB" "$OUT/library-live"
```

### 区分 IMU 断流前已有的偏差和该段新增偏差

完成 `single` 以后运行以下命令。脚本以只读模式打开 M20 Pro 原始录包，用测试工具的 IMU 掩码还原每段缺测，比较两路原始前端输出。它不会向建图程序反馈参考值。若输出文件已存在，请另选新文件名。

```bash
python3 -B "$T/diagnose_imu.py" "$BAG" "$OUT/single" "$OUT/imu_points.csv"
cmp "$OUT/imu_points.csv" "$T/evidence/imu_points.csv"
python3 -B "$T/split_motion.py" "$OUT/single" "$OUT/motion.csv"
cmp "$OUT/motion.csv" "$T/evidence/motion.csv"
```

两次 cmp 只检查与本机留存样本能否逐字节重现。跨硬件或工具链有差异时，对齐 case、block、time_s，统计缺行和误差分布，不能忽略缺行。before_z 缺失表示该段开始前 250 ms 内没有可用的共同前帧。delta_z 是 signed_z 减去 before_z，表示相对参考的高度差在这一段内改变了多少。前帧可能已受到更早断流的影响，不能据此推断每段缺测的独立因果效应。

若有本轮开发归档，可从保留的四套回放目录、原始地图计分表和诊断程序日志重建 14 组汇总。设置 `ARCHIVE` 指向其中包含 official 和 gate 的根目录，`$OUT/tables` 必须尚不存在。此命令不重复建图。

```bash
python3 -B "$R/tables.py" "$ARCHIVE/official" "$ARCHIVE/gate" "$OUT/tables"
cmp "$OUT/tables/maps.csv" "$T/evidence/maps.csv"
cmp "$OUT/tables/replays.csv" "$T/evidence/replays.csv"
```

## 如何解释附加压力试验

官方工具的固定掩码与附加的移位、断流和状态扰动分开统计。保留原始时间戳，以删去对应消息的方式构造缺失，在新进程中重新回放。对比时核对两版的 mask、输入序列及计数。不得从参考轨迹读取位置或姿态作为重定位先验。正式构建不包含强行改变位姿的注入代码。

- `paired.csv` 中 gate 为完整输入及六个标准删包输入。shift、extra、fresh、holdout 为 74 个已用于开发或复查的移位输入，组名沿用旧版，均来自同一录包。只对同样输出地图的组比较存图。保留拒绝和未恢复的组。
- long 采用 24 秒双传感器同时中断，end 和 near 采用 6.8 秒。以按 timestamp、id 排序的第一条消息的记录时间为相对原点，结束点见 loss 后的秒数。near 只看恢复后约 15 秒，不能用于判定整段地图安全。原始前端、重力里程计和优化后存图分开，严禁用存图结果替代实时输出。
- `post_gap.csv` 中 exact 保留原生共同时间戳。interpolated 只在参考时间间隔不超过 220 ms 时做线性插值，无外推、无空间对齐。按每个窗口独立计数，不能将无点计作零偏差。level_vs_map 跨越两个坐标表达，只作为辅助检查。
- 移位、注入及 ABBA / BAAB 计算开销为本机开发检查，需使用原始录包、基线及另行保留的试验工具。这里的自检用于复核已存数据和程序，不能从 CSV 生成新观测。

- 另在每种重度缺测上各做 4 组附加移位，参数为 5、30、60、88，记录见 `challenge.csv`。这 12 组与上面 74 组分开统计，沿用 v1.76 的掩码，不能视为独立盲测。

可以从只读的 M20 Pro 数据库与工具生成的掩码复查所有 118 个移位输入，包含两个各 16 组的追加试验。对消息按 timestamp、id 排序，分别在雷达和 IMU 自己的样本序列中把原缺测位置提前 N×10 和 N×200 个样本，N 取文件名中 early 后的数值。未改动消息时间或回卷至末尾。下列命令检查删除集合的摘要、删除数量、逐时间戳保留标志和跨组唯一性，只读取索引，不复制点云。该检查不能代替算法回放。

```bash
python3 -B "$T/check_shifted_inputs.py" "$BAG" "$OUT/single/kit"
```

### 正式程序复核双传感器断流

先完成上面的 single 回放，确认已经生成 `$OUT/single/kit`。脚本使用本次构建的离线程序、运行库和已经准备好的测试配置。单次需要约一份原始录包大小再加 400 MiB 以上的临时空间。每次只生成一个临时输入，完成后释放，并保留程序返回码、导出检查和恢复后的逐帧输出。请先确认空闲内存，再选用 tmpfs。

```bash
for end in 180 349; do
  python3 -B "$T/gap_probe.py" --kit "$OUT/single/kit" --bag "$BAG" \
    --source "$PWD" --scratch "$M20_TMP_ROOT" --end "$end" \
    --result "$OUT/probe-177-$end.json"
done
python3 -B "$T/verify.py" --hashes
```

比较旧版时，用旧版独立构建、环境、输出和对应的 kit，执行同一份 `gap_probe.py`。不要让两个版本共享安装目录。两次输入的 mask、记录数、时间轴及配置应一致。当前样本中 180 秒组由程序拒绝导出，349 秒组有存图。保留被拒绝组的返回码。校验命令只核查随版本保留的文件，对本次新跑结果仍需按上面的方法逐项比对。

## 复查姿态与首次建图

[compare_attitude.py](compare_attitude.py) 按 0.2 ms 容差匹配每个版本与其完整输入的原始前端输出。OLD_DIAG 和 NEW_DIAG 指向各自带诊断日志的归档根目录。不要混入已校正轨迹。统计采用同一批掩码，每个场景单独求均值，再给出跨场景中位数。

```bash
python3 -B "$T/compare_attitude.py" "$OLD_DIAG" "$NEW_DIAG" "$OUT/angles.csv"
python3 -B "$T/inspect_height.py" "$OUT/single/offline-1"
```

第二条命令可单独使用。它只读取同一轮导出的 map/places.bin 和 details.gz。返回 2 时暂停交接，查看缺失记录、轨迹中段形变和首尾高度差。返回 0 也须核对楼层和回环，尤其是 above_2m 为 true 的长轨迹。无论首次登记、读取还是回滚，[map_store.py](map_store.py) 都通过快照校验执行这道检查。直接读取建图目录会绕过它。

检查方法为逐个存图关键帧求高度差 d = 存图高度 − 重力里程计高度，扣除首尾差值间按时间线性插值的部分，取绝对值的 P95。这样不要求地面水平，也不会消去只在中段出现的弯曲。阈值取 2 m 和存图三维轨迹弧长的 0.5% 中的较大者。时间匹配歧义、关键帧不足 12 个、缺口超过时长的 1/8 或轨迹数据缺失时停止交接。阈值为本地试验选择，未经过实机标定。

另查缺测时的首尾高度差。取同一日志唯一的 Integrity arc 记录。若累计缺测时长大于 3 秒和全程时长的 8% 中的较大者，且匹配首尾的 d 之差绝对值大于 3 m 与弧长的 0.75% 中的较大者，转人工复查。两项检查任一告警都停止交接。共同漂移、无明显缺测的线性偏差及水平错位仍可漏检。

第一轮追加试验在中段规则固定后执行，imu2、lidar2、drop2、imu6 各取 16、44、65、81 四个移位参数。根据 [第一轮](evidence/future.csv) 的一个漏拦案例又增加首尾检查。两项规则都固定后，[第二轮](evidence/blind.csv) 使用 9、47、73、85 四个移位参数。均来自同一录包。拥有全部归档时，在空目录重算四张检查表。

```bash
python3 -B "$T/check_interior.py" "$NEW_DIAG" "$T/evidence" "$OUT/heights"
for name in interior interior_future interior_blind interior_live; do
  cmp "$OUT/heights/$name.csv" "$T/evidence/$name.csv"
done
```

归档须有每个已导出试验的 *.xyz.csv.gz 和 *-0.gz，包括 future-rc 和 blind-rc，以及 official 下正式回放的二进制地图与日志。表中的 reference_max_m 只用于事后评估，与判断代码无关。没有开发归档时可直接对独立跑出的导出目录使用 inspect_height.py。

## 人工确认以后再交接

首次登记必须自行确认参考图可靠。用独立的新登记目录，首次轨迹与校验值会留在 state.json。之后每次替换都要同时和首次及当前的同录包轨迹比较。只接受 v1 格式的 places.bin，按导出日志里的关键帧序号逐一取时间，要求时间严格递增且可唯一匹配。匹配容差 0.2 ms，至少 12 对，每个四分之一时段至少有一对，任意一对位置差大于 2 m 就保留旧图。这个条件是本地选择的复查阈值。它无法验证不同趟采集、首次建图或参考图本身的正确性。登记失败先核对原因，不能通过重建空登记目录绕过。

[compare_exports.py](compare_exports.py) 是同录包的离线分析工具。若有本轮开发归档，可运行 `python3 -B "$T/compare_exports.py" "$ARCHIVE" "$T/evidence" "$OUT/route.csv"`，将结果与 [route.csv](evidence/route.csv) 比对。ARCHIVE 内需包含 official/single/offline-1 和 gate、shift、extra、fresh、holdout、unseen-rc 下对应的 *.xyz.csv.gz。没有归档时可用 verify.py 复核行数、偏差和判据，不能从汇总表重建原始轨迹。只核对固定输入不需要这批开发档案。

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

ARM64 和 M20 仍需在指定设备上独立构建、检查 USB / 网络时间、CPU 限频和传感器外参，再做隔离的录包复测与现场验收。离线回放结果无法替代这些步骤。
