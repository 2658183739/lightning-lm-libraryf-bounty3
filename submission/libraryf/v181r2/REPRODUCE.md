# v1.81.0-rc2 离线复测和地图交接

使用下方运行脚本加载传感器处理和回环选项。直接调用二进制文件会绕过这些选项，可能产生错误轨迹。异常里程拦截只是一道防护，无法保证地图正确。

在独立的 Linux 测试环境中操作。没有控制机器人、重启节点或切换在线坐标系的步骤。在 x86-64 和目标板上分别保存构建记录，勿混用二进制。参考环境为 Ubuntu 22.04，ROS 2 Humble，Release，LF 行尾。先按仓库说明安装依赖，切到仓库根目录，确认 Git 标签和工作树，使用不含其他任务文件的新输出目录。

提前设置 `M20_KIT` 为原始官方测试工具目录，`BAG` 为 M20 Pro 室外录包的 db3 文件，`LIB` 为 Library F 录包的 db3 文件，`OUT` 为源码树外的新目录。保持录包只读，确保运行目录及临时目录容量充足。单个带丢包的临时录包可能超过 6 GiB。内存不足时避免用 tmpfs 保存它，按顺序执行各组。运行标识由 295 项清单生成。同一版本号下应继续核对清单摘要，见 [版本说明](README.md)。

```bash
set -eo pipefail
source /opt/ros/humble/setup.bash
export M20_KIT BAG LIB OUT LF173_SOURCE="$PWD"
test -d "$M20_KIT" && test -s "$BAG" && test -s "$LIB" && test -n "$OUT" || exit 2
T="$PWD/submission/libraryf/v181r2"
P="$T/../v181"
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
python3 -B "$P/test_height.py"
python3 -B "$P/test_search.py"
python3 -B "$P/test_search.py" --sanitize
bash scripts/test_wide_revisit.sh
bash "$T/../v180/test_geometry.sh"
bash "$P/test_seal.sh"
bash "$P/test_grid.sh"
python3 -B "$P/test_search.py" --scalar
bash "$R/bench.sh" check "$PWD" "$BAG" "$OUT/check"
python3 -B "$R/check_qualification.py"

```

## 先核查失败输入

`verify.py --hashes` 核对本版的代码清单、证据文件和表间关系。它不会读取新跑的输出。验证新结果时请保留退出码和审查标记。下例的 CPU 编号、ROS 域和并发方式适用于本轮主机，其他设备需要相应调整。复现回放不需要并行运行诊断工具。独立复测时请单列运行条件，不宜直接比较不同负载的极值。

先复用同一构建生成的 single/kit。如果尚未生成，先执行下方单核组。检查 7 项记录齐全，逐项确认 `review` 原因后再继续。外层脚本可能用退出码 1 表示需要审查，未生成完整记录时应停止排查。

```bash
python3 -B "$T/verify.py" --hashes
export LD_LIBRARY_PATH="$PWD/install/lightning/lib:${LD_LIBRARY_PATH:-}"
function replay_and_check_rows() {
  local suite=$1 cpus=$2 domain=$3 db=$4 expected=$5 rc=0
  M20_DOMAIN="$domain" taskset -c "$cpus" bash "$R/bench.sh" "$suite" "$PWD" "$db" "$OUT/$suite" || rc=$?
  python3 -B - "$OUT/$suite/qualification.json" "$expected" "$rc" <<'PY'
import sys,json
q = json.load(open(sys.argv[1]))
if int(sys.argv[3]) not in (0,1) or len(q["rows"]) != int(sys.argv[2]):
    raise SystemExit("incomplete suite")
print("exit", sys.argv[3], q["status"], [r["flags"] for r in q["rows"]])
PY
}
replay_and_check_rows single 6 44 "$BAG" 7
```

在原始数据库中按记录时间和 ID 排序。从第一条消息起算，以秒指定断流结束点，同时移除 `[结束点−持续时间, 结束点)` 内的两路消息。按顺序复核 5 组已知存图退步，再检查 3 组较长和 3 组超长中断。每次只生成一个临时输入，检查程序实际加载库、恢复状态、首个输出和导出决定，并对成功导出的 `places.bin` 读取每个关键帧的 XYZ，按关键帧编号从导出日志关联时间戳。校验后临时地图和输入会自动释放。

```bash
mkdir "$OUT/production"
function run_outage_set() {
  local seconds=$1 end
  shift
  for end in "$@"; do
    ROS_DOMAIN_ID=58 taskset -c 6 python3 -B "$T/outage_replay.py" \
      --seconds "$seconds" --end "$end" --kit "$OUT/single/kit" --bag "$BAG" \
      --source "$PWD" --scratch "$M20_TMP_ROOT" \
      --result "$OUT/production/gap$seconds-$end.json"
  done
}
run_outage_set 6.8 180 130 157 179 181
run_outage_set 24 180 330 349
run_outage_set 45 337 90 218
python3 -B "$T/verify.py" --hashes --repeat "$OUT/production"
```

`--repeat` 直接读取 11 个新生成的 JSON，无需开发归档。它会核对输入、时序、写入决定和导出轨迹。构建不同会提示复核，更换编译链后需要检查实际加载的库。手工检查时将每组 JSON 的 `sequence`、`mask`、`wait`、`first_output_s`、`status`、`route_n` 和 `route_hash` 与 [正式程序对照](evidence/production.csv) 核对。对主动拒绝的组，检查错误原因、输出文件数和进程返回值。两份构建要分别核对库和配置。不同编译链可能产生浮点差别，摘要不同时需保留原始导出做逐帧复核，不能自动判定一致。拒绝写图时无轨迹摘要。

本轮先在诊断构建完成 5 组短断流、12 组故障对照和 3 组 45 秒中断，确认方向后才启动全面对照。生产程序的 11 组复核安排在耗时测试之后，避免干扰时延统计。诊断测试包含故意偏移位置与错误锚点，正式构建不包含该注入器。

## 其余回放和在线检查

```bash
replay_and_check_rows library 8-11 45 "$LIB" 1
replay_and_check_rows library-live 0-5 46 "$LIB" 1
replay_and_check_rows workstation 0-5 43 "$BAG" 5
```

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

## 复核在线内存

保留两版各自的官方工具输出根目录。每版需同时包含 workstation 下的 online-1 和 online-4、repeat1/online-1、repeat4/online-4、library-live/online-4。每次都需要同一轮的 `cpu.csv` 和 `observations.csv.gz`。设置 `OLD_OFFICIAL`、`NEW_OFFICIAL`，指定一个尚不存在的结果文件。

```bash
python3 -B "$P/memory_phases.py" "$OLD_OFFICIAL" "$NEW_OFFICIAL" "$OUT/memory.csv"
```

脚本以独立订阅端收到最后一个位姿的单调时间为界。末帧前的最大值包括启动阶段。末帧后的额外峰值可能含收尾、回环或存图，不能单独归因于某一个模块。若缺少原始输出，可检查 [分段记录](evidence/memory.csv) 和 [订阅记录](evidence/subscribers.csv) 的样本数和全程峰值是否一致。

在线主回放结束后，用同一轮原始日志对照两种计时方法。

```bash
python3 -B "$T/live_windows.py" "$OUT/library-live/online-4" "$OUT/live_windows.csv"
```

`kit_wall_count` 保留工具按系统时钟分窗的原始记录。零代表记录为零，空白表示该窗未报告。`arrival_count` 按播放器开始时的单调时钟和独立订阅端的收包时刻计算，排除头尾不完整窗口。两列时间基准不同，不能用一列替换另一列，也不能据此消除工具的复核提示。

## 如何解释附加压力试验

官方工具的固定掩码与附加的移位、断流和状态扰动分开统计。保留原始时间戳，以删去对应消息的方式构造缺失，在新进程中重新回放。对比时核对两版的 mask、输入序列及计数。不得从参考轨迹读取位置或姿态作为重定位先验。正式构建不包含强行改变位姿的注入代码。

- `paired.csv` 中 gate 为完整输入及六个标准删包输入。shift、extra、fresh、holdout 为 74 个已用于开发或复查的移位输入，组名沿用旧版，均来自同一录包。只对同样输出地图的组比较存图。保留拒绝和未恢复的组。
- long 采用 24 秒双传感器同时中断，end 和 near 采用 6.8 秒。以按 timestamp、id 排序的第一条消息的记录时间为相对原点，结束点见 loss 后的秒数。near 只看恢复后约 15 秒，不能用于判定整段地图安全。原始前端、重力里程计和优化后存图分开，严禁用存图结果替代实时输出。
- `post_gap.csv` 中 exact 保留原生共同时间戳。interpolated 只在参考时间间隔不超过 220 ms 时做线性插值，无外推、无空间对齐。按每个窗口独立计数，不能将无点计作零偏差。level_vs_map 跨越两个坐标表达，只作为辅助检查。

- unseen-rc、future-rc 和 blind-rc 是旧版 12、16、16 组附加移位。这一版与 74 组合并成 118 组，均为已知开发输入。另有 10+5+14 组同时断流。录包重复使用，不能按独立实机样本计算概率。
- `island.csv` 记录恢复与写回。`entry_s` 用完整输入原始轨迹估算，取断流后第一次回到断流前路线 3 m 范围内的时间。距离按 3D 位置最近邻计算，不能保证此时场景可见、位置真实或具备重定位条件。`since_entry_s` 只解释记录中的等待分布。算法不访问此参考。
- `tracks.csv` 对两版逐帧观测取时间交集。只要一侧重建子图就分段，参考轨迹取距采样 5 ms 内最近的原始位置，缺失时只允许在 220 ms 内插值。在同段内比较起点到各点的三维距离、相隔 50 个局部跟踪序号的弦长和整段刚体对齐后的 RMSE。刚体拟合不缩放，只用于离线评估，不能当作未来位置的预测。空栏无足够样本。`height_checks.csv` 保留非断流样本的高度检查和导出决定，`prior_max_m` 是旧版历史对照，不能作为地面真值。
- 沿用三组 45 秒双传感器断流，复用同一条路线。结果在 `extended.csv`，不计入原 154 组。以 `Gravity odometry` 首帧、第五帧和后续样本测量可信输出。状态解除等待与实际输出等待分开统计。逐帧子图和拦截原因分析需要开发期诊断日志，标准工具回放和十一组正式断流复查可单独执行。

可以从只读的 M20 Pro 数据库与工具生成的掩码复查所有 118 个移位输入，包含两个各 16 组的追加试验。对消息按 timestamp、id 排序，分别在雷达和 IMU 自己的样本序列中把原缺测位置提前 N×10 和 N×200 个样本，N 取文件名中 early 后的数值。未改动消息时间或回卷至末尾。下列命令检查删除集合的摘要、删除数量、逐时间戳保留标志和跨组唯一性，只读取索引，不复制点云。该检查不能代替算法回放。

```bash
python3 -B "$T/../v178/check_shifted_inputs.py" "$BAG" "$OUT/single/kit"
```

## 开发归档交叉检查

可选步骤。需要两个版本的诊断日志和 `*.xyz.csv.gz`，以及 Python 3 和 NumPy。将 `RC1` 和 `RC2` 分别设为包含 gate、long、end 等子目录的路径。下列命令从已有文件重算接缝和导出结果。检查表里的哈希相等仅覆盖时间及 XYZ，不代表姿态、点云和场景具有同样的准确度。

```bash
python3 -B "$T/seam_check.py" "$RC1" "$RC2" "$OUT/seam.csv"
python3 -B "$T/prod_check.py" "$RC2" "$OUT/production" "$OUT/production.csv"
python3 -B "$P/rollback.py" "$RC2" "$OUT/rollback.csv"
```

开发归档和大体积点云未打包。更多诊断数据依赖及跑法见 [rc1 复核说明](../v181/REPRODUCE.md)。旧版运行库、版本清单和 `evidence` 不能用于代替本版。需要比较旧版时，请使用各自的独立构建和相应脚本。

## 地图交接和回滚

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

在已有 v1.80.0-rc1 基线的本地仓库中用 `git bundle verify "$BUNDLE"` 检查增量包。若只保留了基线，使用 `git fetch "$BUNDLE" refs/tags/v1.81.0-rc2:refs/tags/v1.81.0-rc2` 导入本地标签。包内不含录包、编译缓存或地图。验明标签和运行清单后，在单独目录恢复，保留当前工作树。

```bash
git worktree add --detach "$OUT/baseline" v1.80.0-rc1
git worktree add --detach "$OUT/candidate" v1.81.0-rc2
```

分别构建并核对加载库。代码退回不会改变地图登记状态。按上节核对待用地图，勿混用不同版本的中间文件。

ARM64 和 M20 仍需在指定设备上独立构建、检查 USB / 网络时间、CPU 限频和传感器外参，再做隔离的录包复测与现场验收。离线回放结果无法替代这些步骤。
