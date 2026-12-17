# LibraryF v1.16.0-rc1 本地回放报告

2026-12-16 · Ubuntu 22.04 / WSL2 · ROS 2 Humble · x86-64 · 14 个逻辑 CPU，约 15 GiB 内存

建议作为下一次 M20 协测候选，保留 v1.15 作为回退点。四项改动都进入了代码。实测收益主要在定位的负载适应、混合走廊和完整建图 CPU 开销。PR #7 的完整建图速度和部分场景精度仍领先。所有结论仅覆盖下列本地测试，未获官方验收。

## 版本和改动

- 基线 `v1.15.0-rc1` 为 `3cf5227`。`c0a609f` 引入关键帧分块、定位调度和动态墙面判断，`ee8563e` 调整迟到点计算与低支撑起步，`b42c7df` 固定首次插入前的判断。下表的 Z 指最后一次代码提交，X、Y 指前两个中间版本。发布标签还包含核验材料。
- 对照为本地冻结的 [PR #7](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/pull/7) 源码 `1c8dd0e500cdacf43aec1d6c194500a0d9e8decd`。不假定远端始终不变。各版本独立编译。`matched` 公用 M20 YAML，另给 PR 测试 `corridor` 精细配置。每个版本使用自己的运行时实现。
- **建图开销**。按 256 点分块整理字节平面，512 KiB 以内复用线程局部 zstd 上下文。栅格投影共享一次解码，近邻查询按 32 点分块，迟到扫描按 128 点并行只读查询、按原序汇总。保留无 zstd 路径和原来的时序、支撑检查。
- **定位调度**。积压时立即减载，降回中档或常规档分别要求连续 3 或 6 次同时满足条数和字节限制。匹配失败后解除节流。中档最小匹配间隔缩至 0.30 s，重载保留 0.50 s。
- **混合场景**。起步连续两帧出现对墙或仅保留 512 至 2047 点时，在首次插入前提高采样密度。运行时连续三次发现对墙后启用细采样，连续八次未发现才退出。保留已有地图分辨率。涉及近期平行墙的远距离回环增加接近量检查。这一规则仍可能误判或漏掉真实回环。
- **轻载输出间隔**。跟踪正常、粗滤波保留不足一成时先试 0.20 m，若支撑仍不足再用 0.10 m。始终保留恢复路径。详见[触发条件](../../../doc/implementation.md#libraryf-adaptation)。

## 完整 LibraryF 建图

同轮三进程共用 CPU 6–13，分别处理 11,098 帧雷达和 213,167 条 IMU。`zfinal.json` 记录本轮，`final.json` 是另外一轮四进程的中间版测试，不能混合计算加速比。耗时取应用停止行的整秒，CPU 和峰值常驻内存取 GNU time。系统调度和同机其他测试会影响计时。三者告警及错误均为零。

| 版本和记录 | 用时 s | CPU s | 峰值 MiB | 常规 LIO 更新 | 图关键帧 | 导出位姿 |
|---|---:|---:|---:|---:|---:|---:|
| v1.15 old3 | 257 | 487.67 | 558.86 | 10,903 | 718 | 3,251 |
| v1.16 z2 | 237 | 441.28 | 546.37 | 10,903 | 718 | 3,251 |
| PR #7 same4 | 206 | 414.51 | 565.47 | 11,093 | 718 | 718 |

相对 v1.15，用时减少 7.8%，CPU 减少 9.5%，峰值减少 12.49 MiB。相对 PR #7，用时仍多 31 秒，CPU 多 26.77 秒，峰值少 19.10 MiB。三者导出内容量有差别。此前中断的 z1 未作为完成样本。

- v1.15 与 v1.16 的 17 个地图文件、额外两份 PCD 和导出时间序列的逐项摘要相同。地图摘要前缀 `174dd2376c48`。保留了 191 帧通过支撑检查且实际融合的迟到扫描。它们单独计数，不能加到常规更新上宣称追平，也不能说原始时间戳回退消失。
- 沿用 v1.14 的 16 组固定窗口，共 2,773 个样本。Z 与 v1.15 的相对误差 P95 均为 10.64 cm，PR 为 1,480.88 cm。该基准来自已有路线估计，存在同源偏差，只用于回归排查，不能推断真实定位精度。详见 [v1.14 复现说明](../v114/REPRODUCE.md)。
- 关键帧微基准见 `ab-o.txt` 和 `ab-y.txt`。Y 与 Z 使用同一编解码实现。每种点数和布局取 10 个分批平均值的中位数，单位 μs。2,048 点去畸变云写入/读取约 69/27 → 52/20，26,000 点约 1,679/589 → 1,601/577。12,000 点质心云反而由 197/82 增至 333/162，12,000 点去畸变云读取由 270 增至 279。整程收益包含多项改动，不能都归于压缩。

## Office 在线定位与压力复测

同一份冻结地图、同一 YAML、同一 10 Hz 输入、2 倍速播放。节点和 0、6 或 10 个持续计算的 Python 进程绑定逻辑 CPU 1–4，逐个回放。回放器和观察器没有相同的绑核限制。四个逻辑 CPU 不能代表 M20 的处理器。地图来自已有建图结果，这里检验同图定位的鲁棒性。记录包括进程实际加载的库、传感器计数、地图使用前后摘要和节点 VmHWM。坏记录按仓库原有 pose/TF 审计计算，间隔取观察端两个流中最大的墙钟间隔。

| 负载 | 版本与记录 | 接受匹配 | 配对数 | 坏记录 | 队列溢出事件 | 最大间隔 ms | 峰值 MiB | 审计 |
|---|---|---:|---:|---:|---:|---:|---:|---|
| 0 | v1.15 oref | 204 | 8,024 | 0 | 0 | 110.96 | 211.26 | REVIEW |
| 0 | v1.16 nfinal | 204 | 8,024 | 0 | 0 | 78.83 | 206.78 | REVIEW |
| 0 | PR pref3 / pref4 | 203 / 202 | 7,958 / 7,924 | 12 / 14 | 0 / 0 | 84.39 / 115.53 | 208.13 / 211.61 | FAIL |
| 6 | v1.15 om1 | 147 | 8,023 | 0 | 0 | 202.87 | 221.33 | REVIEW |
| 6 | v1.16 nload | 156 | 7,989 | 0 | 0 | 203.39 | 232.39 | REVIEW |
| 6 | PR pm3 / pm4 | 127 / 127 | 3,238 / 3,310 | 12 / 16 | 219 / 220 | 298.81 / 358.98 | 330.95 / 330.25 | FAIL |
| 10 | v1.16 nmax / nrepeat | 140 / 175 | 8,024 / 7,991 | 0 / 0 | 0 / 0 | 276.99 / 200.61 | 249.25 / 214.73 | REVIEW |
| 10 | PR ppeak2 / pmax | 100 / 135 | 2,621 / 3,520 | 16 / 10 | 247 / 211 | 377.48 / 278.94 | 332.49 / 329.62 | FAIL |

- 六进程干扰下，v1.15 → Z 切档 52 → 34，减少 34.6%。匹配多 9 次，但峰值多 11.06 MiB，最大间隔多 0.52 ms，配对数少 34。十进程两轮切档 21 和 26 次。切换仍然存在。
- 同一实现对照自己的轻载结果，只比较共同传感器时刻。Z 六进程位置差 P95 为 3.95 cm，十进程两轮为 4.36 和 4.03 cm。共同时间覆盖率分别约 99.53%、99.95%、99.56%。输出减少的算法在这一统计下可能漏掉最差的区段，故需结合配对数量阅读。这些数值不代表外部真值误差。
- Z 各档均收到 452 帧雷达和 8,301 条 IMU。全局初始化前有 23 条 NDT 拒绝记录，初始化后为零。保留原始 REVIEW。PR 的 FAIL 来自本仓库审计规则，不能外推官方判定。早期 X 极限负载 `npeak` 仅收到 8,300 条 IMU，保留 FAIL。重复次数有限，不能排除再次漏收。
- 再用本目录的 `load.sh` 做独立轻载复查。`rechecknew` 和 `recheckpr` 分别完成 204、203 次匹配，峰值 206.82、210.88 MiB，最大间隔 65.39、73.33 ms，坏记录 0、12。状态仍为 REVIEW、FAIL。`recheck.json` 中的差值以 Z 为参考，不参与各自轻载一致性统计。

## 走廊与混合几何

按合成真值每秒取一点，1–70 s 共 70 个点，位置线性插值，三维 RMSE，单位 cm。主表只用图关键帧，另给全部导出位姿。A–I 取逐场景 RMSE 的算术平均，非汇总样本后开方。PR 匹配配置在纯走廊出现失跟，因此同时报告更强的精细配置。J–L 在中间版本调试时已看过，文件名 `blind` 只表示最早生成批次，不能算最终盲测。

| 测试 | v1.15 | Z | PR 同配置 | PR 精细 | Z 全部位姿 | PR 精细全部位姿 |
|---|---:|---:|---:|---:|---:|---:|
| 纯走廊 A–I 平均 | 7.57 | 7.57 | 5,062.21 | 20.87 | 7.04 | 20.87 |
| 房间与走廊交替 | 30.53 | 10.44 | 32.06 | 17.28 | 10.01 | 17.28 |
| 混合 J | 76.55 | 22.66 | 79.91 | 19.16 | 22.31 | 19.16 |
| 混合 K | 50.37 | 14.37 | 39.18 | 17.63 | 14.05 | 17.63 |
| 混合 L | 29.68 | 7.09 | 31.12 | 17.63 | 6.44 | 17.63 |

- A–I 九组地图文件均与 v1.15 相同，逐组均优于 PR 精细配置。四个混合场景中 Z 胜三组，J 落后 3.50 cm。K 用全部位姿计分时中间版 Y 为 5.17 cm，Z 为 14.05 cm，仍有回退。
- 基础混合场景在建图开始前触发一次低点数判断，随后在第 100、272、374、545、581 帧切换墙面状态。完整 LibraryF、Office、前后楼梯均未出现这些切换或低点数触发日志。样本有限，不能证明所有真实场景都能正确判断。
- 命名对照见 `graph-*.json` 和 `full-*.json`。`z/o/b/p` 分别代表 Z、v1.15、PR 同配置与精细配置。基础混合场景使用 `znew/xold/xpr/xfine`。

## 回归项和部署边界

- 5 Hz 配置用 Office 的原始 10 Hz 包按 1 倍速输入。建图和定位各收齐 452 / 8,301 条消息，各有 198 次 LIO 更新。重复保存和定位后的地图摘要一致。匹配 172/172，配对 7,646，坏记录 0。两个阶段都保留 REVIEW。此项不覆盖原生 5 Hz 传感器或实机长时间运行。
- M20 前后楼梯导出长度 7.093 / 7.094 m。MID360 额外楼梯为 6.191 m，与 PR 的导出时间摘要相同，最大关键帧间隔 5.70 s。Rose 路线 190.50 m，最大间隔 6.50 s。两条路线都无运行时错误。未获得外部真值，不能仅凭导出长度和日志认定楼梯绝对轨迹过关。
- Python 三组测试 16 + 2 + 3 项，C++ 采样/策略测试，zstd 和无压缩库两种布局的九档点数往返检查，x86-64 部署检查均通过。ARM64 完成七个目标文件交叉编译及 QEMU 部分策略测试，尚未完成 ARM ROS 全链路链接与上机检查。
- 仍需实机检验冷启动和重复全局定位、走廊出入口、楼梯、长时温升、内存、地图反复保存与恢复。应记录首次有效位姿、消息完整性、积压、重新收敛和实际时间回退。未完成这一步前，不用本报告替代实机验收。

## 复现

在源码根目录执行。只查现有记录需要 Python 3。`check.py` 按 LF 规范化核对维护文件和精选记录，重算文件清单摘要并检查对照条件。原始地图和数据包须自行准备，离线核验无法由摘要重建原始输出。

```bash
python3 submission/libraryf/v116/check.py
```

重跑需要已编译安装的两套 ROS 2 Humble 工作区、GNU time、NumPy、SciPy、PyYAML、Fast DDS 和数据。使用空输出目录和空闲的本机 ROS 域。压力脚本会持续占用 CPU，仅限隔离工作站。数据路径和依赖路径按本地替换。对照完整用时还需另备已编译的 v1.15 目录，三条命令在同一 CPU 集合中并发执行。

```bash
source /opt/ros/humble/setup.bash
source scripts/setup.bash
V=$PWD/submission/libraryf/v114
S=$PWD/submission/libraryf/v116
D=$(mktemp -d "$HOME/libraryf-116.XXXXXX")
export PYTHONPATH="$V/..:$V/../v14/windows:$V/../v14/tools:$PYTHONPATH"
export PR_SOURCE=/path/to/pr7/source PR_BUILD=/path/to/pr7/build
export PANGOLIN_PREFIX=/path/to/pangolin
export OPENBLAS_NUM_THREADS=1
DB=/path/to/libraryf_0.db3
OLD=/path/to/v115
OFFICE=/path/to/office
bash scripts/libraryf_tests.sh
bash scripts/libraryf_deploy.sh --verify
bash "$S/key-test.sh"
taskset -c 6-13 bash "$V/run.sh" ours "$PWD" "$DB" "$D/z2" matched & a=$!
taskset -c 6-13 bash "$V/run.sh" pr "$PR_SOURCE" "$DB" "$D/same4" matched "$PR_BUILD" & b=$!
taskset -c 6-13 bash "$V/run.sh" ours "$OLD" "$DB" "$D/old3" matched & c=$!
wait "$a" && wait "$b" && wait "$c"
python3 "$V/evidence.py" "$D/zfinal.json" "$D"/{old3,z2,same4}
python3 "$V/road.py" score "$DB" "$V/baseline.npz" "$V/pairs.json" "$D/roads.json" "$D"/{old3,z2,same4}
```

生成相同几何与噪声设置。`make-corridors.sh` 的 A 为 `corridor`，B–I 为 `blindB` 至 `blindI`。混合场景包括 `rooms` 与 `roomsJ` 至 `roomsL`。下例演示混合场景的三个入口。数据库容器元数据可能因 ROS 版本而变化。

```bash
mkdir "$D/plain" "$D/mixed"
bash "$S/make-corridors.sh" "$D/plain"
bash "$S/make-rooms.sh" "$D/mixed"
bag="$D/mixed/rooms/rooms_0.db3"
bash "$V/run.sh" ours "$PWD" "$bag" "$D/znew" matched
bash "$V/run.sh" pr "$PR_SOURCE" "$bag" "$D/xpr" matched "$PR_BUILD"
bash "$V/run.sh" pr "$PR_SOURCE" "$bag" "$D/xfine" corridor "$PR_BUILD"
python3 "$V/synscore.py" "$D/graph.json" --graph-only "$D"/{znew,xpr,xfine}
python3 "$V/synscore.py" "$D/full.json" "$D"/{znew,xpr,xfine}
```

定位使用 v1.14 准备的同一份 Office 地图。换地图须重跑所有版本，单独成组。下例的审计退出码 0、2、1 分别代表通过、需复核、失败，运行中断也可能返回 1。先核对是否生成了 `loc/audit.json`，不要跳过失败项。每次比较前核对地图前后摘要、运行配置、实际动态库和传感器计数。压力复测请使用新目录和新域。

```bash
export LIBRARYF_APP_CPUS=1,2,3,4
export LIBRARYF_REFERENCE_MAP=/path/to/frozen-office-map
domain=71
for model in new pr; do
  for workers in 0 6 10; do
    domain=$((domain+1))
    out="$D/$model-$workers"
    rc=0
    MODEL="$model" bash "$S/load.sh" "$OFFICE" "$out" "$domain" "$workers" || rc=$?
    echo "$model $workers audit=$rc"
    test -s "$out/loc/audit.json" || exit 1
  done
  python3 "$S/online.py" "$D/$model.json" "$D/$model-0" "$D/$model-6" "$D/$model-10"
done
unset LIBRARYF_REFERENCE_MAP
LIBRARYF_FINAL_SAVE=1 bash scripts/libraryf_replay.sh "$OFFICE" "$D/five" 5 81 1
```

本目录的 `evidence` 收录关键结果。完整日志、现场驱动脚本、运行时配置和输出 CSV 另存本地证据包，原始包、点云地图和二进制不随包分发。驱动脚本保留本机绝对路径用于溯源，复测请用上述入口。
