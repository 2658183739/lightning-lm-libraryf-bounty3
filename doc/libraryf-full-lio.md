# LibraryF 逐帧定位复核

## v1.29.0-rc1 复核说明

本轮沿用下方的隔离回放命令，建议单独使用空输出路径，例如 `/tmp/lf-129-01`。执行前确认当前检出的版本、加载的共享库以及地图摘要。建议先跑 `scripts/libraryf_tests.sh` 和 `scripts/libraryf_deploy.sh --verify`。本轮测试使用逐帧 LIO，NDT 上限仍为 5 Hz，单核降频组单独计算。

1. 在正常录包上核对输出数量与非递增时戳。按发布相邻时间戳计算 dt。连续段平移阈值为 `clamp(3.2 × dt + 1.6 × max(0, dt − 0.10), 0.025, 0.80)` 米，旋转为 `max(0.025, 3.5 × dt)` 弧度。间隔超过 0.50 秒后单独核查重获位置时的跳变。
2. 用 `Bounded map output` 复原限幅前的估计，分开比较原始估计与发布位置。检查连续限幅时长、误差积分和最坏偏差。仅看相邻步长会漏掉跟随滞后。
3. 仅在离线或隔离的回放网络内注入断流。对照请求、确认、首条有效输出及过期预测停发时间。真实机器人需先验证下游在定位失效、停发和恢复时的处理。
4. 在线比较应固定录包、地图、QoS、亲和性、负载与初始条件。统计接收、更新、丢弃、首条输出、Pose/TF 间隔和错误。用单进程连续样本分析内存，记录 CPU 实际进展，并在包尾核对轨迹。

详见 [v1.29 结果、试验分支与局限](libraryf-v129-results.md)。本地证据包解压后执行 `python3 -X utf8 rescore.py` 可离线重算。

## v1.28.0-rc1 复核说明

在已完成 Release 构建的 Linux 仓库根目录执行。以下测试面向工作站，使用隔离的本地 ROS 域，替换录包、地图、CPU 与输出目录。输出目录必须尚不存在。

```bash
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=71
bash scripts/libraryf_tests.sh
bash scripts/libraryf_deploy.sh --verify
bash scripts/libraryf_full_lio/replay.sh "$PWD" /data/libraryf/libraryf_0.db3 /data/saved-map /tmp/lf-128-01 7
```

回放器会加载同目录的 `pilot.sh` 和 `full-lio.yaml`。逐帧模式不主动跳过激光里程计输入，NDT 上限仍为 5 Hz。单进程直接启动时，在子 shell 中执行 `source scripts/libraryf_full_lio/pilot.sh`，再运行带 `--global_init` 的定位器。脚本启用 `LF_EXPERIMENT_LOAD_BUDGET`。按变量是否存在判断的功能开关需要用 `unset` 关闭，写 0 依然存在。需要完整对照时使用独立的旧版编译目录。

核查 `Automatic relocalization requested` 与 `confirmed` 是否成对出现，同时统计无位姿时长、原始时间顺序和恢复后的偏差。`Pausing stale global pose` 表明主动暂停过期预测。`Bounded map output` 后保留限幅前的位姿。录包中断时健康审计仍会报错，不能通过清除告警把故障注入计作无故障通过。避免在机器人运行中进行断流测试。

[完整对比](libraryf-v128-results.md) 包括三轮内存记录、两个断流录包、两个跨版本地图与两种困难位置参考。

## 历史版 v1.26.0-rc1

适用版本为 v1.26.0-rc1。以下命令在 Linux 离线工作站、已编译仓库根目录执行。测试使用 ROS 2 Humble、SQLite3 单文件录包和完整地图，建议使用与测试一致的 Release 构建。请将示例路径、逻辑核序号和空闲 ROS 域编号换成本机值。压测进程会占用一颗逻辑核，不要在运行机器人的设备或生产 ROS 域上执行。

## 首先核对同一份输入

```bash
source scripts/setup.bash
bag=/data/libraryf/libraryf_0.db3
map=/data/saved-map
cpu=7
tools=scripts/libraryf_full_lio
bash "$tools/replay.sh" "$PWD" "$bag" "$map" /tmp/lf-once "$cpu"
```

必须使用新的输出目录，且位于输入地图之外。脚本复制地图，检查运行前后的地图与二进制摘要，核对 SQLite 中两路消息总数、停止状态、日志错误、位姿有效性和时间顺序，并在定位进程峰值 RSS 超过 430 MiB 时返回非零。保存 `console.log`、`tum.txt`、`test.yaml`、`timing.txt` 和校验记录。普通回放需要 GNU time。比较版本时使用同一地图、同一录包、同一套 `full-lio.yaml` 与 `pilot.sh`，在相同 CPU 上分次运行。若两版 TUM 相同，`cmp` 应返回 0。

本配置的 `skip_lidar_num` 为 0，`max_frequency` 为 5.0。旧时间戳、无有效点、初始化等待均会使更新数小于接收数。逐帧处理不保证每条输入都产生定位输出。脚本统计单个节点的进程峰值，工作站上其他进程和内核页缓存另计。工作面积、活跃地图分块、运行库和线程数变化都会改变结果。

## 多次换图或重新开始录包时的内存

```bash
bash "$tools/replay.sh" "$PWD" "$bag" "$map" /tmp/lf-observe "$cpu" --observe 6
bash "$tools/replay.sh" "$PWD" "$bag" "$map" /tmp/lf-sessions "$cpu" --sessions 6
cmp /tmp/lf-observe/tum.txt /tmp/lf-sessions/tum.txt
```

在 Linux + glibc 环境中，用 CMake Unix Makefiles 的原构建参数编译独立离线进程，反复跑同一张图和同一包。两种模式均校验每轮轨迹摘要一致、累计收包量和进程峰值。`--observe` 沿用分配器默认回收时机。`--sessions` 在每轮录包、回调和定位对象全部销毁后调用一次 `malloc_trim(0)`，将可归还的空闲堆页交还系统。该操作影响整个进程，可能引起后续分配开销。严禁在高频处理路径或仍有实时任务的进程中调用。此选项只用于离线反复加载，在线节点和单次定位不会触发。

查看 `lifetime.tsv`，按同一阶段比较各轮 RSS、匿名页和进程峰值，单位为 KiB。glibc 2.33 及以上另记 `mallinfo2` 的三个以字节计的字段。`destroyed` 到 `trimmed` 的 RSS 差是该次回收前后的观测值，不能解释为泄漏大小。`sessions.sha256` 保留每轮摘要。`tum.txt` 为首轮轨迹副本，`counts.txt` 前两项为所有轮次的接收数，最后一项为单轮输出点数。

## 连续一小时

```bash
bash "$tools/replay.sh" "$PWD" "$bag" "$map" /tmp/lf-hour "$cpu" --hour
```

从默认 nice 0 的终端运行。一个定位进程以 nice 15 与一个默认优先级的计算进程同核运行。按单调时钟持续 3,602 秒后（为逐秒采样留出余量），脚本终止自己启动的竞争进程，等待定位自然读完，期间不暂停、不重置、不重复输入。若录包过短或竞争进程提前退出，本次不通过。`process.jsonl` 逐秒记录 RSS、匿名内存、历史高水位、线程、文件描述符、CPU 时间、进程优先级和文件大小。`result.json` 中的 `contended` 是竞争持续时间，`duration` 包含读完尾段和退出。该测试考察 CPU 争用下的资源和结果完整性，离线读取不会产生 DDS 丢包。实时输出和实机热状态须另测。

## 在线收包抽查

```bash
LIBRARYF_REFERENCE_MAP="$map" LIBRARYF_REPLAY_QOS=best_effort \
  bash scripts/libraryf_replay.sh /data/office /tmp/lf-be 10 71 2
LIBRARYF_REFERENCE_MAP="$map" LIBRARYF_REPLAY_QOS=best_effort LIBRARYF_PLAYER=cli \
  bash scripts/libraryf_replay.sh /data/office /tmp/lf-cli 10 72 2
```

用与在线录包相符的地图替换 `$map`。编译期能找到 `rosbag2_transport` 时，best_effort 回放可使用 `bin/libraryf_player`。它保留原话题、QoS、缓存大小和暂停启动流程，结束后等待一秒，再销毁发布者。缺少该工具或显式指定 `LIBRARYF_PLAYER=cli` 时使用 ROS CLI。两倍速默认 reliable，命令中显式覆盖只为检查 best_effort。以 `loc/player-mode.txt` 为准。该缓冲不会补发、插帧或改时间戳，也无法确保网络传输一定成功。

请同时查看 `loc/audit.json` 中的 `sensor_headers`、`failures`、`review`，以及 `loc/lidar.ns` 和 `loc/imu.ns`。丢失、重复或顺序变化要按原样记账。以接收端时间戳序列逐条相等判定传输完整。初始化期间出现 NDT 拒绝仍须复核，不能把输入完整等同整项验收通过。

## 数据结构回归

```bash
python3 "$tools/test_build.py" build/lightning /tmp/lf-index-check
python3 "$tools/test_build.py" build/lightning /tmp/lf-epoch-check epoch
```

此命令需使用 CMake Unix Makefiles 构建产物，复用定位程序的编译与链接参数。测试将分四块加载的 NDT 统计量与原始双精度累加比较，核对紧凑索引与 PCL 的最近邻结果、体素顺序、空输入和非有限输入。独立测试不会修改已编译节点。

同一录包的建图轨迹只能作为地图一致性参考。若要测绝对精度，需要独立标定真值或外部测量。ARM64 目标板的内存、时延、温度和长期收包仍需现场验证。

## 位姿图时间戳

位姿图为每个实例保存最近的雷达定位时间，调用 `Reset()` 时清除。上面的 `epoch` 测试启动两个独立实例，特意注入一次同一会话内的倒序数据，应看到一次时间回退拒绝，接着接受顺序数据和重置后的首帧。连续复测还需核对程序退出时的错误数。仅看 TUM 文件无法发现位姿图内部的误拒。
