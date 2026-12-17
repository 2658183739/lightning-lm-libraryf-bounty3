# M20 Pro 上的 LibraryF 建图、保存和复定位

本模式用于[云深处开源悬赏 3](https://developer.deeprobotics.cn/community/t/3-15-000-libraryf/338)的实机协测。正式结论由云深处在新路线验收后给出。下面的命令只接收传感器、建图、保存和定位，不发送运动指令。现场操作员负责设备、路线及停机。先在工作站回放，通过后再由现场人员决定是否上机。

## v1.25 回放复核

- 使用同一录包、地图和 CPU 配额，分别记录 5 Hz 常速和 10 Hz 双倍速。双倍速回放默认使用 reliable。检查传感器头序列、首个有效定位时间以及 pose 和 TF 的接收间隔，保留缺帧、警告与失败轮次。上机前按现场传感器支持的 QoS 连接。
- 在 `details.*` 里查找 `Tracking innovation checked`。这是低运动量下对大幅校正的一次复核，日志记录平移差、预测位姿得分及原匹配得分。检查前后相邻扫描和地图，留意持续校正、初始化失败和快速运动。轨迹平滑程度和真实位置误差需要分别核对。
- 完整保存后检查进程退出码，在空目录重新加载地图并复定位。比较同输入、同构建选项下的索引、分块、压缩点云和轨迹。可用 `/usr/bin/time -v` 记录整个建图进程的峰值 RSS，包含写盘阶段。保留足够磁盘空间，写入异常时请弃用该次不完整地图。
- 主机上先执行下面的部署检查。工作站离线压力测试用的占核进程只用于本地实验，请勿在机器人运行这些负载。

## 部署检查和运行记录

在全新的目标机源码目录，先加载同一套 ROS 2 环境。准备依赖时也要使用机载配置。以下命令只检查已有依赖、编译本地源码并复核运行环境。

```bash
export LIBRARYF_TARGET_ARCH=arm64 LF_NO_OPENCV=ON LIBRARYF_STRICT_TBB=1
bash scripts/install_dep.sh --check
bash scripts/libraryf_deploy.sh --check
bash scripts/libraryf_deploy.sh --build
bash scripts/libraryf_deploy.sh --verify
```

需要从离线目录安装依赖时，在同样的环境下使用 `bash scripts/install_dep.sh --offline DEB_DIRECTORY`。保留 C++17 编译器、TBB 开发包、动态库和可写的源码目录。`--verify` 也会编译并执行一个临时探针。每次切换系统、架构或 ROS 发行版都使用独立的干净目录，避免沿用工作站的二进制和 CMake 缓存。

部署脚本默认使用上述无 OpenCV 和严格 TBB 设置。无窗口配置仍支持动态多边形和 PGM 栅格保存，显式请求 2D 预览会返回错误。需要预览时在独立桌面目录使用普通编译入口，或显式设置 `LF_NO_OPENCV=OFF` 并检查 TBB 依赖。若同一程序同时加载多个 TBB 主版本，脚本会尝试用 `readelf` 列出直接依赖它们的库，然后停止。检查 OpenCV、VTK、PCL 和 ROS 环境，统一依赖后重建。禁止跨主版本软链接。

构建前与加载本地 ROS 环境后，探针分别执行 65536 项并行计算、区域边界判断和 PGM 字节检查。部署检查还会核对目标架构、工作区及已安装的共享库，并逐个检查四个程序的动态依赖，强制解析延迟符号后加载 `--help`。依赖检查和加载每项限时 15 秒。通过后仍须在目标机上验证传感器、地图读写和持续复定位。

在装有 QEMU 的 Linux 工作站可选执行 `bash scripts/libraryf_tests.sh --arm-smoke CROSS_SYSROOT TBB_PACKAGE_ROOT`。第一个目录为解包后的 Ubuntu 交叉工具链，含 `usr/bin/aarch64-linux-gnu-g++` 和 `usr/aarch64-linux-gnu/lib`。第二个目录需同时解包同一发行版的 ARM64 libtbb-dev 和运行库。分别运行两次可测试 Focal 的 libtbb2 与 Jammy 的 libtbb12。此测试只覆盖独立组件，使用工作站 Eigen 头文件，可用 `EIGEN_INCLUDE_DIR` 指定路径。

使用已有 M20 LibraryF 配置执行 `bash scripts/libraryf_deploy.sh --sensors /path/to/settings.json`。三秒预检分别检查发布端、两路时钟、最新数据年龄及雷达逐点时间。查看 `point_clock.samples` 的前三帧，每帧至多抽 512 点。要求 x、y、z 和 intensity 为 FLOAT32，timestamp 为绝对秒 FLOAT64。单帧至少 100 点且至少 80% 在消息头前后 350 ms 内，两端各剔除约 1% 后跨度至少 15 ms。没有一帧符合便会拦截。若只有部分符合，先检查各帧错误与驱动配置。抽检通过无法证明两路传感器硬件同步。

全局初始化继续检查竞争位姿、缺失扇区和至少三次独立确认。前两次候选均高置信且领先时，第三次搜索的最小间隔由 350 ms 缩短至 180 ms。最终配准相对于首帧和最近确认的运动预测都必须小于 1 m 和 10°，否则丢弃这组种子，等待新的候选。静态地图复用启动阶段的 NDT 目标，动态地图保留刷新。手动初始位姿流程保持原有行为。检查定位日志时分开统计初始化之前和之后的拒绝次数，保留 REVIEW 标记。

初始化日志中 `tried` 是本次尝试的地点数，`shortened=1` 表示提前停止。第三次确认对应的搜索应为 `exhaustive=1 shortened=0`。若重复走廊中前两次确认不稳定，用 `export LF_EXPERIMENT_FULL_PROPOSALS=1` 重跑同一段，结束后用 `unset LF_EXPERIMENT_FULL_PROPOSALS` 恢复默认。设置为 0 仍会启用完整搜索。减少候选尝试会减少失败日志，单凭拒绝次数无法判断初始位置是否正确。

定位日志中 `Late lidar` 的 `input` 是原始点数。`guaranteed=1` 表示已满足最坏情况下的支持要求，这时 `checked` 和 `supported` 是实际处理部分的计数，不宜用来估计整帧的支持率。请分别记录位姿与 TF 的到达间隔、首个有效位姿的传感器时间和峰值常驻内存。单工作线程的定位与建图均允许 glibc 保留更多缓冲区，内存紧张时尤其需要在目标机上复测。

工作站隔离回放会等待雷达和 IMU 的连接连续稳定，并在恢复播放前复查心跳。若超时，先排查同域重复发布者、QoS 和系统负载。此握手只用于配套回放脚本。审核结果出现 `REVIEW` 时，分别核对接收计数、初始化候选被拒、迟到点云、轨迹间隔和跳变，再决定能否进入下一阶段。

在另一个终端查找目标进程，核对完整路径后输入节点自身的 PID。采样持续 60 秒，建议在建图、保存和重新定位阶段分别留一份记录。

```bash
ps -eo pid,args | grep -E '[r]un_(slam|loc)_online'
read -r -p '节点 PID ' node_pid
python3 scripts/libraryf_health.py "$node_pid" --seconds 60 > "health-$node_pid-$(date +%s).json"
echo "$?"
```

脚本只读取 Linux 进程和系统计数器，约每秒采样一次。退出码 0 表示该进程存活到采样结束且可读的内存事件中未发现新增 OOM。平均 CPU 用核数表示，RSS 为采样峰值，可能遗漏瞬时尖峰。温度和 cgroup v2 内存事件若显示 `null`，表示没有读到数据。温区和内存组可能由多个进程共享。节点提前退出、PID 被复用或出现 OOM 时应检查 JSON 和系统日志。采样结果不能替代轨迹、延迟和丢帧检查。

<a id="soak"></a>

### 已有定位进程的一小时监测

先按下文部署，再在现场已获准的定位测试中使用。脚本只观察本工作区的定位节点。不会启动定位、发布消息、控制机器人或结束进程。另开终端，加载同一套 ROS 环境，进入源码根目录。等到轨迹已落盘，核对实际节点 PID、日志和轨迹都属于同一轮。示例沿用第 3 节日志名。

```bash
source scripts/setup.bash
ps -eo pid,args | grep -E '[r]un_loc_(online|offline)'
read -r -p '定位节点 PID ' node_pid
run="$(sed -n 's/^LibraryF launch record: //p' data/m20_run001-loc.log | tail -1)"
out="data/soak-$(date +%Y%m%d-%H%M%S)"
test -n "$run" && test -s "$run/traj.tum" &&
  bash scripts/libraryf_soak.sh "$node_pid" "$run/traj.tum" "$out"
echo "$?"
```

- 默认原生 ARM64，先复查 ROS、ELF、TBB 和本工作区程序。进程须持有这份非空轨迹，输出目录必须全新。用工作站模拟时显式加 `--workstation`，结果会标明架构。离线录包须有足够的实际运行时长，采样按墙钟计。
- `LF_SOAK_SECONDS` 默认 3600 秒，`LF_SOAK_WARMUP` 默认 300 秒，计入总时长。每秒采样。轨迹有写缓冲，`LF_SOAK_STALL` 默认允许 30 秒未增长，不能代替话题频率或到达间隔审计。开始前根据实际刷盘周期选定界限。
- 依现场资源预算设置 `LF_SOAK_RSS_MIB`、`LF_SOAK_GROWTH_MIB` 和 `LF_SOAK_TEMP_C`，分别限制总驻留内存、相对预热终点的最大采样增量及可见温区中的最高温度。未设的项目不判限。要求温度时缺读会失败。温区和 cgroup v2 可能不可见，`null` 表示缺测。cgroup 事件也可能来自同组其他进程。
- 保留 `preflight.log`、`manifest.txt`、`samples.jsonl`、`health.json` 和节点日志。预检失败查前两步输出。采样意外中止时保留已写的行，缺最终报告不算完成。脚本非零退出、轨迹未增长、进程退出、超限或 OOM 均需排查。监测仅记录，现场人员负责处置。
- 一小时后按第 3 节另审计位姿、TF、输入序列、告警和地图哈希。记录跨图块、静止重启、楼梯和重复走廊的实际位置，复测热机后的首定位。比较预热后各时间段内存与文件描述符走势。仅凭 `ok=true` 无法认定定位正确、无泄漏或整机达标。

## 1. 工作站用录包演练

用 Ubuntu 22.04 和 ROS 2 Humble，依照 [README](../README.md) 安装依赖，执行 `bash scripts/build.sh`，在同一工作区加载 `source scripts/setup.bash`。确认 `bin/run_slam_online`、`bin/run_loc_online` 和 `ros2 interface show lightning/srv/SaveMap` 均可用。保留原包及其 metadata.yaml。脚本只回放 `/LIDAR/POINTS` 与 `/IMU`。仅在脱离机器人的工作站使用，选择空闲的本地域，输出目录必须不存在。

```bash
cd ~/lightning-lm
source scripts/setup.bash
bash scripts/libraryf_replay.sh "$HOME/data/libraryf" "$HOME/run-lf-10" 10 67
bash scripts/libraryf_replay.sh "$HOME/data/libraryf" "$HOME/run-lf-05" 5 68
bash scripts/libraryf_replay.sh "$HOME/data/libraryf" "$HOME/run-lf-05-2x" 5 69 2
```

第 5 个参数为播放倍率，默认 1，2 仅供工作站压力测试。每次分别回放建图与定位，用第一份新地图全局初始化。5/10 是约 10 Hz 雷达输入下的更新档位。两档都检查接收总数。建图结束后分别保存 `map` 和 `map_repeated`，逐文件比较 SHA-256，包括本次生成的附加视图。定位结束复核地图未变化，独立订阅位姿和 TF。检查 `slam/audit.json`、`loc/audit.json` 及两侧 `console.log`。返回 0 表示本次自动检查无异常，2 表示有警告要看详情，其他非零值表示失败或执行中断。即使返回 0，仍要检查几何、图像和时延。

隔离回放会把应用实际收到的两路消息头时间分别写入 `lidar.ns` 和 `imu.ns`。未压缩 SQLite3 包逐条核对 `sensor_headers`，包括相同时间戳的重复次数。缺少或多收判失败，顺序变化或格式不支持须复核。原包自带回退与应用漏收分别统计。`details.ndt_before_init` 和 `ndt_after_init` 区分全局搜索阶段与初始化完成后的拒绝，任何警告仍保留。设置 `LIBRARYF_APP_CPUS` 时，若当前进程有剩余可用核心，脚本把播放器和观察器放到这些核心。机上实时运行不启用回放记录。

两倍速隔离回放默认把发布端和订阅端一起切换到 reliable，深度仍为雷达 16、IMU 1000。仅在回放目录内生成 `replay.yaml`，播放器结束时最多等 3000 毫秒确认。常速回放默认 best effort。可在回放命令前加 `LIBRARYF_REPLAY_QOS=best_effort` 或 `LIBRARYF_REPLAY_QOS=reliable` 做对照，实际策略见 `reliability.txt`。可靠传输可能让慢订阅端拖慢播放。检查实际耗时、两路消息头、内部队列丢弃数和输出间隔，任何一项都不能单独证明没有丢包。此选项只作用于配对的本地播放器，实机传感器保持原配置。

回放器先暂停。建图或定位进程确认两路订阅各匹配一个发布端，外部脚本再核对发布端身份、订阅端和播放器状态。持续稳定两秒后放行，记录到 `ready.json`。超时请检查 ROS 域、话题类型、QoS 和二进制版本。不要删除检查后强行放行。定位结束后用 `observer.stop` 通知记录程序关闭，再校验地图摘要与输出。实机使用实时传感器检查，不需要回放器。

对照时复用刚保存的同一份地图。设置 `LIBRARYF_REFERENCE_MAP` 将只运行定位，按原地图路径检查定位前后文件摘要。查看 `loc/runtime.yaml`、`loc/map-plan.json` 和 `loc/audit.json`。其中 `transport.stream_max_wall_gap_s` 分别统计位姿和 TF 的主机接收间隔。超过 500 毫秒会标记复核。轨迹文件中的传感器时差、首个成功日志和首个正确定位分别核对。

```bash
LIBRARYF_REFERENCE_MAP="$HOME/run-lf-05-2x/slam/data/map" \
  bash scripts/libraryf_replay.sh "$HOME/data/libraryf" "$HOME/run-lf-05-tiled" 5 70 2 --tiled
```

工作站使用暂停启动的播放器，先等应用内部确认雷达和 IMU 订阅连续匹配，再由外部检查发布端身份和观察器，稳定后恢复播放。若启动失败先查 `readers.ready`、`ready.json` 和 `console.log`。存在其他传感器发布端时停止。`LIBRARYF_APP_CPUS=7` 只约束应用进程，单核时限制 OpenMP 并发。`LIBRARYF_SLAM_ONLY=1` 在建图审计后退出，不与引用地图同时使用。回放域限定在 1 至 101。运行 `bash scripts/libraryf_tests.sh` 检查策略选择、传感器判定和预览限流。队列超过阈值时预览保留约五分之一，积压消退后恢复。保留位姿、TF 和地图处理，另查 `peak_messages`、`peak_bytes` 和实际显示效果。

建议先跑 1×。查看 `details.buffered`（迟到帧数）、`history_supported`（靠前一区间补验通过的帧数）及 `unbracketed`（没有可用区间）。原始回退仍计数。只接受时间落在位姿区间内且通过几何核查的点，补点仅供建图导出。再核对队列溢出、位姿和 TF 的时间顺序与配对情况。2× 回放用来发现算力不足或启动积压，不能代替机载实测。

复现官方对照时，按[原始复现说明](../submission/libraryf/README.md)另行构建官方基线和本版。使用本版离线候选时设置 `export LIBRARYF_V112=1`，复查历史 v1.9 数据时单独使用 `export LIBRARYF_V19=1`。先核对原包，再使用相同坐标窗、色标和比例出图。示例假设官方离线输出在 `$HOME/lf-base`，工作站已安装 NumPy 和 Matplotlib。

```bash
cd ~/lightning-lm
bash submission/libraryf/reproduce.sh verify-bag "$HOME/data/libraryf/libraryf_0.db3"
mkdir "$HOME/run-lf-10/fig"
python3 submission/libraryf/plot_native_maps.py "$HOME/lf-base/map/global.pcd" \
  "$HOME/run-lf-10/slam/data/map/global.pcd" "$HOME/run-lf-10/fig"
```

两幅图必须来自同一份 `global.pcd`。比较主楼 XY 轮廓和上方回环 XZ 剖面，保留整图。禁止修形、局部配准、对两处区域分别挑选不同输出。定量指标为辅助诊断，不能代替现场判断。

## 2. M20 AOS 构建与启动准备

按 README 第 5.1、6.1 节核对目标机环境。以下为标准部署示例。使用全新目录，保留原有安装和标定。将随版本提供的源码包放在 AOS 用户主目录后由普通用户执行。

```bash
mkdir ~/lightning-lm
tar -xzf ~/lightning-source.tar.gz --touch -C ~/lightning-lm
cd ~/lightning-lm
source /opt/ros/foxy/setup.bash
bash scripts/build_robot.sh --check
bash scripts/build_robot.sh
source scripts/setup.bash
ros2 pkg executables lightning
ros2 interface show lightning/srv/SaveMap
```

也可在解压后进入项目并加载 ROS 环境，用下列命令完成依赖检查、构建、验证和默认配置生成。使用现场确认的 ROS 域，保留厂商启动环境。更改标定或 CPU 分配时改走后文的手动配置。`--prepare` 要求目标 JSON 和 YAML 均不存在，成功后跳过后文重复的 `configure`。

```bash
bash scripts/libraryf_deploy.sh --check
bash scripts/libraryf_deploy.sh --prepare "${ROS_DOMAIN_ID:?Set the approved robot ROS domain first}" data/lf.json
```

`--verify` 单独检查当前工作区、ROS 接口、Python 依赖和可执行文件的动态链接。两端程序都要加载当前工作区安装的核心库。构建目录和工具可用时，还会核对编译与安装产物的 ELF Build ID。发现版本不一致时重新运行构建安装脚本。按下文进入厂商环境且确认转发正常后，可用 `bash scripts/libraryf_deploy.sh --sensors data/lf.json` 输出探测结果。脚本不修改固件、系统服务或驱动。工作站另可手动运行 `.github/workflows/libraryf-arm64.yml` 的 Humble 和 Jazzy 原生构建，分别使用独立工作区。该检查没有覆盖 AOS、Foxy 和真实传感器。

在 NOS 按官方流程检查 `sudo systemctl status multicast-relay.service`。仅由授权操作员在需要时运行 `sudo systemctl start multicast-relay.service`，保持固件、驱动和控制服务原状。确认存储空间并记录系统、固件、ROS、时间同步和标定版本。

每个 AOS 应用终端分别执行一次以下准备步骤。按实际部署修改路径。若通过 SSH 打开可视化，按 README 第 6.1 节配置图形转发。

```bash
cd ~/lightning-lm
sudo env DISPLAY="$DISPLAY" XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" bash
export LIGHTNING_DIR=/home/user/lightning-lm
cd "$LIGHTNING_DIR"
source /opt/robot/scripts/setup_ros2.sh
lf=(python3 scripts/onboard.py --settings data/lf.json)
```

在 A 终端首次配置。M20 默认应用核 7、RViz 核 6，默认 `skip_lidar_num=2`。若传感器标定或话题与原厂不同，配置时加 `--config` 指定经过确认的 YAML，并检查其中的 `skip_lidar_num`。旧设置不覆盖。勿为通过预检临时修改外参或时钟。

```bash
cd "$LIGHTNING_DIR"
"${lf[@]}" configure m20 --libraryf
"${lf[@]}" status --json
cat data/lf.yaml
```

先保持静止，核查每路唯一发布者、实际收包、时间戳有进展且有重叠。探测约 3 秒。回退次数、最大回退与间隔写进记录。输入时钟异常、重复发布者、无有效数据或机型不匹配时先排查。禁止同时运行其他建图或定位实例。仅在现场同意使用对应 CPU、资源有余量且默认档稳定后，再开独立配置试全速。下例保持原有分核，执行后每个终端均需改用这份设置。

```bash
cd "$LIGHTNING_DIR"
lf=(python3 scripts/onboard.py --settings data/lf10.json)
"${lf[@]}" configure m20 --libraryf --config config/m20_pro.yaml
"${lf[@]}" status --json
```

## 3. 同一现场路线建图、保存和重载

每轮换一个新编号，示例为 `m20_run001`。终端 A 在开始移动前启动建图。另开终端观察日志，确认初始化完成、计数增长再采集。需要现场录包且已获授权时可在 `slam` 后添加 `--record-bag`。

```bash
cd "$LIGHTNING_DIR"
"${lf[@]}" slam --console=plain >data/m20_run001-slam.log 2>&1
```

终端 B 运行 `tail -f data/m20_run001-slam.log`，查看后用 Ctrl+C 结束 tail。走完路线静止，等输入处理稳定。确认无持续积压后在 B 保存。等服务返回 0，检查分块和全局定位索引。保存进程结束后再在 A 按 Ctrl+C，等正常退出后在 B 执行审计。

```bash
cd "$LIGHTNING_DIR"
"${lf[@]}" save m20_run001
# 等 A 正常停止后继续
python3 scripts/libraryf_audit.py data/m20_run001-slam.log --map data/m20_run001 --global-init
(cd data/m20_run001 && find . -type f -print0 | sort -z | xargs -0 sha256sum) > data/m20_run001.sha
```

完整保留地图目录、`launch.json`、`runtime.yaml`、`index.txt`、全部分块、`global.pcd` 和 `places.bin`。部分短路线不会生成 `views/` 附加视图。不要把缺少附加视图等同于主图损坏。不要单独搬运 global.pcd 用于全局初始化。

可选终端 C 在定位启动前记录外部输出。若观察者影响 CPU 或存储，由现场团队安排独立采集并标明条件。AOS 上先确认 Python 可以加载 rclpy 和 tf2_msgs。

```bash
cd "$LIGHTNING_DIR"
export ROS_DOMAIN_ID="$(python3 -c 'import json; print(json.load(open("data/lf.json"))["domain"])')"
export ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/config/fastdds.xml"
python3 scripts/libraryf_observe.py data/m20_run001.csv
```

使用全速配置时把上面的 `data/lf.json` 改为 `data/lf10.json`。终端 A 再启动定位。由操作者选取地图内远离起点的已覆盖位置，先静止检查位姿，确认正确后才开展移动测试。出现错位时中止该轮并留存现场记录。

```bash
cd "$LIGHTNING_DIR"
"${lf[@]}" localize data/m20_run001 --global-init --console=plain >data/m20_run001-loc.log 2>&1
```

定位默认 `--map-policy auto`。确认运行记录中的实际模式。以下限制只用于当前运行副本，地图与标定保持原样。

- 默认半径 2/4、未开启动态点云、动态区域和动态保存时，最多 16 块、合计不超过 220 万点、横纵网格跨度之和不超过 8 且估算可用内存至少 2 GiB，自动改用 8/9。`--resident-map` 显式跳过内存门槛，仍需满足地图限制，内存紧张时不要使用。
- 其余符合上述静态配置的地图按需加载。估算可用内存至少 512 MiB 且最大分块不超过 50 万点时，尝试后台预取一块。应用可使用至少两个核且余量至少 3 GiB 时，可在后台构建下一组匹配索引。切换前先核对分块，重新从磁盘读入的分块还要核对点云内容。预测与实际不符或未完成时执行同步构建。命中后用同一个后台任务槽释放旧索引，释放完成后才准备下一组。余量估算不保证运行中内存始终充足。工作站同图双速末轮，分块峰值 958 MiB，自动常驻 733 MiB。现场优先记录原厂分核下的表现，同时统计超过 100、250、500 ms 的位姿及 TF 到达间隔和温度，经现场确认有空闲核后再另作双核对照。动态配置或自定义半径沿用原加载方式。
- 对照时在 `localize` 命令加 `--map-policy tiled` 关闭自动常驻，或 `--map-policy legacy` 恢复原加载逻辑。工作站回放对应 `--tiled` 和 `--legacy`。每次换用新日志目录，保持地图、传感器和分核一致，同时核查开始位置、峰值内存、定位跳变和跨块停顿。

B 观察日志。结束时先在 A 按 Ctrl+C，待退出再停止 C。使用本轮启动日志中的路径，不要按文件时间猜测。

```bash
cd "$LIGHTNING_DIR"
run="$(sed -n 's/^LibraryF launch record: //p' data/m20_run001-loc.log | tail -1)"
test -n "$run" && python3 scripts/libraryf_audit.py data/m20_run001-loc.log \
  --map data/m20_run001 --global-init --trajectory "$run/traj.tum" --outputs data/m20_run001.csv
(cd data/m20_run001 && sha256sum -c ../m20_run001.sha)
```

如果未开 C，去掉 `--outputs` 及其文件名，记录为传输未核查。将日志移机后用 `--details` 传入含 `details.*` 的本轮目录。对录包可加 `--expected 雷达总数 IMU总数`。现场可用 `--max-gap` 和 `--max-wall-gap` 单独设置轨迹和观察者到达间隔上限，单位为秒。阈值须事先约定。时延包含调度和观察者影响，不能从到达间隔推断真值误差。

定位审计可加 `--max-startup 10`，示例阈值为 10 秒。审计需要首帧日志和 TUM 轨迹。`first_fix_sensor_s` 是从日志首帧点云到首条定位轨迹的**传感器时间差**，不含进程加载时间。另用同一台主机上首帧接收与初始化成功的日志时刻计算实际等待，回放倍率不能直接用于换算。若原包比接收日志多帧，先查丢帧，不能凭首定位时间判定通过。

## 4. 建议现场见证表

| 场景 | 保留证据 | 暂停、复核或重测的条件 |
|---|---|---|
| 冷启动、静止、保存、重启 | 日志、实际输入、启动时间、地图目录哈希、索引 | 输入缺失、时钟不重叠、写入失败、全局索引失效 |
| 现场新路线，至少包含长直道、转弯、回访和高度变化 | 从未参与调试的原始记录、同尺度图、同位置剖面，注明参数是否冻结 | 重影、明显楼体变形、高差分层、跳变、持续丢帧 |
| 已覆盖位置异地重定位，重复经过路口 | 首次正确定位时间、错误初始化、轨迹、外部位姿与 TF | 误定位、长时间无输出、TF 倒序、参考图变化 |
| 经授权的持续运行，分别记录无显示和带 RViz | CPU 7 与 6、峰值 RSS、温度、降频、队列、实际画面、显示延迟、保存用时 | 持续积压、内存异常增长、过热、黑屏或超出现场约定限值 |
| 更换未见路线再跑一次 | 记录所有失败及重试，不回调参数，保留软件提交、系统配置和数据清单 | 成功依赖特定路线或人为干预 |

现场先确认盲测路线和设备由谁提供，日志和地图应遵守现场数据约定。上表为建议项，官方没有在悬赏帖中指定这些工程阈值。
