# Lightning-LM · LibraryF 赛道三

## v1.67.0-exp1 · 边界航向冲突修正（最新实验分支）

仅修改 `src/core/lio/laser_mapping.cc`（+19/−1 行）。平移丢包时刻的 blind_z6 在 +180.10 s 接受了一个落在搜索边界、且与同段陀螺方向相反的 yaw（−0.35 rad vs +0.2966 rad）；本版撤销该次边界修正并转入重检路径：**峰值 89.31 → 2.51 m，平均三维偏差 33.91 → 0.66 m，末端 54.57 → 1.93 m**。固定 57 组面板的 Odometry 轨迹与 v1.66.0-exp8 逐值相同，65/65 恢复窗口保持稳定。仍为 x86-64 离线结果，官方五项、长测和 ARM64 实机未验证。

[复测报告与逐组数据](submission/libraryf/v167/README.md)

## v1.66.0-exp8 · 独立历史子图实验分支

**仅供离线复核。** 固定丢包样本的短时恢复有改善，但改变丢包时刻后，急转弯出现最大 89.31 m 的轨迹偏差。请保留主分支作为原提交版本，实机评估前先复核该反例。

[对照结果、失败样本和复核脚本](submission/libraryf/v166/README.md) · [本轮算法代码](src/core/lio/trust166.h)

以下为此前提交的说明，原版数据不代表本实验分支的成绩。

## v1.60.0-rc1 · M20 实机协测申请

[复现步骤与数据校验](submission/libraryf/v160/README.md) · [完整复测报告](submission/libraryf/v160/REPORT.md) · [赛道三要求](https://developer.deeprobotics.cn/community/t/3-15-000-libraryf/338)

本版针对 LibraryF 主楼形状和上弯回访分层，在完整三维建图中保留传感器时间戳、固定外参和回环。以下为 x86-64 工作站回放结果。**M20 AOS 与未见路线仍待实机协测。**

| 同一份 LibraryF 录包，离线各一次 | 上游 `9eb9f938` 默认采样 | RC1 |
|---|---:|---:|
| 主楼四角最大直角偏差 | 2.948° | 0.450° |
| 最长边 / 最短边 | 1.0574 | 1.0142 |
| 上弯共同平坦网格高度差 P90 | 89.57 cm | 7.54 cm |
| 有效扫描对和网格样本 | 14/15 对，2,794 个 | 14/15 对，2,893 个 |

![上游默认采样与 RC1 原生点云同尺度俯视图](submission/libraryf/v160/figures/01-library.png)

![两次经过上弯同一位置的高度剖面](submission/libraryf/v160/figures/02-bend.png)

图中六项角差还包含两组对边平行度，RC1 的最大值为 0.559°。上弯仍有 3 对的高度差 P90 超过内部目标 10 cm。主对照为两套完整流程，上游默认 `skip_lidar_num=0`，RC1 为 2。另跑上游同跳帧对照时，固定区域覆盖不足，未计入上表。指标反映形状和重复观测一致性，录包没有测绘真值。

**与上一轮 W3 比较**，RC1 在长时间联合中断后用运动方向筛选重捕获初值，改进独立重力里程计，并调整单核回环调度及体素存储。LibraryF 离线地图保持一致。M20 户外完整输入下，独立重力里程计首尾高度差从 +2.845 m 减至 +1.474 m，原始前端仍为 +5.592 m。严重中断恢复和极端输出间隔仍有风险。

**快速复核**　按[工作站步骤](submission/libraryf/v160/README.md)准备官方录包及工具，先跑 `smoke` 核对严重混合丢包，再运行 `workstation` 五项和 `library`、`library-live`。保留每次的配置、传感器计数、地图与日志。公开目录包含测量程序、逐项统计和复现入口，不含官方数据或实机验收结论。

**English** · This candidate includes source, playback instructions and geometry checks for M20 LibraryF. The results are from workstation replay. Native AOS playback and an unseen route on the robot remain unverified.

<details>
<summary>历史版本与复测记录（v1.36.0-rc1 及以前）</summary>

## M20 Pro 户外闭环复测 · v1.36.0-rc1

按官方指南第 3 节完成 5 项工作站回放，另测 4 项单传感器缺失。完整在线单核与四核均处理 3,575 帧雷达和 71,464 条 IMU，应用队列溢出均为 0。单核峰值 RSS 327.44 MiB。当前申请 ARM64 Foxy 实机协测，尚无本版实机结论。

本版减少分块降采样时的点云复制，调整单核后台任务预算，并在持续 IMU 缺失时增强雷达速度反馈。与 v1.35 相比，严重 IMU 缺失前端中位偏差从 9.85 降到 6.59 cm，最大偏差从 4.90 升至 5.63 m。完整前端首尾高度变化仍为 5.45 m，单核累计 CPU 时间增加了 1.48 秒。

[九项结果、地图与复现步骤](submission/libraryf/v136/README.md) · [官方测试方法](https://developer.deeprobotics.cn/community/t/3-libraryf/390/6)

![完整输入及联合缺失地图](submission/libraryf/v136/map.png)

---

## 历史候选 v1.29.0-rc1

这一版沿用 v1.28 的自主重定位，缩短了跨图纠偏的跟随时间。在单块静态地图的逐帧定位中，第二次配准只允许小幅调整，复核支持度后才采用。

- 两张跨版本地图上，最长连续限幅时间由 1.60 秒分别缩短至 0.90 和 0.80 秒。连续段单步平移仍不超过 0.80 米。超过 0.50 秒的间断会开始新段，恢复时仍可能跳变。
- 同一份办公室数据的 6 个困难起点，按地图关键帧计算的位置偏差 P95 均值由 8.54 降到 5.25 cm。换成连续定位参考后从 1.89 升到 4.51 cm。两套参考都缺少外部真值。
- 两组离线故障注入共 8 个缺口均重新确认位置。在线注入也恢复了 3 次，健康审计仍记录断流故障。重定位时可能暂停输出，下游应检查定位有效性和消息时戳。
- 本地 x86-64 单进程连续争用一小时，窗口内峰值 RSS 为 216.33 MiB。解除争用后跑完整包，轨迹与自身常规回放逐字节一致。本轮未在 ARM64 设备上运行。

查看 [完整对照与失败记录](doc/libraryf-v129-results.md) 和 [回放说明](doc/libraryf-full-lio.md)。下方保留历史版本。

## 本地候选 v1.28.0-rc1

这一版基于 `v1.27.0-view-exp2`，优先处理 LiDAR 断流后定位跑偏、跨图纠偏跳变和旧位姿持续发布。仅在隔离环境回放验证，暂未上机。

- 长断流后重新搜索地图，重建位姿图并等待确认。两组录包共 8 个缺口均重新确认，最长连续缺失 32 秒。断流期间可能暂停输出，下游需检查时间戳与有效性。
- 两张跨版本地图上的最大单步位移由约 4.46 米降至 0.80 米。平滑会带来跟随偏差，已同时保留原始估计和发布结果。
- 自建图逐帧定位与基线轨迹一致，3 轮峰值 RSS 为 253–263 MiB。困难位置的两套参考结果不一致，仍保留旧版本和单独的融合试验。

查看 [逐项对照、失败记录和测试边界](doc/libraryf-v128-results.md) 与 [逐帧回放说明](doc/libraryf-full-lio.md)。下方为此前版本记录。

## 本地候选 v1.26.0-rc1

本次优化逐帧定位的内存占用，并针对工作站回放结束时偶发的 IMU 末包缺失增加接收核验。逐帧指激光里程计不主动隔帧，NDT 定位上限仍为 5 Hz。传感器接收、里程计更新和定位输出分别计数。

- NDT 加载地图时直接累计双精度统计量。精配准只保留一份紧凑的 XYZ 数组，最近邻检索与残差计算共用该数组。
- 里程计局部体素只保存匹配需要的 XYZ 浮点坐标，沿用每格最近 9 个点和原来的淘汰顺序。建图文件继续保留原有点字段。
- 可选的 ROS 2 播放器让 best_effort 写端在末条消息后多存活一秒，接收端继续核对原始时间戳。两倍速默认沿用 reliable 和确认等待。
- 位姿图按实例维护雷达定位时间，重置后可重新读取早于上一轮的录包。同一会话内仍检查倒序数据。`--sessions` 可在离线多轮回放的间隙归还空闲堆页，在线定位不执行这一操作。

**本地测试结果**　x86-64 / WSL2 / ROS 2 Humble，LibraryF 主地图单核逐帧定位峰值为 293.04 MiB，上版为 590.57 MiB，PR #7 为 434.15 MiB。最终版各组离线逐帧测试中最高为 331.79 MiB。在两张地图上分别比较，新旧版 TUM 文件逐字节一致。换用 PR #7 的地图后，本版与建图轨迹的偏差 P95 仍大于 PR #7。录包没有独立真值。

单进程连续承受 3602.09 秒同核竞争，跑完整包的峰值为 272.17 MiB，热身后至竞争结束的 RSS 变化为 +136.50 MiB。另做 9 轮 Office 在线回放，两路输入时间戳均逐条匹配。启动阶段仍有 NDT 拒绝。一小时测试使用离线读包，ARM64 实机尚待核验。

[完整对照与已知局限](doc/libraryf-v126-results.md) · [逐帧复现与一小时压测](doc/libraryf-full-lio.md) · [上机前检查](doc/libraryf-onboard.md) · [原始回放入口](scripts/libraryf_replay.sh)

### v1.25.0-rc2 的改动

本版面向 LibraryF 的高负载定位和大地图保存。保留 v1.24 的三次初始化确认、5 Hz 降频定位和长时间监测。建议先用相同地图、相同传感器录包完成两档回放，再申请现场协测。

- **高负载定位**　10 Hz 跟踪正常、里程计预测一致且首轮 NDT 结果可信时，跳过冗余初值搜索。匹配失败、预测分歧或间隔过长时，仍执行原有的多初值搜索。
- **瞬时位置跳变**　低运动量下出现相互矛盾的校正时，先在当前点云和地图上复核里程计位姿。符合条件时仅暂缓一次，下一帧重新匹配。5 Hz 下继续关闭二次点拟合。
- **地图保存**　一次性导出按分块保存点索引，逐块生成点云。结构点云写盘前释放压缩所用的中间数组，保留 PCD 格式和点字段。通用分块地图仍可驻留供后续查询。

[上机与回放说明](doc/libraryf-onboard.md) 包含本版复核步骤。[长测脚本](scripts/libraryf_soak.sh) 默认只在 ARM64 主机采样一小时，工作站需显式传入 `--workstation`。本地压力回放、交叉编译和 QEMU 组件检查均无法验证机器人上的温度、实时延迟或长时间稳定性。ARM64 整机仍待实测。

### 沿用的 v1.23 功能

本版针对狭长通道和近场运动做了两处调整。启动时若持续看到相对的墙面，匹配时会降低离群点的权重，在转弯和起步时补充关键帧。近场建图时按运动幅度和时间间隔保留更多真实扫描。这样可以缩短楼梯轨迹中的空档，也会增加这类地图的存储量。

本地两倍速回放默认在播放器和接收端同时启用可靠传输，保留逐条消息头检查。常速和真机仍使用原来的 best effort 配置。回放时可设置 `LIBRARYF_REPLAY_QOS=best_effort` 对照，详见[回放说明](doc/libraryf-onboard.md)。

M20 Pro 的 LibraryF 部署脚本默认关闭 OpenCV 预览，保留地图导出和动态区域判断。构建前和加载 ROS 环境后会实测 TBB 并行计算。四个程序逐个检查动态库，同时加载两个 TBB 主版本时部署检查停止。

全局初始化仍需三次确认。前两次搜索至少尝试两个不同地点，首选位置明显领先时可跳过低分候选。当两个地点的配准得分太接近，或多次尝试仍缺乏支持且下一候选得分明显下降时，先放弃本轮投票，等待新视角。第三次始终按原策略搜索最多十个地点，最终配准须同时符合首帧和最近一次确认的运动预测。重复结构中若需逐轮完整搜索，可设置 `LF_EXPERIMENT_FULL_PROPOSALS=1`。

建图复用近邻查询数据，紧凑栅格按坐标直接索引，跨度较大时切回稀疏表。定位时，若迟到点云已有足够支持点，即使其余点都失败仍能通过原判定，就结束该帧剩余查询。建图仍检查并保存全部符合条件的点。本版只做了工作站回放与交叉编译检查，需在目标设备上复核启动位置、输出间隔与内存峰值。

[上机步骤](doc/libraryf-onboard.md) · [触发条件与性能取舍](doc/implementation.md#libraryf-adaptation) · [验证范围](doc/validation.md)

在 ARM64 目标机上解压源码，在新终端加载已有的 ROS 2 Foxy 或 Humble 环境后执行以下命令。第一步会核对目标架构和依赖，第二步在本机编译，第三步可在重新登录后单独复核。

```bash
export LIBRARYF_TARGET_ARCH=arm64
bash scripts/libraryf_deploy.sh --check
bash scripts/libraryf_deploy.sh --build
bash scripts/libraryf_deploy.sh --verify
```

[上机步骤](doc/libraryf-onboard.md) 中的 ARM64 组件测试可在工作站运行。完整 ARM64 ROS 链接、M20 实机启动和长时间运行待验证。此标签仅用于本地复测与回退。

## 历史版本 v1.16.0-rc1

[对比结果和复现步骤](submission/libraryf/v116/README.md) · [离线核验](submission/libraryf/v116/check.py) · [上机指南](doc/libraryf-onboard.md) · [触发条件](doc/implementation.md#libraryf-adaptation)

沿用 M20 Pro 的 `--libraryf` 入口。定位在队列积压时立即降载，连续回落才恢复。建图在起步时检查点数，行进中持续识别平行墙面。关键帧读写、近邻查询和迟到点云核验减少了重复工作。

当前证据来自工作站回放、合成场景和部分 ARM64 验证。在线审计仍有待复核项，完整建图耗时仍有差距。本地标签供复测和回退，尚未完成 M20 实机验收。

## 历史候选 v1.15.0-rc1

M20 Pro 使用 `--libraryf` 时，在线定位会在队列积压时减少单帧采样和地图匹配次数，积压缓解后恢复。建图时自动识别起步阶段的平行墙面，并紧凑保存历史点云。可选的 zstd 开发库在编译时自动检测。用法见[上机指南](doc/libraryf-onboard.md)，触发条件、日志和限制见[实现说明](doc/implementation.md#libraryf-adaptation)。

本版为工作站回放候选，尚未完成 M20 真机验收。以下保留以往版本的复现资料。

## 历史候选 v1.14.0-rc1

[完整测试报告](submission/libraryf/v114/README.md) · [复现步骤](submission/libraryf/v114/REPRODUCE.md) · [记录校验](submission/libraryf/v114/check.py)

10 次完整 LibraryF 离线建图与 v1.13 的地图逐文件一致，最坏峰值内存从 847.75 降至 705.91 MiB。新增可选走廊配置、终止保存、轨迹突跳检查和部署架构检查。与 PR #7 对比仍有局部落后，ARM64 只完成交叉编译和部分模拟验证。在线默认保存行为保持不变。以下为已发布的协测基线。

## M20 Pro 实机协测 · [v1.13.0-rc1](https://github.com/2658183739/lightning-lm-libraryf-bounty3/tree/v1.13.0-rc1)

**协测请固定到 `d26c553`**，按[上机指南第 2 至 4 节](doc/libraryf-onboard.md)从原厂分核、5 Hz 和自动地图加载开始。先检查传感器，再建图、保存，重启定位进程后从地图覆盖的另一处验证全局定位。第 1 节的录包回放仅供隔离工作站使用。

针对[云深处开源悬赏 3](https://developer.deeprobotics.cn/community/t/3-15-000-libraryf/338)，在同一张原生地图上检查**主图书馆轮廓**和**上方弯道回环分层**，并用保存的地图验证重启后的全局定位。此前协测版 [v1.12.0-rc2](https://github.com/2658183739/lightning-lm-libraryf-bounty3/tree/v1.12.0-rc2) 固定在 `bf820e0`。仅在 M20 上显式启用 `--libraryf`，保留原有传感器预设。

**验证进度**　已在 Ubuntu 22.04、ROS 2 Humble 工作站回放 M20 录包。5 Hz 双速建图审计为 `CLEAN`，定位有配准候选被拒，审计保留 `REVIEW`。M20 机载构建、持续负载、新路线几何和首次正确定位时间仍需现场验证。

[工作站回放与 M20 上机步骤](doc/libraryf-onboard.md) · [实现原理](doc/implementation.md) · [官方基线复现](submission/libraryf/README.md) · [原项目安装与部署](#1-install-and-build)

<details>
<summary><strong>本版验证范围与低算力复测</strong></summary>

工作站将建图进程绑定到一个逻辑核，官方包 5 Hz、2× 回放收齐 11,098 帧雷达及 213,167 条 IMU。两次保存的 17 个地图文件均与 rc2 对应文件 SHA-256 一致。队列积压时仅降低 RViz 点云预览频率，保持原有建图、位姿与 TF 输出。原始时间回退共 191 次，191 次均有时间区间支持，未改写消息时间戳。

在同一台 x86_64 工作站上，按档位复用 rc2 对照地图，以 2× 播放完整录包。表中最长间隔取独立订阅器相邻两条位姿的实际接收时间差。每行对应一次全程回放。5 Hz 末轮三组并行运行，机器负载有波动。

| 定位档位与加载策略 | 应用核数 | 超过 500 ms 次数 | 最长间隔 | 初始化实耗 | 应用峰值内存 |
|---|---:|---:|---:|---:|---:|
| 5 Hz，rc2 默认 | 2 | 8 | 886 ms | 2.040 s | 771 MiB |
| 5 Hz，rc2 手动常驻 | 2 | 0 | 127 ms | 1.818 s | 738 MiB |
| 5 Hz，本版自动常驻 | 2 | 0 | 176 ms | 1.976 s | 733 MiB |
| 5 Hz，本版自动常驻 | 1 | 0 | 177 ms | 2.826 s | 733 MiB |
| 5 Hz，本版强制分块 | 2 | 0 | 161 ms | 1.904 s | 958 MiB |
| 10 Hz，rc2 默认 | 4 | 9 | 734 ms | 2.858 s | 739 MiB |
| 10 Hz，开发版自动常驻 | 4 | 0 | 131 ms | 2.959 s | 714 MiB |

5 Hz 新版三行使用协测提交 `d26c553`。10 Hz 新版数据来自较早的 [`352dd41`](https://github.com/2658183739/lightning-lm-libraryf-bounty3/commit/352dd41)，当时自动选择了常驻加载。后续改动涉及分块模式下旧索引的释放，协测提交尚未重跑 10 Hz。

rc2 手动常驻在这张小图上已经消除了半秒以上停顿。本版可自动选择该策略。10 Hz 初始化实耗慢约 0.10 s。5 Hz 单核仍有 126 次位姿间隔超过 100 ms，双核自动为 19 次。分块组预建索引命中 8 次，峰值内存比双核自动高约 225 MiB。各组定位内部仍有候选被拒，保留 `REVIEW`。这些数据不衡量独立定位精度。

在下方工作站构建完成后，选择本机允许且空闲的 CPU 编号。此处只限制应用进程，播放器和观察器另行调度。

```bash
bash scripts/libraryf_tests.sh
bash scripts/libraryf_deploy.sh --verify
LIBRARYF_APP_CPUS=7 LIBRARYF_SLAM_ONLY=1 \
  bash scripts/libraryf_replay.sh "$HOME/data/libraryf" "$HOME/lf-onecore" 5 71 2
```

ARM64 构建检查可在 [Actions 工作流](.github/workflows/libraryf-arm64.yml) 手动发起。Jazzy、ARM64 和 M20 AOS 的现场结果仍待验证。单核回放不代表机载功耗、温度或端到端时延。

</details>

<details>
<summary><strong>工作站快速复现 · 从建图到保存、重载和定位</strong></summary>

仅在与机器人隔离的工作站上运行。先按[第 1 节](#1-install-and-build)安装依赖。将官方录包放在 `~/data/libraryf`，保留 `metadata.yaml`。示例使用空闲的本地 ROS 域，每次输出目录须为新路径。

```bash
cd ~/lightning-lm
source /opt/ros/humble/setup.bash
bash scripts/build.sh
source scripts/setup.bash
bash scripts/libraryf_replay.sh "$HOME/data/libraryf" "$HOME/run-lf-05" 5 68
```

先检查输出目录下的 `slam/audit.json`、`loc/audit.json` 和对应的 `console.log`。脚本会两次保存地图并比较摘要，重载第一份地图定位，再核对位姿与 TF 的时间顺序及配对。退出码 2 表示有警告需要复核。自动检查通过后仍要人工检查几何和定位是否正确。

需要压力测试时，在同一终端分别运行以下命令。第 5 个参数控制播放倍率，5 Hz 表示建图和定位的更新档位。最后一条复用上一步保存的地图，仅定位，对照分块模式。即使上一轮返回 2，也应先复核建图和地图摘要。

```bash
cd ~/lightning-lm
bash scripts/libraryf_replay.sh "$HOME/data/libraryf" "$HOME/run-lf-05-2x" 5 69 2
LIBRARYF_REFERENCE_MAP="$HOME/run-lf-05-2x/slam/data/map" \
  bash scripts/libraryf_replay.sh "$HOME/data/libraryf" "$HOME/run-lf-05-tiled" 5 70 2 --tiled
```

</details>

<details>
<summary><strong>现场复核重点 · 时间戳、首定位和跨分块停顿</strong></summary>

| 环节 | 本版处理 | 现场如何判断 |
|---|---|---|
| 雷达时间回退 | 保留原始时间戳，最多向前回看 550 ms，逐点检查时刻和几何一致性。补点只用于地图导出。 | 分开记录原始回退数、历史区间支持帧数和缺少区间帧数，同时看队列是否积压。 |
| 全局定位启动 | 地图分块未变时复用精配准目标，保留候选竞争和多帧确认。 | 分别记录主机实际等待、轨迹首帧的传感器时间差和现场核实的首次正确定位时间。 |
| 跨分块加载 | 默认在内存充足时扩大静态小地图的加载范围。其余静态地图按需加载，条件允许时后台预取、预建匹配索引并释放旧索引。 | 检查 `loc/map-plan.json`、位姿和 TF 到达间隔、峰值内存及定位稳定性。 |

自动选择常驻模式要求默认半径、无动态读写、最多 16 块、合计不超过 220 万点、网格跨度之和不超过 8，且估算可用内存至少 2 GiB。分块、原版加载和强制常驻的对照方法见[上机说明](doc/libraryf-onboard.md)。

请从同一份 `global.pcd` 导出 XY 俯视图与 XZ 剖面。按[协测指南](doc/libraryf-onboard.md)统一坐标窗口、比例与色标，并保留整图。现场记录表涵盖异地重定位、连续运行和新路线复测。

</details>

<details>
<summary>历史版本与原始参赛说明（v1.11.0-rc1 及更早）</summary>

## v1.11.0-rc1 · M20 实机协测候选版

[M20 上机指南、工作站回放与现场记录表](doc/libraryf-onboard.md) · 仅 M20 显式启用 `--libraryf`。新增在线回环顺序修正、地图分块完整性检查和位姿与 TF 配对审计。已做 ROS 2 录包回放，M20 新路线实机验收待完成。历史离线结果见下文。

## v1.10.0-rc1 · 内存优化候选版

[复跑命令、独立评估和限制](submission/libraryf/v110/README.md) · 主数据峰值 RSS 从 1162.1 降至 843.3 MiB。定位图、定位索引、均匀点云和完整点云与 v1.9.0 逐字节一致。单次回放更慢。新增三维重合与密度检查仍有落后项，水平重访校正默认关闭。

## v1.9.0 · 保留完整网格，补充高处实测点

[复现与限制](submission/libraryf/v19/README.md) · [14 项回退及全部 106 项对照](submission/libraryf/v19/comparison.md) · [点云审计](submission/libraryf/v19/layers.json) · [v1.8.0 存档](https://github.com/2658183739/lightning-lm-libraryf-bounty3/tree/v1.8.0)

同一份 LibraryF 录包、相同评估脚本和固定窗口下，**完整多分辨率图的西墙、东墙 RMS 均低于 PR #6 本地复跑值**。原 10 cm 网格保留 2,316,671 个点，另从未参与该网格建图的帧补入 286,356 个实测点。以下数值越低越好。

| 指标 | PR #6 | v1.8 完整图 | v1.9 均匀网格 | v1.9 完整图 | v1.9 定位图 |
|---|---:|---:|---:|---:|---:|
| 西墙 RMS（cm） | 33.14 | 48.97 | 49.00 | **32.17** | 24.91 |
| 东墙 RMS（cm） | 24.61 | 45.10 | 45.13 | **23.23** | 16.75 |
| 北墙 RMS（cm） | 32.82 | 31.24 | 31.17 | **23.61** | 15.94 |
| 南墙 RMS（cm） | 48.94 | 40.43 | 41.08 | **44.90** | 31.39 |

按历版的定位图口径，v1.8 落后 v1.7 的 **14 项全部追回**。v1.9 相对 v1.7 有 104 项改善、2 项持平，相对 v1.8 有 72 项改善、11 项持平、23 项回退。换成完整图，14 项中追回 11 项，仍有 3 个角度值高于 v1.7 定位图。

定位图和完整图都在固定的 106 项上低于 PR #6。两者共用 98 项观测与轨迹结果，仅 8 项由不同地图分别拟合。均匀网格为 104/106。完整图保留更多高处观测，墙面拟合会受采样密度和窗口位置影响。改变统计分箱起点后，西墙 4 次中领先 2 次，东墙 4 次均领先。南墙比 v1.8 完整图回退。以上是单个录包的工程对照，不能据此推断真值精度或比赛排名。

## 历史版本 v1.8.0 · LibraryF 弯道、墙面与定位

[实验说明与复现](submission/libraryf/v18/README.md) · [全部 106 项](submission/libraryf/v18/comparison.md) · [逐对结果](submission/libraryf/v18/head-to-head.json) · [保留的 v1.7.0](https://github.com/2658183739/lightning-lm-libraryf-bounty3/tree/v1.7.0)

在同一份 LibraryF 录包上，按 v1.7 已公布的 106 项统计比较，**本版 106 项均低于 PR #6 的本地复跑值**，包括此前落后的 −1.5 秒低处窗口和东西墙。与 v1.7 相比，88 项改善、4 项持平、14 项回退。下表各项越低越好。

| 指标 | PR #6 | v1.7 | v1.8 |
|---|---:|---:|---:|
| 弯道回访高差 P90 | 13.00 cm | 10.23 cm | **9.70 cm** |
| 弯道回访高差 P95 | 18.30 cm | 14.10 cm | **13.40 cm** |
| 高差超过 20 cm 的格观测 | 675 | 405 | **358** |
| −1.5 秒窗口低处 P90 | 7.16 cm | 7.56 cm | **6.94 cm** |
| 固定原始点最大墙面角偏差 | 0.695° | 0.492° | **0.146°** |
| 导出地图最大墙面角偏差 | 0.870° | **0.576°** | 0.577° |
| 导出地图西墙 RMS | 33.14 cm | 64.47 cm | **26.60 cm** |
| 导出地图东墙 RMS | 24.61 cm | 45.20 cm | **19.23 cm** |

跨关键帧追踪大尺度墙面，限制补充扫描的倾角更新。运行时同时导出完整点云与定位地图，定位地图优先保留近地几何及跨高度的连续结构。定位急转时结合实测运动和配准分歧约束异常修正。

**如何解读**　106 项包含 90 项弯道统计、8 项相同原始点的几何统计及 8 项定位地图几何统计。定位地图保留 78.81% 的点和全部 74,581 个已占用的 1 米体素。换成完整点云复核为 **104/106**，东西墙 RMS 仍高于对照。100 对回访中有 66 对的全点 P90 更低。多个窗口共用数据，且参数在同一路线上筛选过，不能推断官方排名或未知场景表现。

```bash
# 无需 ROS，复核公开数据和核验程序
python3 -B submission/libraryf/v18/verify.py
python3 -B submission/libraryf/v18/test_verify.py

# ROS 2 Humble 环境，指定尚不存在的工作目录，楼梯包可选
bash submission/libraryf/v18/run.sh /data/libraryf_0.db3 /tmp/libraryf-18 /data/m20-front-stairs_0.db3
```

## v1.7.0 · 弯道回访与定位跟踪

[复现与完整结果](submission/libraryf/v17/README.md) · [106 项明细](submission/libraryf/v17/comparison.md) · [逐对数据](submission/libraryf/v17/head-to-head.json) · [保留的 v1.6.0](https://github.com/2658183739/lightning-lm-libraryf-bounty3/tree/v1.6.0)

同一份 LibraryF 录包，100 对弯道回访，16,745 次格观测。P90 表示九成观测的高差不超过该值。以下为本地回放，越低越好。

| 指标 | PR #6 本地复跑 | v1.6 | v1.7 |
|---|---:|---:|---:|
| 弯道回访高差 P90 | 13.00 cm | 10.32 cm | **10.23 cm** |
| 弯道回访高差 P95 | 18.30 cm | 14.26 cm | **14.10 cm** |
| 高差超过 20 cm 的格观测 | 675 | 408 | **405** |
| 固定原始点最大墙面角偏差 | 0.695° | 0.611° | **0.492°** |
| 导出地图最大墙面角偏差 | 0.870° | **0.550°** | 0.576° |
| 导出地图东墙 RMS | **24.61 cm** | 38.66 cm | 45.20 cm |

七组时间窗口的全点 P90 均低于 PR #6。低处点的 −1.5 s 窗口、导出地图的东西墙拟合仍落后。106 项相关统计中 91 项低于 PR #6，15 项高于它。这里的统计共用观测，调参也用过同一条路线，不能据此推断比赛排名。

用同一录包的图校正里程计检查定位，5,187 个比较时刻中，位置差超过 5 cm 的从 84 个降到 53 个，超过 10 cm 的从 2 个降到 0 个。最大偏差从 10.70 降到 8.54 cm，351 个近节点样本的 P95 从 1.24 升到 1.44 cm。[分段统计](submission/libraryf/v17/tracking-windows.json)反映同包一致性，绝对精度仍需独立真值验证。

```bash
# 无需 ROS 即可检查随仓库提供的统计
python3 submission/libraryf/v17/verify.py

# 完整回放，工作目录需尚未创建，楼梯数据路径可省略
bash submission/libraryf/v17/run.sh /data/libraryf_0.db3 /tmp/libraryf-17 /data/m20-front-stairs_0.db3
```

单独调用 [reproduce.sh](submission/libraryf/reproduce.sh) 时设置 `LIBRARYF_V17=1`。默认行为保留。以下按版本保留此前的实验结果。

## v1.6.0 · 弯道回访、墙面几何与急转定位

同一份 LibraryF 数据、100 对回访、16,745 次格观测。按每格两次回访高度中位数的绝对差计算 P90，九成观测的高差在该值以内。

| 离线自测，越低越好 | PR #6 本地复跑 | v1.5 | v1.6 |
|---|---:|---:|---:|
| 弯道回访高差 P90 | 13.00 cm | 10.39 cm | **10.32 cm** |
| 高差超过 20 cm 的格观测 | 675 | 415 | **408** |
| 固定原始点最大墙面角偏差 | 0.695° | 0.800° | **0.611°** |
| 导出地图最大墙面角偏差 | 0.870° | **0.254°** | 0.550° |
| 定位最大位置偏差，351 个近同步图节点 | — | 29.70 cm | **5.41 cm** |
| 全局点云大小，十进制 MB | — | 38.04 | **33.51** |

**建议先看[逐项比较](submission/libraryf/v16/comparison.md)和[定位对照与复现说明](submission/libraryf/v16/README.md)。** 七组时间偏移下，全点弯道 P90 均低于 PR #6。西墙拟合、导出地图东墙拟合、部分窗口的低处点和大偏差次数仍有差距。定位比较使用同包建图参考，缺少 PR #6 同口径定位结果。所有版本均在本包上选参，未获得独立真值或官方评分。

```bash
# 在仓库根目录核对已发布的统计，只需 Python 3
python3 submission/libraryf/v16/verify.py
# 完整离线复现需 ROS 2 Humble 与项目依赖。输出目录应尚未创建，楼梯包可选
bash submission/libraryf/v16/run.sh /data/libraryf_0.db3 /tmp/libraryf-16 /data/m20-front-stairs_0.db3
```

[固定版本 v1.6.0](https://github.com/2658183739/lightning-lm-libraryf-bounty3/tree/v1.6.0) · [逐对结果](submission/libraryf/v16/head-to-head.json) · [保留 v1.5.0](https://github.com/2658183739/lightning-lm-libraryf-bounty3/tree/v1.5.0)

**已有 v1.5 地图也可以单独升级定位。** 旧地图配合 v1.6 定位，351 个近同步点的最大偏差为 2.59 cm，图校正里程计参考下最大姿态偏差为 1.06°。上表只列同版本默认组合，两种地图的结果分开报告。

下方是各版本发布时的记录。单独调用 `reproduce.sh` 时，设置 `LIBRARYF_V16=1` 启用本版。原申请版保持默认。

## v1.5.0 · 弯道建图与低频输入

在同一份 LibraryF 数据上，按相同的 100 对回访、16,745 次格观测比较。弯道高差 P90 表示九成观测的两次回访高度差不超过该值，越低越好。

| 离线自测 | PR #6 本地复跑 | v1.4 | v1.5 |
|---|---:|---:|---:|
| 弯道高差 P90 | 13.00 cm | 11.40 cm | **10.39 cm** |
| 高差超过 20 cm | 675 | 483 | **415** |
| 导出地图最大墙面角偏差 | 0.870° | 0.516° | **0.254°** |
| 固定原始点最大墙面角偏差 | **0.695°** | 0.902° | 0.800° |
| 隔帧校正时弯道 P90 | — | 13.32 cm | **11.79 cm** |
| 正常频率建图峰值内存 | — | 1.39 GiB | **0.94 GiB** |

正常频率下，七组时间偏移的弯道 P90 均低于本地复跑的 PR #6。两次额外测试分别只给建图器偶数帧和奇数帧，使用同一份配置，P90 为 10.68 和 12.54 cm。原包的 191 次时间回退均有可用点进入地图。楼梯沿用 v1.4 的近场策略。所有参数都在同包上筛选，未取得独立真值或机载验证。

[结果、失败案例与复现说明](submission/libraryf/v15/README.md) · [七组弯道统计](submission/libraryf/v15/ref15-win.json) · [参数试验](submission/libraryf/v15/trials.json) · [固定版本](https://github.com/2658183739/lightning-lm-libraryf-bounty3/tree/v1.5.0)

```bash
# 仅核对随仓库提供的结果，使用 Python 3
python3 submission/libraryf/v15/verify.py
# 安装原工程依赖与 ROS 2 Humble 后完整回放。第三个数据路径可省略
bash submission/libraryf/v15/run.sh /data/libraryf_0.db3 /tmp/libraryf-15 /data/m20-front-stairs_0.db3
```

下方保留历版说明。单独调用 `reproduce.sh` 时默认仍为原申请版，v1.5 入口会自动设置 `LIBRARYF_V15=1`。

## v1.4.0 · 自适应扫描保留与延迟点融合

面向云深处赛道三的 M20 Pro 激光惯性建图实验。保留 718 个优化节点，在导出地图和定位索引时补入 1,094 帧真实扫描。对迟到点按时间去重、去畸变，再按局部几何筛选。

| 同包自测（弯道统计覆盖 100 对、16,745 次观测） | v1.0 | PR #6 本地复跑 | v1.4 |
|---|---:|---:|---:|
| 弯道高差 P90 | 14.81 cm | 13.00 cm | **11.40 cm** |
| 高差超过 20 cm 的观测 | 989 | 675 | **483** |
| 原生地图最大墙角偏差 | 0.581° | 0.870° | **0.516°** |
| 固定原始点最大墙角偏差 | 1.109° | **0.695°** | 0.902° |

191 次短时雷达时间回退均有部分点通过融合。模拟约 5 Hz 校正时四面墙可拟合。主包峰值内存约 1.39 GiB。所有结果均为同包离线自测，未覆盖机载实测。下方旧版表格采用不同的窗口和选格规则，不能直接比较数字。

[实验报告与复现](submission/libraryf/v14/README.md) · [逐窗口数据](submission/libraryf/v14/ref9-win.json) · [源代码标签](https://github.com/2658183739/lightning-lm-libraryf-bounty3/tree/v1.4.0)

```bash
# 已按原实验说明配置 ROS 2 Humble 和依赖后，在仓库根目录运行
bash submission/libraryf/v14/run.sh /data/libraryf_0.db3 /tmp/libraryf-14
```


## v1.0.0 原申请版

面向云深处开源悬赏 3 的 M20 Pro 激光惯性建图改进。本次提交使用同一份 LibraryF 原始录包，对照主图书馆的矩形轮廓和上方弯道回访的路面层叠。

[官方赛题](https://developer.deeprobotics.cn/community/t/3-15-000-libraryf/338) · [完整复现步骤](submission/libraryf/README.md) · [v1.0.0 地图与量测附件](https://github.com/2658183739/lightning-lm-libraryf-bounty3/releases/tag/v1.0.0)

| 同包离线对照 | 上游基线 | LibraryF 申请版 |
| --- | ---: | ---: |
| 主楼墙线最大正交／平行偏差 | 2.96° | **0.58°** |
| 主楼最长边／最短边 | 1.057 | **1.006** |
| 上方弯道回访高度差 P90，各解的共同可见网格内，固定 14 对原始扫描 | 89.67 cm | **10.78 cm** |
| 上方弯道回访高度差 P90，两解都覆盖的 1,552 个 XY 网格样本 | 67.74 cm | **7.85 cm** |

[主楼同尺度俯视图](https://github.com/2658183739/lightning-lm-libraryf-bounty3/releases/download/v1.0.0/roof-top.png) · [上方弯道同切带侧视图](https://github.com/2658183739/lightning-lm-libraryf-bounty3/releases/download/v1.0.0/upper-side.png)

基线锁定至 [Lightning-LM 上游提交 `9eb9f93`](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/commit/9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf)。两组离线建图使用相同的 M20 Pro 配置和原始输入。P90 指 90% 的样本高度差不超过表中数值。

## 建图改动

1. **提高回环约束可靠性。** [回环模块](src/core/loop_closing/verified_revisits.cc)在连续关键帧上验证回访一致性，并用多分辨率历史子图细化六自由度相对位姿。
2. **在原生保存前复核全局几何。** [建图后端](src/core/lio/laser_mapping.cc)用近邻和跨距离平面观测约束位姿图，以留出的观测复核更新。墙面观测充分支持两组近正交主方向时，再按支持强度加入弱航向约束。
3. **用更新后的关键帧位姿生成地图。** [原生保存路径](src/core/system/slam.cc)导出 `global.pcd` 和 `places.bin`。对照图与量测直接使用原生地图和关键帧输出。

## 复现与验收

- Ubuntu 22.04 x86_64、ROS 2 Humble、Release 构建，验证在 WSL2 完成。复现文档提供录包校验、两版独立构建、离线对照、1× 在线回放、同包定位和量测命令。
- LibraryF 全量 1× 在线回放收齐 11,098 帧点云和 213,167 条 IMU，生成 718 个关键帧。该次在线运行的两次原生保存均与申请版离线地图和定位索引的 SHA-256 一致。同包定位生成 5,216 条轨迹记录，期间有一次 DR 递推。
- 原始录包请向组委会获取。附件含两版原生地图和定位索引、对照图、量测报告、运行配置与校验值。上方个别回访位置仍有局部残差，5 Hz 和 M20 新路线实机表现待验证，最终达标情况由组委会验收。

其余设备、构建和部署流程见下方上游 Lightning-LM 使用手册。许可见 [LICENSE.txt](LICENSE.txt)。

---

</details>

</details>

## Lightning-LM

[![Discord](https://img.shields.io/badge/-Discord-5865F2?style=flat&logo=Discord&logoColor=white)](https://discord.gg/gdM9mQutC8)

![Seven 3D reconstructions](doc/images/seven-datasets-overview.png)

Watch the tutorial on [YouTube](https://youtu.be/1S8X03tm3-8?si=2YWOS35JFoj5kiHp)
or [Bilibili](https://b23.tv/jfz4q8u).

3D LiDAR mapping and localization for **Deep Robotics M20 Pro** and
**Lite3 EDU with Jetson AGX and Livox Mid360**. Supports **Ubuntu 20.04 / ROS 2 Foxy**
and **Ubuntu 22.04 / ROS 2 Humble** on x86-64 and ARM.

- **Recorded datasets:** follow sections [1](#1-install-and-build)–[4](#4-localize-a-recording).
- **Onboard robots:** deploy with [section 5](#5-deploy-from-a-laptop-to-the-robot),
  configure with [section 6](#6-connect-to-robots-and-sensor-drivers), then
  [map](#7-onboard-mapping) or [localize](#8-onboard-localization).
- **Diagnostics:** see [section 9](#9-diagnostics-and-reference).
- **AI assistants:** read [AGENTS.md](AGENTS.md) before working on the repository.

Expand only the sections you need. Examples use `~/lightning-lm` as the checkout
or deployment directory; adjust each `cd` if yours is elsewhere. Run shell commands
in Bash. Labels identify whether a command runs on the laptop, AOS, NOS, or AGX.

<a id="1-install-and-build"></a>
<details>
<summary><strong>1. Install and build on a workstation</strong></summary>

Download and extract this repository, or clone it into `~/lightning-lm`.
In a fresh workstation terminal:

```bash
cd ~/lightning-lm
source /opt/ros/humble/setup.bash
bash scripts/install_dep.sh
bash scripts/build.sh
source scripts/setup.bash
ros2 pkg executables lightning
```

For Ubuntu 20.04, replace the ROS setup line with
`source /opt/ros/foxy/setup.bash`. Use a separate build directory/checkout for each
ROS distribution. The installer provides the build dependencies and viewers.
Use [section 5](#5-deploy-from-a-laptop-to-the-robot) for a robot without internet.

<details>
<summary>1.1 Rebuilds and compiler resources</summary>

Keep `build`, `build-pangolin`, `.deps`, and `install`. After editing sources,
source the matching ROS installation and rerun `bash scripts/build.sh` from the
repository root. Unchanged files are skipped; `ccache`, when available, reuses
matching previous compilations. Check its statistics with `ccache -s`.

The workstation build uses the available CPUs. To limit memory demand:

```bash
cd ~/lightning-lm
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 bash scripts/build.sh
```

Release is the default. For debug symbols, prefix the build command with
`CMAKE_BUILD_TYPE=RelWithDebInfo`. On robots, use `scripts/build_robot.sh`, which
selects a CPU/RAM budget automatically.

</details>
</details>

<a id="2-select-a-sensor-and-recording"></a>
<details>
<summary><strong>2. Select a sensor and recording</strong></summary>

| Robot / sensor | Preset | LiDAR topic | IMU topic |
|---|---|---|---|
| M20 Pro | `config/m20_pro.yaml` | `/LIDAR/POINTS` (`PointCloud2`) | `/IMU` |
| Lite3 EDU / Mid360 | `config/mid360.yaml` | `/livox/lidar` (`CustomMsg`) | `/livox/imu` |

In **each workstation mapping or localization terminal**, load the environment
and set the paths below. `BAG` accepts a SQLite bag directory or `.db3` file.
Choose a new map directory for mapping; select an existing one for localization.

```bash
cd ~/lightning-lm
source scripts/setup.bash
export CONFIG="$PWD/config/mid360.yaml"
export BAG="/absolute/path/to/recording"
export MAP="$PWD/data/my_map"
```

For M20 Pro, use `config/m20_pro.yaml`. Use the same sensor calibration for mapping
and localization. Live Lite3 with the internal IMU uses a runtime copy created by
[AGX setup](#62-lite3-edu-with-agx-mid360).

Both presets use `loop_closing.ndt_score_th: 0.6` for offline and online mapping.
A loop candidate must score above this value before graph checks. Localization
has [separate confidence thresholds](#terminal-status).

<details>
<summary>2.1 Calibration, timestamps, and headless operation</summary>

Extrinsics follow `p_imu = R * p_lidar + T`. The recording presets use translations
`[0, 0, 0]` for M20 and `[0, 0, 0.28]` for the tested Mid360 mounting. The latter
is mounting-specific, not the Livox internal-IMU translation.

LiDAR headers, per-point times, and IMU headers must share a consistent time base.
M20 point timestamps are absolute seconds; Livox point offsets are nanoseconds
from the scan header. IMU units are rad/s and m/s². Playback rate changes processing
speed, not acquisition timestamps. The estimator does not calibrate clock offsets;
publishing `/clock` cannot repair incorrect sensor timestamps.

Both presets estimate full 3D motion without fixed-height or planar constraints.
M20 uses inertial translation; Mid360 uses constant-velocity translation with gyro
rotation. See [implementation notes](doc/implementation.md) for the models.

Dataset applications open a Pangolin viewer when `system.with_ui: true`.
Use an OpenGL desktop with `DISPLAY` set. For headless processing, copy the preset,
set `system.with_ui: false` in that copy, and point `CONFIG` to it.

</details>
</details>

<a id="3-map-a-recording"></a>
<details>
<summary><strong>3. Map a recording</strong></summary>

Prepare the application terminal using [section 2](#2-select-a-sensor-and-recording).
Choose either offline processing or online playback.

<a id="31-offline-mapping"></a>
<details>
<summary><strong>3.1 Offline mapping</strong></summary>

```bash
cd ~/lightning-lm
ros2 run lightning run_slam_offline \
  --config "$CONFIG" --input_bag "$BAG" --map_path "$MAP"
```

At completion, the application saves the map, prints `map saved`, and closes
the viewer. Nonempty map output directories are protected from overwriting.

</details>

<a id="32-online-mapping"></a>
<details>
<summary><strong>3.2 Online mapping</strong></summary>

Start the application in the prepared terminal:

```bash
cd ~/lightning-lm
ros2 run lightning run_slam_online --config "$CONFIG"
```

In a second workstation terminal, source the environment and play the recording:

```bash
cd ~/lightning-lm
source scripts/setup.bash
export BAG="/absolute/path/to/recording"
ros2 bag play "$BAG" --rate 1.0
```

After playback finishes, save from that second terminal:

```bash
cd ~/lightning-lm
ros2 service call /lightning/save_map lightning/srv/SaveMap "{map_id: online_map}"
```

Wait for `response: 0`, then press **Ctrl+C** in the mapping terminal. The map is
saved under `data/online_map/` in the mapping application's working directory.
Use a new `map_id` for each run. Online mapping requires this explicit save.

</details>

<details>
<summary>3.3 Map files</summary>

Keep the **complete map directory**:

| File | Purpose |
|---|---|
| `global.pcd` | Full saved point cloud. |
| `index.txt` and numbered `.pcd` tiles | Required for localization. |
| `places.bin` | Mapping views used by automatic global initialization. |
| `map_view.json`, when present | Onboard saved-map display leveling. |

`places.bin` is generated automatically when mapping saves a map. Older maps
without it can use default/manual initialization; remap to create the index.
Optional `*_dyn.pcd` layers are not loaded by the supplied presets.

</details>

<a id="34-view-a-saved-map"></a>
<details>
<summary><strong>3.4 View a saved map on the workstation</strong></summary>

```bash
cd ~/lightning-lm
export MAP="$PWD/data/my_map"
pcl_viewer "$MAP/global.pcd" -ps 2
```

Select `data/online_map` instead for the online example. `-ps 2` sets point size;
press **h** in the window for controls. The dependency installer includes
`pcl-tools`. To render on the robot and forward the window, use
[section 7.5](#75-view-a-saved-map-separately).

</details>
</details>

<a id="4-localize-a-recording"></a>
<details>
<summary><strong>4. Localize a recording</strong></summary>

Stop mapping. Prepare the terminal using [section 2](#2-select-a-sensor-and-recording),
with `MAP` pointing to the complete saved map directory. Localization preserves
the map and writes accepted poses as `timestamp x y z qx qy qz qw` rows.
An existing trajectory file at the selected path is replaced.

<a id="41-offline-localization"></a>
<details>
<summary><strong>4.1 Offline localization</strong></summary>

```bash
cd ~/lightning-lm
ros2 run lightning run_loc_offline \
  --config "$CONFIG" --input_bag "$BAG" --map_path "$MAP" \
  --trajectory "$PWD/localization.tum"
```

</details>

<a id="42-online-localization"></a>
<details>
<summary><strong>4.2 Online localization</strong></summary>

```bash
cd ~/lightning-lm
ros2 run lightning run_loc_online \
  --config "$CONFIG" --map_path "$MAP" \
  --trajectory "$PWD/localization_online.tum"
```

In a second workstation terminal:

```bash
cd ~/lightning-lm
source scripts/setup.bash
export BAG="/absolute/path/to/recording"
ros2 bag play "$BAG" --rate 1.0
```

The viewer shows the reference map, scan, and trajectory. After playback, press
**Ctrl+C** in the localization terminal to close the viewer and flush the trajectory.

</details>

<a id="43-initialization"></a>
<details>
<summary>4.3 Starting location and automatic initialization</summary>

Default initialization starts near the map's saved starting pose. It searches
heading around that position, so replaying the mapping recording normally works
without an initial estimate. It does not search all positions in the map.

To start elsewhere, add `--global_init` to either localization command. This
requires the map's `places.bin`. It recognizes mapped views, rejects competing
locations, and confirms agreement across three observations before publishing a
pose. Repeated structures, poor overlap, or map drift can prevent correct
recognition; a high score alone does not establish the correct location.

Keep the robot stationary during IMU initialization. A recording cut during a
turn can corrupt the initial gyro bias even if place recognition succeeds. An
offline run fails if input ends before localization initializes.

For a manual starting estimate, publish
`geometry_msgs/msg/PoseWithCovarianceStamped` on `/initialpose`, with
`header.frame_id: map`. RViz's **2D Pose Estimate** supplies a starting guess;
estimation remains 3D. Online pose output is `/lightning/pose`, with
`map` → `base_link` on `/tf`. Onboard commands use separate TF/initial-pose topics
as described in [section 8.4](#84-onboard-initialization).

</details>
</details>

<a id="5-deploy-from-a-laptop-to-the-robot"></a>
<details>
<summary><strong>5. Deploy from a laptop to the robot</strong></summary>

Transfer sources, then build on the robot. Standard robot environments already
have the required dependencies and need no external internet for this build.
Choose the M20 or Lite3 subsection after creating the archive.

<a id="51-laptop-prepare-the-source-archive"></a>
<details>
<summary><strong>5.1 Laptop: prepare the source archive</strong></summary>

From your downloaded ZIP or Git checkout:

```bash
cd ~/lightning-lm
tar -czf /tmp/lightning-source.tar.gz --exclude='__pycache__' --exclude='*.pyc' \
  CMakeLists.txt package.xml cmake config scripts src msg srv \
  thirdparty/Pangolin-0.9.3.zip thirdparty/Sophus thirdparty/livox_ros_driver \
  README.md AGENTS.md LICENSE.txt doc
```

This includes local source edits and bundled source dependencies. It excludes
workstation binaries, maps, logs, and saved robot configuration.

</details>

<a id="52-m20-pro-aos"></a>
<details>
<summary><strong>5.2 M20 Pro: transfer and build on AOS</strong></summary>

On the laptop:

```bash
export AOS=10.21.33.103
scp /tmp/lightning-source.tar.gz "user@$AOS:~/"
ssh "user@$AOS"
```

For the additional adapter address, set `AOS=10.21.41.1` instead.
In the **AOS terminal**:

```bash
mkdir -p ~/lightning-lm
tar -xzf ~/lightning-source.tar.gz --touch -C ~/lightning-lm
cd ~/lightning-lm
source /opt/ros/foxy/setup.bash
bash scripts/build_robot.sh
source scripts/setup.bash
ros2 pkg executables lightning
ros2 interface show lightning/srv/SaveMap
ros2 interface show lightning/msg/SlamInput
ros2 interface show livox_ros_driver2/msg/CustomMsg
```

Continue with [M20 setup](#61-m20-pro).

</details>

<a id="53-lite3-edu-with-agx"></a>
<details>
<summary><strong>5.3 Lite3 EDU: transfer and build on AGX</strong></summary>

On the laptop:

```bash
export JUMP=ysc@192.168.2.1
export AGX=ysc@192.168.1.45
scp -o HostKeyAlias=lightning-agx -J "$JUMP" \
  /tmp/lightning-source.tar.gz "$AGX:~/"
ssh -Y -C -o HostKeyAlias=lightning-agx -J "$JUMP" "$AGX"
```

In the **AGX terminal**:

```bash
mkdir -p ~/lightning-lm
tar -xzf ~/lightning-source.tar.gz --touch -C ~/lightning-lm
cd ~/lightning-lm
source /opt/ros/humble/setup.bash
bash scripts/build_robot.sh
source scripts/setup.bash
ros2 pkg executables lightning
ros2 interface show lightning/srv/SaveMap
ros2 interface show lightning/msg/SlamInput
ros2 interface show livox_ros_driver2/msg/CustomMsg
```

Continue with [AGX/Mid360 setup](#62-lite3-edu-with-agx-mid360).

</details>

<details>
<summary>5.4 Build settings and subsequent updates</summary>

`build_robot.sh` checks dependencies, builds Pangolin and Lightning-LM, and
installs into this checkout. It selects at most four jobs according to available
RAM. On RK3588 it uses the four A76 cores at reduced scheduling priority; AGX
retains its available CPU affinity. Runtime CPU placement is separate.

To inspect requirements and selected resources without building:

```bash
cd ~/lightning-lm
source /opt/ros/humble/setup.bash
bash scripts/build_robot.sh --check
```

Use Foxy on AOS. Missing dependencies are reported rather than downloaded
implicitly; transfer any required packages matching the robot's Ubuntu/ARM
installation before using `--offline /path/to/packages`.

For code updates, repeat the archive/transfer/extract/build commands for your
robot. Keep the existing build directories to reuse compiled objects and cache
entries. To reduce compiler jobs, prefix the build with
`CMAKE_BUILD_PARALLEL_LEVEL=2`. Preserve the robot's sensor clock synchronization.
Existing `data/onboard.yaml` settings survive source updates; see
[configuration changes](#64-saved-configuration).

</details>
</details>

<a id="6-connect-to-robots-and-sensor-drivers"></a>
<details>
<summary><strong>6. Connect to robots and prepare sensors</strong></summary>

Complete deployment first. Use your robot's connection command for each new
terminal. Ubuntu can display forwarded RViz windows through standard SSH; on
Windows, use an X server such as MobaXterm with X11 forwarding enabled.

<a id="61-m20-pro"></a>
<details>
<summary><strong>6.1 M20 Pro</strong></summary>

**Relay:** from a laptop terminal, connect to NOS and start point-cloud access:

```bash
ssh user@10.21.31.106
```

On **NOS**:

```bash
sudo systemctl start multicast-relay.service
sudo systemctl status multicast-relay.service
exit
```

Optionally run `sudo systemctl enable multicast-relay.service` on NOS to start it
after reboot. Leave firmware sensor and control services running.

**Each AOS terminal:** connect from your laptop's graphical desktop:

```bash
ssh -Y -C user@10.21.33.103
```

Use `ssh -Y -C user@10.21.41.1` for the additional adapter address.
On **AOS**, enter the deployment directory and a root application shell:

```bash
cd ~/lightning-lm
sudo env DISPLAY="$DISPLAY" XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" bash
export LIGHTNING_DIR=/home/user/lightning-lm
cd "$LIGHTNING_DIR"
```

This preserves the new connection's X11 authorization. The explicit root-shell
path assumes the standard `user` deployment; adjust it if installed elsewhere.
`LIGHTNING_DIR` carries this path into the shared commands and tmux sessions.

**Configure once**, in that root shell:

```bash
cd "$LIGHTNING_DIR"
source /opt/robot/scripts/setup_ros2.sh
python3 scripts/onboard.py configure m20
python3 scripts/onboard.py status
```

Proceed when `status` prints **SUCCESS**. Later onboard commands load their own
ROS/DDS environment and saved settings; no repeated exports are needed. For a
manual sensor check with direct `ros2` commands, source the firmware environment:

```bash
cd "$LIGHTNING_DIR"
source /opt/robot/scripts/setup_ros2.sh
ros2 topic hz /LIDAR/POINTS
```

</details>

<a id="62-lite3-edu-with-agx-mid360"></a>
<details>
<summary><strong>6.2 Lite3 EDU with AGX and Mid360</strong></summary>

**Each AGX terminal:** connect directly through the robot from a new laptop
terminal, including for RViz:

```bash
ssh -Y -C -o HostKeyAlias=lightning-agx -J ysc@192.168.2.1 ysc@192.168.1.45
```

Verify the host identity when first connecting or if its key changes. The jump
host needs no X server. On **AGX**, prepare each new terminal:

```bash
cd ~/lightning-lm
export LIGHTNING_DIR="$PWD"
```

Then configure the deployment **once**:

```bash
cd "$LIGHTNING_DIR"
python3 scripts/onboard.py configure agx
```

The full Livox driver must already be built in its own workspace. Configuration
finds a unique installed workspace; if ambiguous, specify it explicitly:

```bash
cd "$LIGHTNING_DIR"
python3 scripts/onboard.py configure agx --driver-workspace /path/to/livox_driver_workspace
```

The default launch file is `msg_MID360s_launch.py`. For an original Mid360, add
`--driver-model mid360` to `configure agx`. This repository includes Livox message
definitions, not the hardware driver.

**Start the driver** in a separate AGX terminal, preferably inside
[tmux](#63-keep-running-through-ssh-disconnects-with-tmux):

```bash
cd "$LIGHTNING_DIR"
python3 scripts/onboard.py lidar
```

The driver supplies both `/livox/lidar` and `/livox/imu`. Keep one driver running
across mapping/localization sessions; restart it only after it stops or AGX
reboots. An existing working driver is reused, not moved into tmux.

**Check readiness** in the application terminal:

```bash
cd "$LIGHTNING_DIR"
python3 scripts/onboard.py status
```

Proceed when it prints **SUCCESS**. Later commands load the saved environment
automatically. Driver, algorithm, and viewer use ROS domain 42 and localhost DDS;
the driver still receives LiDAR packets through Ethernet.

<details>
<summary>6.2.1 Internal-IMU calibration</summary>

The [Mid360 manual](https://terra-1-g.djicdn.com/851d20f7b9f64838a34cd02351370894/Livox/Livox_Mid-360_User_Manual_EN.pdf)
and [Mid360s manual, page 22](https://terra-1-g.djicdn.com/65c028cd298f4669a7f0e40e50ba1131/Mid-360S/UM/20260601/Livox_Mid-360s_User_Manual_en.pdf#page=22)
place the internal IMU at `[0.011, 0.02329, -0.04412]` metres in LiDAR coordinates,
with parallel axes. For this project's `p_imu = R * p_lidar + T` convention,
`configure agx` uses identity rotation and `T = [-0.011, -0.02329, 0.04412]`.
Keep the driver's point-cloud transform at identity when using these values.

This is separate from a robot URDF's LiDAR-to-body transform. The recording preset
is preserved; the internal-IMU values live in the generated runtime YAML.

</details>
</details>

<a id="63-keep-running-through-ssh-disconnects-with-tmux"></a>
<details>
<summary><strong>6.3 Tmux: create, detach, reconnect, and stop</strong></summary>

Tmux keeps the driver's or algorithm's terminal alive on the robot when SSH
or Wi-Fi disconnects. Complete configuration first. Use **root on M20 AOS** and
**ysc on AGX**; sessions belong to the host and account that created them.
Check installation with `tmux -V` (Ubuntu package `tmux`).

<a id="632-start-mapping-or-localization"></a>
**Create an algorithm session** in the prepared robot shell:

```bash
cd "$LIGHTNING_DIR"
tmux new-session -s lightning -c "$LIGHTNING_DIR"
```

Inside it, set the path for the shared commands, then run
[mapping](#71-start-mapping) or [localization](#81-load-the-map-and-start-localization):

```bash
export LIGHTNING_DIR="$PWD"
```

Run one algorithm at a time.

<a id="631-keep-the-agx-lidar-driver-running"></a>
**Create a separate AGX driver session**, then run the driver command from 6.2:

```bash
cd "$LIGHTNING_DIR"
tmux new-session -s lightning-lidar -c "$LIGHTNING_DIR"
```

Inside the driver session, also run `export LIGHTNING_DIR="$PWD"` before the
driver command. Skip this session on M20. Tmux cannot adopt a driver already running in
another terminal; that original terminal must remain open until you stop it.

**Detach:** press **Ctrl+B**, release, then press **D**. The application keeps
running; you can now close SSH.

<a id="633-find-and-reconnect-to-sessions"></a>
**Find and reconnect:** reconnect to the same robot/account using 6.1 or 6.2:

```bash
tmux list-sessions
tmux attach-session -d -t lightning
```

Use `-t lightning-lidar` for the driver. `-d` detaches an old SSH client while
preserving the process. Attach to an existing session instead of creating a
duplicate. **Ctrl+B, then S** also lists sessions inside tmux.

<a id="635-stop-sessions-cleanly"></a>
**Stop:** save the map first using [7.3](#73-save-the-map), then attach to the
algorithm session and press **Ctrl+C**. Wait for the shell prompt and type `exit`.
Do the same for the driver session when it is no longer needed. To remove an
already-stopped session:

```bash
tmux kill-session -t lightning
tmux list-sessions
```

“No server running” is normal after the last session ends. Tmux survives SSH
loss, not a robot reboot or an application crash. Viewers run outside tmux;
[7.2](#72-view-the-location-lidar-and-trajectory) explains reopening their windows.

</details>

<a id="64-saved-configuration"></a>
<details>
<summary>6.4 Saved configuration and parameter changes</summary>

`configure` saves deployment settings in `data/onboard.json` and sensor parameters
in `data/onboard.yaml`. Every `onboard.py` command loads them automatically.
SSH display credentials always come from the current connection.

| Default | M20 Pro | Lite3 EDU / AGX |
|---|---|---|
| Sensor preset | `m20_pro.yaml` | `mid360.yaml` with internal-IMU extrinsics |
| Pangolin | Disabled | Disabled |
| `fasterlio.skip_lidar_num` | `2` | `2` |
| `loop_closing.ndt_score_th` | `0.6` | `0.6` |
| Runtime CPU placement | Estimation: 7; RViz: 6 | Inherited available CPUs |

Scan skipping applies LiDAR corrections every second scan, approximately 5 Hz for
10 Hz input. IMU prediction and deskewing still process every scan. Dataset presets
keep scan skipping at `0`.

**Existing configurations are preserved.** Transferring updated sources and
rerunning `configure` does not replace `data/onboard.yaml`. To change a parameter,
edit its existing entry in that file and restart the algorithm; a YAML-only change
needs no rebuild. Preserve the sensor calibration when updating defaults.

To deliberately replace the runtime configuration, add
`--config /path/to/calibrated_sensor.yaml` to your robot's `configure` command.
The supplied calibration and scan-skipping settings are retained; Pangolin is
disabled. See [implementation notes](doc/implementation.md) for parameter details.

</details>
</details>

<a id="7-onboard-mapping"></a>
<details>
<summary><strong>7. Onboard mapping</strong></summary>

Complete [section 6](#6-connect-to-robots-and-sensor-drivers). Use the prepared
root shell on M20 or `ysc` shell on AGX; both set `LIGHTNING_DIR` to the deployment
directory. Leave the sensors running and keep the robot stationary during
initialization.

<a id="71-start-mapping"></a>
<details>
<summary><strong>7.1 Start mapping</strong></summary>

Inside the prepared application terminal or tmux session:

```bash
cd "$LIGHTNING_DIR"
python3 scripts/onboard.py status
python3 scripts/onboard.py slam
```

Start only after `status` reports **SUCCESS**. To record the inputs for later
debugging, use `python3 scripts/onboard.py slam --record-bag` instead of `slam`.
Recording is off by default; see [7.4](#74-record-and-replay) for the saved files
and replay command. Terminal fields are explained in [section 9.1](#terminal-status).

</details>

<a id="72-view-the-location-lidar-and-trajectory"></a>
<a id="634-reopen-rviz-after-reconnecting"></a>
<details>
<summary><strong>7.2 Open or reopen the live RViz window</strong></summary>

From a **new laptop terminal**, use the complete X11 connection command for
[M20](#61-m20-pro) or [AGX](#62-lite3-edu-with-agx-mid360). Enter the M20 root shell
as documented there. Stay **outside tmux**. On the robot:

```bash
cd "$LIGHTNING_DIR"
echo "$DISPLAY"
python3 scripts/onboard.py rviz
```

`DISPLAY` must be nonempty. The window shows the current LiDAR scan, a red
location arrow, and a yellow trajectory. It does not show the full map.

After an SSH disconnect, reconnect and run these commands again. The new window
recovers the retained trajectory if the algorithm is still running in tmux.
An old X11 window cannot migrate to a new connection. Restarting the algorithm
starts a new trajectory.

Scans/poses update at up to 5 Hz; the retained path refreshes at 1 Hz. RViz is
limited to 5 FPS, with actual rendering dependent on the connection. To see the
whole route, change **Target Frame** from `lightning_lidar` to `map` and zoom out.
Historical trail points retain their estimates from when they were recorded.

</details>

<a id="73-save-the-map"></a>
<details>
<summary><strong>7.3 Save the map and stop mapping</strong></summary>

In another prepared terminal on the **same robot computer/account**:

```bash
cd "$LIGHTNING_DIR"
python3 scripts/onboard.py save onboard_map
```

Wait for `response: 0`. The map is saved to `data/onboard_map/` under the mapping
application's working directory. Use a new map ID for each run and keep the
[complete directory](#3-map-a-recording).

Then press **Ctrl+C** in the mapping terminal. If recording was enabled, wait
for **SLAM recording complete** and the shell prompt before ending the session.
Close the live RViz window separately. The sensor driver can remain running for
localization or another mapping run.

</details>

<a id="74-record-and-replay"></a>
<details>
<summary>7.4 Record and replay SLAM inputs</summary>

`slam --record-bag` saves a session under `log/lightning-.../`; its path is printed
at startup. Keep the whole directory: `slam_input/` is the ROS 2 bag,
`slam_config.yaml` is the runtime configuration, and `recording.yaml` reports
completion and input counts alongside the detailed log.

The bag contains synchronized inputs actually used by SLAM: selected LiDAR
points before deskewing and their paired IMU samples. Initialization and
correction-skipped scans are included, so 10 Hz input normally remains about
10 recorded groups per second with `skip_lidar_num: 2`. Raw discarded points,
unpaired samples, maps, and visualization topics are excluded.

The writer runs separately with a bounded buffer. If storage cannot keep up,
it reports **INCOMPLETE** while SLAM continues. `complete: true` and zero
`unrecorded_scans` in `recording.yaml` confirm recorder coverage; they do not rule
out earlier DDS/input-queue losses. Check the detailed log too.

**Replay on the workstation** after copying the session directory:

```bash
cd ~/lightning-lm
source scripts/setup.bash
export SESSION="/absolute/path/to/copied/lightning-session"
ros2 bag info "$SESSION/slam_input"
ros2 run lightning run_slam_offline \
  --config "$SESSION/slam_config.yaml" \
  --input_bag "$SESSION/slam_input" --replay_recording \
  --map_path "$PWD/data/replayed_map"
```

Choose a new output directory. `--replay_recording` is required because these
bags contain `lightning/msg/SlamInput`, not raw driver topics. Replay preserves
synchronized sensor values and grouping, not onboard thread scheduling.

For a live replay viewer, copy `slam_config.yaml`, set `system.with_ui: true`
in that copy, and pass it as `--config` from an OpenGL desktop. Onboard session
configs disable this viewer by default. Direct mapping executables also accept
`--record_bag` to create this recording format.

</details>

<a id="75-view-a-saved-map-separately"></a>
<details>
<summary><strong>7.5 View a saved map on the robot</strong></summary>

In a fresh X11-forwarded robot terminal, outside tmux:

```bash
cd "$LIGHTNING_DIR"
python3 scripts/onboard.py rviz --map data/onboard_map
```

The map renders on the robot and SSH forwards the window. No driver or estimator
is required. Close the window or press **Ctrl+C** in this terminal to stop the
viewer and its map publisher. If prompted to save RViz settings, choose **Discard**;
this concerns the temporary display configuration, not the map.

<details>
<summary>7.5.1 Display orientation and point budget</summary>

The viewer accepts a map directory or `.pcd` file and fits the camera to the
cloud. It uniformly samples at most 500,000 points for display; `--max-points 100000`
reduces rendering load. Files remain unchanged. X11 drawing still uses Wi-Fi
bandwidth even though the point cloud stays onboard.

For maps saved through the onboard launcher, `map_view.json` records startup
gravity for a level display. The PCDs, map tiles, estimated poses, and calibration
retain their original coordinates. Keep the sidecar with its map.

Use `--original-frame` to disable display leveling. Older maps without the sidecar
retain their original frame; `--up X Y Z` accepts an upward vector measured in
that map's initial IMU frame. Do not use current gravity from an unrelated pose
or substitute the robot's body mounting for LiDAR-to-IMU calibration.

</details>
</details>
</details>

<a id="8-onboard-localization"></a>
<details>
<summary><strong>8. Onboard localization</strong></summary>

Stop mapping first. Use the same prepared robot account, saved configuration,
and running sensor driver as in [section 6](#6-connect-to-robots-and-sensor-drivers).

<a id="81-load-the-map-and-start-localization"></a>
<details>
<summary><strong>8.1 Start localization</strong></summary>

Inside the prepared application terminal or tmux session:

```bash
cd "$LIGHTNING_DIR"
python3 scripts/onboard.py status
python3 scripts/onboard.py localize data/onboard_map --global-init
```

Proceed only when `status` reports **SUCCESS**. `--global-init` searches the
mapping views in `places.bin`, allowing a start away from the mapping origin.
Keep the robot stationary during IMU initialization and wait for a confirmed
location. For an older map without `places.bin`, use default/manual initialization
as described in 8.4.

</details>

<a id="82-view-the-location-lidar-and-trajectory"></a>
<details>
<summary><strong>8.2 View localization</strong></summary>

Close any viewer from the previous mapping run and use the
[RViz connection and command in 7.2](#72-view-the-location-lidar-and-trajectory).
It shows the current scan, accepted location, and retained localization trajectory.
The reference map is used onboard without being displayed.

Before initialization succeeds the display remains empty. Rejected matches leave
the last valid scan/pose visible; check the terminal if the display stops updating.

</details>

<a id="83-stop-localization"></a>
<details>
<summary><strong>8.3 Stop localization</strong></summary>

Press **Ctrl+C** in the localization terminal and wait for the shell prompt.
Accepted map poses are written to `data/localization_onboard.tum`; an existing
trajectory at that path is replaced. The reference map is preserved.

Close RViz separately. When finished with all runs, stop the AGX driver you
started. Leave the robot's firmware sensor and control services running.

</details>

<a id="84-onboard-initialization"></a>
<details>
<summary>8.4 Initialization and ROS topics</summary>

Automatic recognition requires distinctive overlap and matching calibration;
see [initialization behavior](#43-initialization). Without `--global-init`, start
near the mapping origin or supply a manual estimate. RViz's **2D Pose Estimate**
tool publishes to `/lightning/initialpose` with frame `map`. A manual estimate
overrides a pending automatic search. Use a full 3D pose for a different floor
or a map whose Z axis is tilted.

The launcher remaps TF to avoid M20 firmware conflicts:

| Output/input | Topic |
|---|---|
| Estimator pose | `/lightning/pose` |
| Live scan / matching pose | `/lightning/current_scan` / `/lightning/current_pose` |
| Retained trajectory | `/lightning/trajectory` |
| Lightning transforms | `/lightning/tf`, `/lightning/tf_static` |
| Manual initial pose | `/lightning/initialpose` |

The RViz child frame is `lightning_lidar`; its pose/scan timestamps correspond to
the same accepted scan. The map format is shared with dataset workflows; transfer
the complete directory and use the appropriate calibration.

</details>
</details>

<a id="9-results-and-onboard-resources"></a>
<a id="9-diagnostics-and-reference"></a>
<details>
<summary><strong>9. Diagnostics and reference</strong></summary>

<a id="terminal-status"></a>
<details>
<summary>9.1 Terminal status, confidence, velocity, and logs</summary>

Mapping/localization refresh a compact display once per second on a terminal.
Warnings, errors, and map-save events stay in scrollback; repeated warnings are
counted. Full diagnostics are saved under the `log/` session path printed at
startup. Redirected output uses plain periodic summaries.

| Field | Meaning |
|---|---|
| LiDAR / IMU / LIO Hz | Wall-time receive/correction rates; offline processing can exceed recorded sensor frequency. |
| `matches accepted/total` | Accepted scan-to-map matches out of attempted matches. |
| `score` / `confidence` | NDT matching score: higher means stronger geometric agreement, not a probability or percentage. It can exceed 1. |
| `accepted` / `rejected` | Latest match decision; rejected matches do not update the displayed map position. |
| `LIO xyz` / `Map xyz` | Mapping odometry / last accepted map position, in metres. |
| `vel_norm` / `v_norm` | Estimated 3D odometry speed in m/s, available in detailed motion-prediction diagnostics. |

Localization initialization requires confidence `1.8`; tracking defaults to `1.0`.
Matches must also converge and be finite; global initialization adds ambiguity
and confirmation checks. These are separate from the mapping loop threshold.

Velocity is estimated from sensor timestamps, not commanded robot speed or
workstation processing rate. The compact display omits velocity; conditional
`vel_norm`/`v_norm` log entries are not emitted for every scan, so absence does
not mean zero speed.

To change terminal output, append `--console=plain` or `--console=verbose` to a
mapping/localization command. These flags also work with `onboard.py slam` and
`onboard.py localize`. Default `auto` selects refreshing output when supported.

</details>

<details>
<summary>9.2 Sensor delivery, DDS, and blank windows</summary>

`onboard.py status` checks both sensor streams and reports **SUCCESS** or
**NOT READY**, with missing topics/publishers and a next step. It also reports an
existing estimator. `status --json` returns the raw report; exit status is 0 for
successful delivery and 1 for a missing stream or failed check. Topic discovery
alone does not prove delivery. This short check does not establish clock alignment,
calibration, or sustained performance.

For direct ROS commands, source `scripts/setup.bash` in every application/player
terminal; on M20 source the firmware environment in the root shell as shown in
6.1. `onboard.py` configures its child processes, not the parent shell.

The supplied Fast DDS profile uses a 64 MiB shared-memory segment per participant
and an 8 MiB message limit. Both presets subscribe best effort and can receive
reliable publishers too. Apply the same profile/domain in the physical driver's
own workspace before restarting it; do not source Lightning-LM's message-only
Livox overlay into the full driver workspace. Shared memory applies on one host;
cross-host UDP and Wi-Fi capacity need separate checks. Reduce playback `--rate`
if processing falls behind.

For Qt `could not connect to display` or an `xcb` error, check `echo "$DISPLAY"`
in a fresh `ssh -Y -C` session from the laptop desktop. ROS exports cannot add X11
forwarding to an existing plain SSH connection. Keep the SSH-assigned display and
authorization; do not replace them with `:0` or a laptop address. The launcher
selects software OpenGL for forwarded RViz.

If a window opens but is empty, check sensor delivery and localization
initialization first, then adjust the camera. For Pangolin, use the mouse to
rotate/pan/zoom and enable **Follow** to track the robot. For RViz, inspect display
status and use the target-frame controls in 7.2.

</details>

<details>
<summary>9.3 Validation and resource limits</summary>

The seven-recording reference qualification covered offline/online mapping and
localization on Humble/x86 with visualization and 1× online playback. Its original
sources/settings and limitations are preserved in [doc/validation.md](doc/validation.md);
it is a historical reference, not a fresh qualification of every later change.
Library F retains visible revisit misalignment, and there is no surveyed ground
truth. Operational success does not guarantee perfect reconstruction.

Onboard localization matches at up to 5 Hz; sensor queues are bounded and distant
map tiles are unloaded. Mapping memory grows with route length because loop
closure retains keyframes. Stationary robot checks and workstation memory figures
do not establish moving-route CPU/RAM limits. See
[implementation and resource notes](doc/implementation.md) for details.

</details>
</details>

<a id="10-maintenance-and-license"></a>
<details>
<summary><strong>10. Maintenance and license</strong></summary>

[AGENTS.md](AGENTS.md) guides AI agents on repository boundaries, platform support,
algorithm invariants, deployment, and verification. Technical explanations are in
[doc/implementation.md](doc/implementation.md); historical qualification evidence
is in [doc/validation.md](doc/validation.md).

Based on [Lightning-LM](https://github.com/gaoxiang12/lightning-lm).
See [LICENSE.txt](LICENSE.txt) for the BSD 3-Clause license. Bundled dependencies
retain their own licenses.

</details>
