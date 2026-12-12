# Lightning-LM 开源悬赏 3 · LibraryF 复现说明

## v1.8.0 复现实验

建议从 [v1.8.0 操作说明](v18/README.md) 开始，使用 `bash submission/libraryf/v18/run.sh` 和说明中的录包、工作目录参数。单独调用 `reproduce.sh` 时设置 `LIBRARYF_V18=1`。原申请版和旧版开关均保留。

仅核对[固定的 106 项](v18/comparison.md)可运行 `python3 -B submission/libraryf/v18/verify.py`。脚本同时给出定位地图 106/106 和完整点云 104/106 的对照，后者在东西墙 RMS 上仍落后。两者共用同一份回放轨迹。

## 原申请版

这是 LibraryF 建图修正的源代码配套材料。目标是让官方能够从同一原始包重建上游基线与申请版，复核屋顶几何和上方回访段的层叠情况。对照使用[赛道三原帖](https://developer.deeprobotics.cn/community/t/3-15-000-libraryf/338)链接的 [Lightning-LM 上游](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics)，锁定提交 `9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf`。

## 方案和代码入口

1. 建图过程中按连续关键帧的回访一致性筛选增量回环，用多分辨率历史子图细化六自由度相对位姿。
2. 原生保存入口按近邻和跨距离的平面观测优化位姿图，并用留出的几何样本检验更新。跨多个采样区间的近竖直墙面支持两组近正交墙向时，按观测支持强度加入弱航向约束。
3. 原生保存从后端优化后的关键帧位姿生成地图和定位索引。所有对照直接读取各版本保存的 `map/global.pcd`、`map/places.bin` 和关键帧日志，绘图在各自原生地图坐标下使用同一坐标范围。墙面量测窗口只用于评估。

运行开关由 [reproduce.sh](reproduce.sh) 统一设置。基线清除全部 `LF_EXPERIMENT_*` 开关。申请版启用 `VERIFIED_REVISITS`、`LOCAL_PLANES`、`LOCAL_NORMALS`、`MEDIUM_PLANES` 和 `WALL_HEADING`（同一前缀）。其他实验开关关闭，使用上游 M20 Pro 点云频率与标定配置。两组离线运行都关闭 UI 和逐关键帧优化，保留上游的回环优化与保存逻辑。在线同机回放还把传感器 QoS 设为 reliable。

## 环境与数据

- 验证环境为 Ubuntu 22.04 x86_64，ROS 2 Humble，Release 构建。本次电脑侧运行在 WSL2。复现可在 Linux 文件系统中的可写目录进行。
- 输入为赛题 LibraryF 原始 ROS 2 SQLite3 bag，`libraryf_0.db3` 为 12,143,210,496 字节。完整输入 SHA-256 可用 `verify-bag` 校验。输入包含 11,098 条点云和 213,167 条 IMU；在线以 1× 播放这两个传感器 topic。
- 请向组委会获取原始包。当前公开赛题帖未见可直接访问的 LibraryF 数据下载地址，本仓库提供校验值和对应的 [ROS 2 metadata.yaml](libraryf-metadata.yaml)。若手头只有校验相符的 DB3，复制该元数据到同一目录并命名为 `metadata.yaml`，文件名保持 `libraryf_0.db3`。

## 从源码复现

在空的工作目录中运行。将 `CANDIDATE` 指向本提交的 checkout 或解压后的完整源代码。所有 `run-*` 目录由脚本创建，每次使用新名字。两个版本共享一个单独的 Pangolin 安装前缀，各自构建到独立目录。

```bash
source /opt/ros/humble/setup.bash
export CANDIDATE=/absolute/path/to/libraryf-source
export BAG_DIR=/absolute/path/to/libraryf
BAG="$BAG_DIR/libraryf_0.db3"
REPRO="$CANDIDATE/submission/libraryf/reproduce.sh"
export PANGOLIN_PREFIX="$PWD/pangolin-install"
export JOBS=4

(cd "$CANDIDATE" && bash scripts/install_dep.sh)
sudo apt-get install -y python3-numpy python3-scipy python3-matplotlib time
git clone https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics.git official
git -C official checkout --detach 9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf

bash "$REPRO" verify-bag "$BAG"
bash "$REPRO" build "$PWD/official" "$PWD/build-official"
bash "$REPRO" build "$CANDIDATE" "$PWD/build-candidate"
bash "$REPRO" offline "$PWD/official" "$PWD/build-official" "$BAG" run-official baseline
bash "$REPRO" offline "$CANDIDATE" "$PWD/build-candidate" "$BAG" run-libraryf candidate
bash "$REPRO" measure "$BAG" run-official run-libraryf run-measurements
```

1× 在线录包回放和同包定位均可单独执行。

```bash
bash "$REPRO" online "$CANDIDATE" "$PWD/build-candidate" "$BAG_DIR" run-online
bash "$REPRO" localize "$CANDIDATE" "$PWD/build-candidate" "$BAG" run-libraryf run-localization
```

在线脚本用同机 Fast DDS 共享内存和可靠 QoS。播放器退出后，脚本等待两路传感器接收归零，再通过 `/lightning/save_map` 连续请求两次保存。脚本记录两份导出的完整文件哈希。若哈希不同，再逐点比对 XYZ，并逐字节比对定位索引中除点云指纹外的内容。如果默认 ROS 域已有任务，设置独占的 `LIBRARYF_ROS_DOMAIN_ID`。同包定位检查全局初始化入口是否能读入地图并输出轨迹，以及地图文件哈希有无变化。

## 如何核对

| 查看 | 判读 |
| --- | --- |
| `roof-top.png` 和 `native-walls.json` | 同比例原生俯视图。拟合四段墙线，统计四个相邻角的正交偏差和两组对边的平行偏差，报告这六项中的最大值与四边最长／最短比 |
| `upper-side.png` | 对两份原生 PCD 使用同一 Y 切带和 X/Z 轴。查看回访位置的路面是否仍有可见双层 |
| `fixed-regions.json` | 用上游轨迹一次性选定原始扫描对。两种解分别以保存的关键帧位姿重投影同一批扫描。在各自的共同可见网格内统计绝对高度差，报告 P90 与支持对数 |
| `common-cells.json` | 进一步只比较两个版本都覆盖的同一世界 XY 网格，供区分重叠改变和垂向改善 |

预期同包结果为主楼最大角度偏差约 2.96° → 0.58°，上方回访高度差 P90 约 89.67 cm → 10.78 cm。仅统计两个版本都覆盖的 1,552 个网格样本时，P90 约 67.74 cm → 7.85 cm。P90 表示 90% 的统计样本不超过该数值。上方个别扫描对仍有局部残差，新场景实机验收按赛题要求由组委会判定。
