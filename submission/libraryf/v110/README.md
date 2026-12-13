# LibraryF v1.10.0-rc1 · 降低完整建图的内存峰值

这个候选版保留 [v1.9.0](../v19/README.md) 的定位图、完整点云、均匀点云和定位索引。主数据实测结果如下。对应的旧版提交为 5f13db24dbb47d2d79b4a4c77d97da12e44bcaec。

| LibraryF 全速离线建图 | v1.9.0 | v1.10.0-rc1 |
|---|---:|---:|
| 最大常驻内存（MiB） | 1162.1 | 843.3 |
| 本次单次回放墙钟时间（秒） | 198.13 | 260.94 |
| 完整点数 | 2,603,027 | 2,603,027 |
| 原均匀点全部保留 | 是 | 是 |

内存来自各次建图进程的 GNU time 最大 RSS，按 KiB 除以 1024。两次负载不同，候选版回放时同机有其他验证任务。耗时增加约 32%，没有证据说明运行更快。四份文件与旧版分别用 cmp 比较通过。只在本机 WSL、Ubuntu 22.04、ROS 2 Humble、x86-64 做了这轮实测，未在 ARM 或实机上验证。

## 改了什么

- 回访约束保留所需几何量，限制扫描缓存。导出时分批读取高处回波，保留原网格的筛选条件及顺序。
- 原有细格用排序数组查询，新加入的格子用哈希集合去重。先释放辅助索引，再把完整图写盘，最后在同一块点云内存中按原顺序压紧定位图。
- 在 glibc 环境下减少空闲堆滞留。启动参数 LIBRARYF_V110=1 会继承 v1.9，默认把 MALLOC_ARENA_MAX 设为 2、MALLOC_TRIM_THRESHOLD_ 设为 131072。显式环境设置优先。要对比原版，请使用原始 v1.9.0 提交构建，两版源码有差异。
- 另保留试验性水平重访校正。它使用分高度搜索和局部配准，保留高度和俯仰、横滚。只在多组重访通过邻帧和整段轨迹检查后才修改水平位姿。正式复跑脚本强制关闭此项。

## 复跑

从仓库根目录运行，沿用 [v1.9 的依赖和构建说明](../v19/README.md)。使用全新的输出目录。第三个参数是额外楼梯录包，可省略。数据及外部对手运行目录需自行准备。

~~~bash
source /opt/ros/humble/setup.bash
export PANGOLIN_PREFIX=/path/to/pangolin-install
# 可选。PR6_RUN 需包含轨迹和 map/global.pcd，单独指定 PR6_MAP 时传入 PCD 文件
export PR6_RUN=/path/to/pr6-run
bash submission/libraryf/v110/run.sh /data/libraryf_0.db3 /data/new-rc1 /data/stairs.db3
~~~

脚本调用 v19/run.sh 执行构建、基线及候选建图、两次定位、逐帧抽稀、两种输入丢帧、可选楼梯和原验收程序。ref19、half19 和 loc19 是原验证程序使用的固定目录名。comparison.md 中的 v1.9 列指本次候选输出。默认以 uniform.pcd 对照 dense.pcd 做密度敏感性检查。传入 PR6_MAP 或 PR6_RUN 时参考点云改为对手文件。仅设置 PR6_RUN 时额外生成 support.json。原 106 项的 PR #6 列沿用仓库中冻结的历史对照，替换外部目录不会改写那一列。

已有同一录包下的两个运行目录时，可独立运行以下检查。工具拒绝覆盖已有输出。

~~~bash
p=submission/libraryf/v110
/usr/bin/python3 "$p/support.py" /data/libraryf_0.db3 /path/to/pr6-run /data/new-rc1/ref19 /data/pairs-audit.json
/usr/bin/python3 "$p/density.py" /path/to/pr6-run/map/global.pcd /data/new-rc1/ref19/dense.pcd /data/wall-audit.json
/usr/bin/python3 "$p/structure.py" /data/new-rc1/ref19/dense.pcd /data/planes-only.pcd
g++ -std=c++17 -O2 -I/usr/include/eigen3 -Isrc "$p/test_planar.cc" -o /tmp/test-planar && /tmp/test-planar
g++ -std=c++17 -O2 -Isrc submission/libraryf/v19/test_structure.cc -o /tmp/test-structure && /tmp/test-structure
~~~

## 如何解释结果

- 100 对原始扫描的消息编号冻结在 pairs.json。只用于外部评估。选取 2 至 25 米回波，分别计算两方向的三维最近邻命中率，逐对取双向平均，再对全部扫描对取中位数。10、25、50 厘米三档候选为 22.08%、35.63%、44.17%，PR #6 为 28.11%、43.18%、52.92%。该项仍落后。
- 按 10 和 20 厘米体素、各 8 个网格起点对两份图做相同抽样。10 厘米下完整图西墙和东墙 RMS 中位数为 37.01 和 33.37 厘米，PR #6 为 33.67 和 24.62 厘米。拟合覆盖不足的项输出 null。平面提取工具仅用于查看局部结构，保留约 49.9% 的实测点，部分墙面覆盖不足，不能用它替代完整图参加对比。
- v1.9 的定位图和完整图各有 106 项低于 PR #6，其中 98 项共用观测和轨迹。均匀图为 104 项。这些数字不含新增的三维重合与等密度检查，不能推断总排名。定位用同一录包回放检查一致性，缺少外部真值和跨路线验证。
- 首轮实验水平校正曾把 25 厘米支持率提高到 42.21%，但运动补偿参考下最大定位偏差达到 1.051 米。后续加入锚点和整段检查，主数据上拒绝了这次校正。只在直接用 reproduce.sh offline 运行全速 candidate 时，同时设置 LIBRARYF_V110=1 和 LIBRARYF_PLANAR_TRIAL=1 才试用当前的受保护分支。早期被否决的无保护版本不随包提供。
