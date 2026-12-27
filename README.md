# Lightning-LM · 云深处赛道三

**本地送测候选 `v1.70.0-rc2`**，基于 `v1.69.0-rc1`。已冻结运行时代码、配置、回放入口与复现材料。ARM64/M20 原生验收待现场跑测。

- [版本、用法和附件校验](submission/libraryf/v170/README.md) · [运行时文件清单](submission/libraryf/v170/runtime.sha256) · [历史版本](HISTORY_LIBRARYF.md)

本版对照已提交地图复核激光更新后的位姿，定位存疑时暂停持久写图，用有限大小的临时体素层续跟踪。长断流后，系统从可信历史位置和视角检索重定位候选，在后续扫描中验证，确认后恢复写图。旧图覆盖不足时继续等待重叠观测。导出会检查未解决的失锁和异常运动。

RC2 在长雷达中断且陀螺积分可用时，比对预估行进方向和重定位给出的位移。方向冲突时暂缓采用本次候选。重复走廊仍有误匹配风险，拒绝恢复时会损失输出和地图覆盖。

本地源码复现包 `lightning-lm-v1.70.0-rc2.tar.gz` 中的 `submission/libraryf/v170/` 包含 `REPRODUCE.md`、`REPORT.md`、回放脚本、逐组数据和图。请用 `bench.sh` 复测。设备使用 `scripts/onboard.py configure m20 --libraryf --app-cpus 7` 配置，启动前确认传感器。该入口启用包括 `GAP_COAST` 在内的实际运行选项。

丢包和隐性失锁测试来自 M20 Pro 室外闭环 `field_0.db3`。LibraryF 图书馆 `libraryf_0.db3` 用于两处目标区域的回放检查。轨迹偏差按各实验的完整输入回放作参照，拒绝导出计入恢复失败。
