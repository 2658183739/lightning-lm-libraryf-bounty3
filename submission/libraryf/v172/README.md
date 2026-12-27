# v1.72.0-rc1 · LibraryF 本地送测候选

基于 `v1.71.0-rc1`。本版改进断流时的垂直位移预测、重力倾角反馈和可信回环内部修正，复用近邻评分。实测在部分断流位置有改善，仍需复核原始高度漂移、长时间无历史图覆盖和并发资源占用。ARM64 和 M20 实机验收尚未完成。

74 组前端回放中，相对完整输入的终点偏差有 5 组降低、69 组持平。室外重度混合丢包存图的 25 cm 体素 IoU 从 14.37% 提高至 16.45%，原始首尾高差仍为 1.699 米。轻度雷达缺测的地图 IoU 从 15.10% 降至 14.00%。补充写图审计仍有一组相对完整输入偏差超过 3 米。三路并发下重度混合丢包平均 CPU 时间下降 6.1%，重度 IMU 丢包的平均峰值内存增加 2.82 MiB。单核交替对照的总 CPU 时间增加 4.62%。实机使用前须复核。

源码包内的 `REPORT.md` 包含对照表、反例和结论边界，`DESIGN.md` 记录筛选取舍，`REPRODUCE.md` 提供两版源码重建与复测命令，`HARDWARE.md` 提供上机核查步骤。

本地 Git 标签保留运行时代码、[运行时清单](runtime.sha256)和[复现附件清单](REPRODUCE.sha256)。本地同名源码包补齐测试脚本、图和逐项数据。录包、外部测试工具和生成的地图按复现说明重新取得。

在 Linux 上进入存放发布包和 SHA256SUMS 的目录，使用空目录解包。

```bash
grep '  lightning-lm-v1.72.0-rc1.tar.gz$' SHA256SUMS | sha256sum -c -
tar -xzf lightning-lm-v1.72.0-rc1.tar.gz
cd lightning-lm-v1.72.0-rc1
cat SOURCE_COMMIT
sha256sum -c --quiet submission/libraryf/v172/runtime.sha256
(cd submission/libraryf/v172 && sha256sum -c --quiet REPRODUCE.sha256)
```

`v1.71.0-rc1-to-v1.72.0-rc1.bundle` 提供增量版本留存，需要本地已有 `v1.71.0-rc1` 的 Git 历史。M20 Pro 室外闭环与 LibraryF 图书馆分开回放，录包名称和文件摘要见复现说明。
