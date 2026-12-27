# v1.70.0-rc2 · LibraryF 本地送测候选

基于 `v1.69.0-rc1`。在 RC1 上增加陀螺积分方向与重定位位移冲突检查。主要变化包括隐性失锁检测、限制临时体素占用、冻结可信历史图、搜索恢复位姿及持续复核。工作站与 ARM64 隔离回放说明见源码包内的 `REPRODUCE.md`，工作站实测、反例和上机待办见 `REPORT.md`。当前只有 x86-64 的实测结果。

本地 Git 标签保留运行时代码、[运行时清单](runtime.sha256)和[复现附件清单](REPRODUCE.sha256)。本地同名源码包补齐测试脚本、图和逐项数据。录包、外部测试工具和生成的地图按复现说明重新取得。

在 Linux 上进入存放发布包和 SHA256SUMS 的目录，使用空目录解包。

```bash
grep '  lightning-lm-v1.70.0-rc2.tar.gz$' SHA256SUMS | sha256sum -c -
tar -xzf lightning-lm-v1.70.0-rc2.tar.gz
cd lightning-lm-v1.70.0-rc2
cat SOURCE_COMMIT
sha256sum -c --quiet submission/libraryf/v170/runtime.sha256
(cd submission/libraryf/v170 && sha256sum -c --quiet REPRODUCE.sha256)
```

`v1.69.0-rc1-to-v1.70.0-rc2.bundle` 提供增量版本留存，需要本地已有 `v1.69.0-rc1` 的 Git 历史。M20 Pro 室外闭环与 LibraryF 图书馆分开回放，录包名称和文件摘要见复现说明。
