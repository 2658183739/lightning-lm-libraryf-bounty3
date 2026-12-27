# v1.71.0-rc1 · LibraryF 本地送测候选

基于 `v1.70.0-rc2`。本版优化历史地图重定位搜索和局部邻域查询。原先的多帧复核、运动方向检查和写图保护继续生效。正式回放只在 x86-64 上完成。高度相关实验在异位丢包测试中出现退步，未并入运行时。现有证据不足以确认通过官方实机验收。

源码包里的 `REPRODUCE.md` 说明如何重建两个版本、回放和核对数据。`REPORT.md` 列出通过项、反例和实机待测项。`cert/` 保留正式回放报告和在线交付记录，`timecheck/` 存放未合入的时序实验。

本地 Git 标签保留运行时代码、[运行时清单](runtime.sha256)和[复现附件清单](REPRODUCE.sha256)。本地同名源码包补齐测试脚本、图和逐项数据。录包、外部测试工具和生成的地图按复现说明重新取得。

在 Linux 上进入存放发布包和 SHA256SUMS 的目录，使用空目录解包。

```bash
grep '  lightning-lm-v1.71.0-rc1.tar.gz$' SHA256SUMS | sha256sum -c -
tar -xzf lightning-lm-v1.71.0-rc1.tar.gz
cd lightning-lm-v1.71.0-rc1
cat SOURCE_COMMIT
sha256sum -c --quiet submission/libraryf/v171/runtime.sha256
(cd submission/libraryf/v171 && sha256sum -c --quiet REPRODUCE.sha256)
```

`v1.70.0-rc2-to-v1.71.0-rc1.bundle` 提供增量版本留存，需要本地已有 `v1.70.0-rc2` 的 Git 历史。M20 Pro 室外闭环与 LibraryF 图书馆分开回放，录包名称和文件摘要见复现说明。
