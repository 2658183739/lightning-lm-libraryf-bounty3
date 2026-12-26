# v1.69.0-rc1 · 本地候选版

基于 `v1.68.0-rc1`。本版改动集中于建图过程中失锁后的历史检索、运动可达范围检查、雷达中断时的运动传播和丢包时的重力观测。没有改动传感器外参和录包时间戳。尚未通过 ARM64 实机验收。

本地 Git 标签保留运行时代码、[运行时清单](runtime.sha256)和[复现附件清单](REPRODUCE.sha256)。测试脚本、表格和报告在同名源码复现包中，入口为 `REPRODUCE.md` 和 `REPORT.md`。压缩包不含录包、外部工具、构建目录或生成的地图。

复测通过 `bench.sh` 调用测试工具，使用 `scripts/libraryf_runtime.py` 的 `slam` 模式启用建图选项，包括 `GAP_COAST`。直接执行上游二进制或只加载 YAML 不会自动启用这些选项。

在 Linux 终端进入存放本地发布包与 SHA256SUMS 的目录，使用空目录解包。

```bash
grep '  lightning-lm-v1.69.0-rc1.tar.gz$' SHA256SUMS | sha256sum -c -
tar -xzf lightning-lm-v1.69.0-rc1.tar.gz
cd lightning-lm-v1.69.0-rc1
cat SOURCE_COMMIT
sha256sum -c --quiet submission/libraryf/v169/runtime.sha256
(cd submission/libraryf/v169 && sha256sum -c --quiet REPRODUCE.sha256)
```

若已有同名 Git 标签，在干净的标签检出目录内从上方源码包提取 `lightning-lm-v1.69.0-rc1/submission/libraryf/v169/` 的附件并按清单核对。增量 bundle 依赖本地 `v1.68.0-rc1` 的 Git 历史。

复测使用 M20 Pro 室外闭环 `field_0.db3`。LibraryF 图书馆 `libraryf_0.db3` 单独回放。报告中各项定位偏差以同录包轨迹为参照，不能视为绝对精度。失锁后拒绝存图只代表保护生效，仍按重定位失败计。
