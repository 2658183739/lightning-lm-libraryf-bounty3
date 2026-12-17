# v1.14 复现步骤

从候选仓库根目录运行。只核查随附数据时，Windows、Linux 的 Python 3.8+ 即可，无需下载数据包。校验脚本检查受测代码摘要、地图文件清单、固定扫描对、原有审计结果，重新统计 CPU、峰值 RSS 和地图差异。原始地图、db3、对方源码以及交叉编译环境不在归档内，复跑需准备相应输入。

```bash
python3 submission/libraryf/v114/check.py
```

## 一　编译与隔离

以下为 Ubuntu 22.04、ROS 2 Humble 的 Bash 操作。按[主说明](../../../README.md)安装项目依赖，另需 GNU time、NumPy、SciPy、PyYAML，以及 ROS 1 转换使用的 rosbags。使用本机独立 ROS 域，在无其他工作区覆盖的终端运行。每个测试写到全新的目录。DB 是单个 SQLite 文件，在线回放则传含 metadata.yaml 的目录。对照代码使用 [1c8dd0e](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/pull/7)，需另备独立源码目录并核对源码树。不要在协测机器人上回放数据包。

```bash
set -eo pipefail
source /opt/ros/humble/setup.bash
R=$PWD
V=$R/submission/libraryf/v114
D=$(mktemp -d "$HOME/libraryf-eval.XXXXXX")
DB=/path/to/libraryf_0.db3
PR=/path/to/pr7-source
B=$D/pr-build
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$V/..:$V/../v14/windows:$V/../v14/tools:$PYTHONPATH"
sha256sum "$DB"
grep '  libraryf_0.db3$' "$V/results/input.sha256"
bash scripts/build.sh
bash scripts/libraryf_tests.sh
bash scripts/libraryf_deploy.sh --verify
export PANGOLIN_PREFIX="$PR/.deps"
bash "$V/../reproduce.sh" build "$PR" "$B"
```

数据文件指纹见 [input.sha256](results/input.sha256)。不同版本的 SQLite 重新封包后文件摘要可能变化，需另比消息数和时间。受测二进制指纹为 [candidate.sha256](results/candidate.sha256) 与 [pr.sha256](results/pr.sha256)，编译路径和工具链也会影响摘要。

## 二　完整建图、冻结选点与复核

为便于工作站使用，下例串行复现，每次均完整读包。留档中 n 组以 5 路并发运行，各路做两次，不能期望重现完全相同的 RSS 和用时。每次使用同一 CPU 线程设置和独立目录。需要复现资源对比时，建议在同一空闲机器交错串行运行双方。m20 保留各自仓库预设，matched 使用候选 M20 YAML，corridor 从同一份 YAML 生成，mid360 关闭 UI 并使用各自的 MID360 预设。

```bash
for i in {1..10}; do
  bash "$V/run.sh" ours "$R" "$DB" "$D/n$i" matched
done
for i in {1..5}; do
  bash "$V/run.sh" pr "$PR" "$DB" "$D/p$i" m20 "$B"
done
for i in {1..3}; do
  bash "$V/run.sh" pr "$PR" "$DB" "$D/m$i" matched "$B"
done
python3 "$V/road.py" freeze "$DB" "$V/baseline.npz" "$D/check.json"
cmp "$D/check.json" "$V/pairs.json"
python3 "$V/road.py" score "$DB" "$V/baseline.npz" "$V/pairs.json" \
  "$D/scores.json" "$D"/n{1..10} "$D"/p{1..5} "$D"/m{1..3}
python3 "$V/evidence.py" "$D/evidence.json" "$D"/n{1..10} "$D"/p{1..5} "$D"/m{1..3}
python3 "$V/reverse.py" "$DB" "$V/baseline.npz" "$D/n1" "$D/p1" "$D/reverse.json"
python3 scripts/libraryf_motion.py "$D/n1" --max-speed 8
```

`baseline.npz` 只含原版上游参考轨迹的时间、XYZ、四元数。`reverse.py` 单独使用详细日志中的图关键帧时间，做换参考轨迹的敏感性分析。记录中的 a1 与 n1 的地图和导出时刻相同。`libraryf_motion.py` 检查位姿数、时间、有限值和峰值速度，退出码 0 为未触发阈值，2 为需复核，1 为输入无效。连续运动区间可加 `--max-gap 5`，静止区间不要以关键帧时间间隔判断丢帧。

## 三　合成走廊与真实数据

```bash
python3 "$V/corridor.py" "$D/corridor"
sed -e 's/76619/96097/' \
  -e 's/3,9,14,22,29,37,43,50,61,69,74,78/4,13,21,32,45,57,66,77/' \
  -e 's/\.007,len(depth)/.012,len(depth)/' -e 's/1\.61/1.54/g' \
  "$V/corridor.py" > "$D/hold.py"
python3 "$D/hold.py" "$D/hold"
for spec in 'corridor cr1 crp1' 'hold hcn1 hcp1'; do
  read -r scene us them <<< "$spec"
  bag="$D/$scene/${scene}_0.db3"
  bash "$V/run.sh" ours "$R" "$bag" "$D/$us" corridor
  bash "$V/run.sh" pr "$PR" "$bag" "$D/$them" corridor "$B"
done
python3 "$V/synscore.py" "$D/all.json" "$D"/{cr1,crp1,hcn1,hcp1}
python3 "$V/synscore.py" "$D/graph.json" --graph-only "$D"/{cr1,crp1,hcn1,hcp1}
```

如需默认参数对照，改用 matched 并换新目录。`--graph-only` 要求图关键帧计数与日志一致。`synscore.py` 用固定的 70 个时刻，`evidence.py` 中的 synthetic 字段只按各自导出的时刻统计，两组指标不可混用。单独生成可选配置用 `python3 scripts/libraryf_corridor.py config/m20_pro.yaml "$D/corridor.yaml"`，不会覆盖已有文件。

[公开数据及许可](https://zhanghan-tc.github.io/legged_wheel_dataset/) · [upstairs1.bag](https://robotics.sjtu.edu.cn/upload/file/dataset/legged_wheel_dataset/upstairs1.bag) · [rose_garden.bag](https://robotics.sjtu.edu.cn/upload/file/dataset/legged_wheel_dataset/rose_garden.bag)。将原件放入一个本地数据目录。转换保留记录时间及消息头，只转换顶置 141 雷达和相应 IMU，不对坐标作额外旋转。

```bash
DATA=/path/to/ros1-bags
for spec in 'upstairs1 stair' 'rose_garden rose'; do
  read -r input scene <<< "$spec"
  python3 "$V/convert.py" "$DATA/$input.bag" "$D/$scene"
  bag="$D/$scene/${scene}_0.db3"
  bash "$V/run.sh" ours "$R" "$bag" "$D/n$scene" mid360
  bash "$V/run.sh" pr "$PR" "$bag" "$D/p$scene" mid360 "$B"
done
```

## 四　在线复核与 ARM64

在空闲工作站选择可用的 4 个 CPU 和私有域，下面的 85 是示例。常规在线保存省略 `LIBRARYF_FINAL_SAVE`。终止保存将关闭采集，仍保留导出重试能力。回放结束时要读完整定位审计，包括 REVIEW 与 FAIL，不以日志最后一行替代检查。

```bash
(
  source scripts/setup.bash
  LIBRARYF_FINAL_SAVE=1 LIBRARYF_APP_CPUS=1,2,3,4 \
    bash scripts/libraryf_replay.sh /path/to/office "$D/online2x" 10 85 2
)
```

交叉检查依赖前面构建生成的 `build/lightning/src/CMakeFiles/lightning.libs.dir/flags.make`，以及已解包的 Ubuntu 22.04 GCC 11 AArch64 交叉工具链、目标开发库和 qemu-aarch64。参照 [deb 包指纹](results/arm-packages.sha256) 准备本地 sysroot，将其中的 deb 逐一用 `dpkg-deb -x` 解包到同一目录。脚本只交叉生成目标文件，另静态链接和执行预览预算测试。

```bash
bash "$V/arm_check.sh" /path/to/sysroot "$D/arm"
```

机载验证还需在真实 ARM64 环境单独构建、链接和运行。在板端新终端按[部署指南](../../../doc/libraryf-onboard.md)检查依赖、执行 `bash scripts/libraryf_deploy.sh --verify`，核对雷达及 IMU 的频率、时间、外参和 ROS 域，再验证持续建图、保存、重启与异点定位。
