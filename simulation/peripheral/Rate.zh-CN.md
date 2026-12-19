# 在 Cortex-R5F 上验证垂向速率备份

[English](Rate.md) · [虚拟外设](README.zh-CN.md) · [外站失效判据](Loss.zh-CN.md) · [分布式仿真](../distributed/README.zh-CN.md)

**在 `common-rate` 中，三个通道的备份均于第 919 帧就绪，到第 923 帧才首次采用。**
每路中间都有 4 帧已经就绪、尚未采用。另一个场景 `delay-4-both` 的三个通道合计
有 1,482 次就绪，实际采用次数为零。

## 复现步骤

在仓库根目录运行。第一条命令只需 Python 3.10 或更高版本及标准库。
指令试验使用 x86-64 Linux、CPython 3.12 和[固定哈希的安装包](requirements-linux-x86_64.txt)。
使用可信工具，在工程外新建目录，临时文件和缓存也应留在工程外。

```sh
python3 -B simulation/peripheral/test_rate.py
python3 -m pip install --only-binary=:all: --require-hashes -r simulation/peripheral/requirements-linux-x86_64.txt --target ../rate-wheels
export PYTHONPATH="$(realpath ../rate-wheels)"
zig="$PYTHONPATH/ziglang/zig"
python3 -B simulation/peripheral/rate.py --zig "$zig" --out ../rate-run
```

[rate.py](rate.py) 与[共用运行器](r5f.py) 检查 Zig 0.13.0、Unicorn 2.1.4 和
pyelftools 0.33。在临时目录中将 [rate_backup.cpp](../distributed/rate_backup.cpp)、
[rate_task.cpp](rate_task.cpp) 和 Zig 自带的 musl `fabs` 编译为大端 ARM ELF。
运行器启用 VFP，按照 [virtual.ld](virtual.ld) 检查代码、缓冲区和栈布局。
每步必须恰好进入一次 `d13_rate_backup` 并在 1,000,000 条指令内返回。
回放器不会从记录目录加载可执行文件。

## ARM 执行范围

各通道分别保留自己的 C++ 估计器状态。48 字节输入含通道本地时标、有效标志、可信标志、
复位标志、两路垂向速率、跟踪器位置和加速度。本地时标归零时清空状态。
72 字节输出含 6 个状态字段和 6 个双精度浮点数，包括独立积分、修正量、初始跳变与输出。
ARM 输入和输出均不含发布采用位。

[35 组合成样例](rate_cases.py) 共执行 4,214 步。每步都与[独立的 Python 参考实现](../distributed/rate_check.py)
比较。标志、计数和非活动字段的零值须完全相等。有效数值的绝对误差上限为 1e-10，
解析轨迹的误差上限为 1e-12。

| 输入 | 预期结果 |
| --- | --- |
| 启动样本有效且可信，速率 −0.05 m/s，位置 0.01 m | 允许建立初始积分。首帧缺失或启动时已有较大共同偏置，后续无法补建锚点。 |
| 连续 39 或 40 个正常样本后出现共同阶跃 | 满 40 个才可能触发。阶跃恰为 0.205 m/s 时不触发。样例覆盖正负偏置。 |
| 偏置持续，采样周期 5 ms | 第 1、2 步未就绪，第 3 步就绪。第 1,600 步仍有效，下一步拒绝并发出单帧标志。 |
| 时标跳变、IMU 无效、加速度绝对值达 35 m/s² 或积分速率达 15 m/s | 失去初始锚点。只有两路速率不一致时，仍可重新积累正常样本。 |
| 两路速率同时恢复 | 发出单帧恢复标志，清空预测。共同缓慢漂移后回到零的样例不会触发新阶跃。 |
| 第 40 步出现一个 2 mm 跟踪器计数 | 修正后输出 0.001 m/s，独立积分仍为零。第 92 步的端点残差差值恰为 7 mm 时通过，另一个 8 mm 样例被拒绝。 |
| 加速度切换至 1 m/s² | 初始增量 0.0025 m/s，随后每个样本增加 0.005 m/s。 |

## 核对已审计的主机轨迹

用可信的主机构建生成[恢复实验](../descent/recovery.py)记录。验证命令会重放主机上的
C++ 通道和被控对象。最后一条命令会先重跑 ARM 合成样例，再读取指定的单个场景目录。

```sh
cmake -S . -B ../rate-host -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../rate-host --target triplex_node
python3 -B simulation/descent/recovery.py --build ../rate-host --id common-rate --out ../rate-input
python3 -B simulation/descent/recovery.py --build ../rate-host --id common-rate --verify ../rate-input --replay
python3 -B simulation/peripheral/rate.py --zig "$zig" --trace ../rate-input/runs/common-rate --out ../rate-trace
```

[记录读取器](r5f_trace.py) 检查路径、文件大小、场景标识、本地工具及输入摘要，
重新执行[分布式审计](../distributed/audit.py) 并复算汇总 CSV。
[轨迹回放器](rate_trace.py) 根据扰动前的导航读数、前帧被控对象状态、量化规则和
本通道事件重建两路速率及跟踪器位置。它根据审计过的惯性测量和高度来源判定数据
是否有效、可信。重启会清空本通道，并禁止新代次重建锚点。
记录中的备份向量和已发送报文都不作为 ARM 输入。

该路径要求 `endpoint`、`strict`、高度检查、速率与惯性保护、双时间窗、500 ms 外推，
并启用 `coast_control` 和 `rate_backup`。失站判据支持 `sample`、`windowed`、
`integrated` 和 `sustained`。事件仅限 `station-loss`、`restart`、`imu-drop`、
`monitor-veto`、`task-late`、`tracker-drop`、`down-bias`、`primary-drift`、
`doppler-bias`、`tracker-bias` 和 `tracker-drift`。读取器拒绝提前锁存、通道暂停、
外站限推和网络故障。

[主机工作进程](../distributed/worker.cpp) 只有在本通道已发布、失站诊断已生效、高度来源不可用，
且本地备份已就绪时，才记录 `used`。计算失败或发布被否决时，备份可以继续推进，
这一帧不会采用。回放器将上述条件与主机记录的采用位逐帧核对。
`common-rate` 的 1,555 帧共进入 ARM 函数 4,665 次，其中 1,908 次就绪、1,896 次采用、
12 次已就绪但未采用。与主机所记录的积分速率和输出速率相比，最大绝对误差为零。

省略 `--out` 时只在终端显示结果。可选的 `receipt.json` 使用
`opentriplex-rate-instructions-1` 格式，记录工具版本、编译器和源码摘要、编译命令、
镜像摘要、函数调用次数和输入输出摘要。合成样例仅报告本地状态。
可选的 `trace` 部分按通道汇总 `ready_count`、`recorded_used_count`、
`ready_but_unused_count`，并分别列出各通道首次就绪和采用帧、拒绝与恢复次数及误差。

**适用边界。** 回执没有签名。测量和发布证据由主机提供。ARM 镜像不包含传感器采集、
高度来源选择、控制分配、发布门控、表决或被控对象。采用记录无法单独证明执行器已动作、
硬件时序达标、飞行安全或符合认证要求。
