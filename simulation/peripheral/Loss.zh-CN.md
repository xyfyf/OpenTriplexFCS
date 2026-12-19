# Cortex-R5F 上的外站失效判据

[English](Loss.md) · [虚拟外设](README.zh-CN.md) · [分布式仿真](../distributed/README.zh-CN.md)

**同一通道重启前后，判定失效的站位可能发生变化。** 在 `endpoint-reset` 中，
三路在第 1003 帧都判定 0 号站失效。0 号通道在第 1010 帧重启，第 1021 帧却锁存了
3 号站失效。记录显示，接收端仍排除这条通道。该场景回放通过意味着成功复现了误判。

## 复现步骤

从仓库根目录运行。第一条命令只需 Python 3.10 及以上版本和标准库。
指令回放使用 Linux x86-64、CPython 3.12 和仓库外安装的
[固定版本依赖](requirements-linux-x86_64.txt)。请选择新目录。

```sh
python3 -B simulation/peripheral/test_loss.py
python3 -m pip install --only-binary=:all: --require-hashes -r simulation/peripheral/requirements-linux-x86_64.txt --target ../loss-wheels
export PYTHONPATH="$(realpath ../loss-wheels)"
zig="$PYTHONPATH/ziglang/zig"
python3 -B simulation/peripheral/loss.py --zig "$zig" --out ../loss-run
```

[loss.py](loss.py) 检查 Zig 0.13.0、Unicorn 2.1.4 和 pyelftools 0.33 的版本。
每次在临时目录中用 [descent.cpp](../distributed/descent.cpp) 和
[loss_task.cpp](loss_task.cpp) 编译新的大端 ARM ELF，链接 Zig 随附的 musl 数学源码，
只保留可达的函数。编译时关闭函数内联和浮点运算收缩。
[virtual.ld](virtual.ld) 分别为 ROM 和 RAM 分配 16 KiB。
测试程序提供栈并在 R5F 模型中启用 VFP。单次调用执行 1,000,000 条指令仍未返回即失败。

省略 `--out` 时只有终端输出。可选回执 `receipt.json` 的格式标识为
`opentriplex-loss-instructions-1`，包含工具版本、编译命令、源码和镜像摘要、函数入口计数、
各场景输入输出哈希、确认时刻、下降速度参考和外推使用情况。运行结束后不保留 ELF。

## ARM 执行范围

每步输入本地测量值、提议推力和发布结果。启用外推时，测试程序在复制试算状态前调用
`d13_coast`。有可用提案时，`d13_observe_loss` 评估失站证据。发布成功时通过
`d13_published` 提交。发布失败时丢弃试算，在原状态上调用 `d13_interrupted`。
中断会清除尚未确认的证据，保留此前已确认的判决、速度参考和已发布推力。
模拟冷重启会清空本地下降判据的全部历史。

[loss_cases.py](loss_cases.py) 使用独立 [Python 历史模型](../distributed/descent_check.py)、
已发布推力和恒加速度闭式解检查 ARM 报告。整数和按状态要求为零的字段精确比较。
计算所得证据的容差为 1e-10，解析轨迹的容差为 1e-12。

| 合成输入 | 观测结果 |
| --- | --- |
| 0 或 3 号站，两次预热发布 | 连续三个下降样本在第 4 帧确认，六样本窗口在第 7 帧确认。 |
| 21 帧配平后连续六个下降区间 | `integrated` 和 `sustained` 均在第 26 帧确认，发布中断会打断观测窗口。 |
| 最后一次加速度增量为 0.010 m/s²，或对侧末次推力下降 110 N | 左右镜像试验中，普通积分判据确认，`sustained` 增加的检查均阻止确认。 |
| 拟确认的那一帧未能发布 | 试算无法更新锁存或发布历史，下一段完整序列在第 9 帧确认。 |
| 辅助测量对缺失，恒加速度 | 第 100 步外推仍有效，位置 −4.25 m、速度约 2 m/s，第 101 步失效。 |
| 一个加速度样本降低 0.024 m/s² | 补偿首段使用前两次请求的均值，末段两次判定各取此前两次请求的较小值。单独提高疑似失效站的请求无法改变末段判定。 |
| 连续五次下降 80 N，最后一次下降 300 N | `sustained` 确认。补偿判据在 21 对读数间找不到共同衰减率，两侧镜像样例都不确认。 |

76 个场景共 968 步。函数入口计数为 `d13_observe_loss` 965 次、`d13_published` 955 次、
`d13_interrupted` 13 次、`d13_coast` 115 次、`common_decay` 30 次、`response_fraction` 116 次。

### 六站请求历史

在 `compensated` 模式下，实际 C++ 代码将每次**本通道成功发布**的六站请求求和。
用更早的请求和已完成的测量估计其余五站的响应。ARM 测试程序只在检测结束后
才把本帧六个请求写入待提交的控制量。216 字节的反馈包含六个已发布请求、再前一次
两个外站的请求，以及按时间排列的最近七个已提交总量。发布中断会清空窗口。
独立检查器使用 `math.fsum` 核对每次六站总量，剔除疑似失效站后对其余五站直接求和。
检查器用分数次幂检验衰减，ARM 使用整数次幂和二分法。样例覆盖环形缓冲区回绕、
发布被拒和冷重启。

## 可选轨迹复核

在本机编译主机模拟器，用[下降试验入口](../descent/run.py) 生成对应记录。
补偿和限推样例由[恢复试验入口](../descent/recovery.py) 生成。
已持有匹配且通过验证的记录时，可直接选择相应的 `loss.py` 命令。

```sh
cmake -S . -B ../loss-host -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../loss-host --target triplex_node
python3 -B simulation/descent/run.py --build ../loss-host --id endpoint-reset --id precoast-93 --id precoast-94 --out ../loss-study
python3 -B simulation/peripheral/loss.py --zig "$zig" --trace ../loss-study/runs/endpoint-reset --out ../loss-trace
python3 -B simulation/descent/recovery.py --build ../loss-host --id cap-release-comp --id cap-asymmetric-comp --id late-detection-comp --out ../loss-recovery
python3 -B simulation/peripheral/loss.py --zig "$zig" --trace ../loss-recovery/runs/cap-release-comp --out ../loss-cap-release
python3 -B simulation/peripheral/loss.py --zig "$zig" --trace ../loss-recovery/runs/cap-asymmetric-comp --out ../loss-cap-asymmetric
python3 -B simulation/peripheral/loss.py --zig "$zig" --trace ../loss-recovery/runs/late-detection-comp --out ../loss-late
```

[loss_trace.py](loss_trace.py) 要求目录名与场景 ID 相同，下降方案为 `endpoint`、
恢复策略为 `strict`，未设置提前锁存。证据策略仅支持 `sample`、`windowed`、
`integrated`、`sustained` 和 `compensated`。事件仅支持
`station-loss`、`station-cap`、`restart`、`imu-drop`、`down-bias` 和 `tracker-drop`。
补偿或限推样例必须启用 `inertial_guard`，直接读取本地惯性测量，测量缺失时不会用判据输出补值。
提前锁存和启用 `rate_backup` 的记录仍被拒绝。
可通过[速率试验](Rate.zh-CN.md) 单独检查本地估计器。验证器检查文件布局、大小、摘要及本地工具版本，
重新运行[分布式审计](../distributed/audit.py) 并复算汇总 CSV。之后用三个新建的
CPU 实例分别处理记录中的 OT12 提案和根据前帧重建的量化反馈。

传感器适配层从上一时段末的状态重建编码器读数和同步辅助测量，并计入各通道的回读扰动。
ARM 判据无法读取本帧运动结果、限推值、故障掩码、接收端命令或未经量化的被控对象状态。
每路 `six_station_publications` 统计该通道完整发布的次数，即使它从未被接收端选中。

| 实测轨迹 | 结果 |
| --- | --- |
| `cap-release-comp` | 3,500 N 限推持续 20 帧。660 帧内三路均未锁存，普通累计判据在第 513 帧锁存。 |
| `cap-asymmetric-comp` | 共 772 帧。通道 0 和 1 分别在第 513、519 帧锁存 0 号站，通道 2 始终未锁存。累计 318 个通道帧中断，完整发布 1,998 次。 |
| `late-detection-comp` | 三路外推均在第 501 帧过期，均在第 507 帧锁存 0 号站。 |

以上三组轨迹的判据和外推字段与主机记录相比，最大绝对差为零。短期限推和不对称限推样例
也说明了失站判决本身无法证明推进站已经完全失去推力。

`precoast-93` 和 `precoast-94` 的三个通道都在第 2569 帧确认。前一组此帧恰好能使用
年龄为 100 步的最后一个有效估计，后一组此帧外推已失效。
0 号通道记录的速度参考分别为 2.4872 和 1.5121 m/s。

**局限。** 回执的 `trace` 字段区分惯性遥测与既有判据记录提供的加速度。
传感器或控制计算失败且无发布提案时，只能复核已提交状态上的中断，无法重建被丢弃的试算。
即使记录包含 `coast_control`，也不会在 ARM 上运行控制器。
实验未在 ARM 上执行完整通道、传感采集、高度监控、控制分配、发布门控、接收端或飞行器模型。
回执未签名，程序不加载也不认证生成记录的引擎。本结果不能证明板级时序、闭环安全性或适航符合性。
