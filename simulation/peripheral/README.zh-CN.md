# 虚拟定时器、DMA 与看门狗

[English](README.md) · [IRQ、DMA 与接收端回读](IRQ.zh-CN.md) · [外站失效判据](Loss.zh-CN.md) · [垂向速率备份](Rate.zh-CN.md) · [仿真入口](../README.zh-CN.md)

在 Unicorn 的 Cortex-R5 大端指令模型中执行一个独立的 C++20 任务。任务轮询自定义的内存映射外设。
Python 测试程序注入故障，检查任务是否发布 DMA 传入的样本值。全部场景共用同一个 ELF 镜像。

## 复现步骤

在仓库根目录运行，使用 Python 3.10 或以上版本。第一条命令只验证外设模型，仅需标准库。

```sh
python3 -B simulation/peripheral/test_model.py
```

指令回放已用 Zig 0.13.0、Unicorn 2.1.4 和 pyelftools 0.33 验证。确保 Python 能导入这两个包后运行

```sh
python3 -B simulation/peripheral/replay.py --zig zig --out ../peripheral-run
```

选择新的输出目录。省略 `--out` 时仅在终端显示结果。`--zig` 也可指定本地可执行文件。
测试程序在临时目录中编译 ELF，结束时清理。回放成功后，`receipt.json` 记录源码及 ELF
哈希、编译参数、工具版本、故障参数、每次启动的虚拟刻度数、DMA 状态和发布结果。
校验失败或达到 2,048 条指令上限都会使测试失败。达到指令上限不会计为看门狗复位。

## 执行模型

[startup.cpp](startup.cpp) 设置栈指针，清零 BSS，然后读取复位原因。测试程序每次启动前用
`0xa5` 填充 RAM。[virtual.ld](virtual.ld) 将代码放在 `0x10000`，将 RAM 放在
`0x20000`，各分配 16 KiB。每次准备执行一条 ARM 指令时，虚拟时钟前进一个刻度。
定时器可以单独冻结。看门狗启动 256 个刻度后到期，与 DMA 同时到期时优先触发复位。
测试程序随后新建 CPU 实例，从同一个 ELF 入口重新启动，仅保留复位原因。

MMIO 基地址为 `0x40000000`，下表给出偏移量。所有访问均为 32 位。

| 偏移 | 访问 | 含义 |
| --- | --- | --- |
| 0x00 | 读 | 可回绕的定时器 |
| 0x04 | 读 | 冷启动为 0，看门狗复位为 1 |
| 0x08 | 写 | DMA 目标地址，限 ELF 内的样本缓冲区 |
| 0x0c | 写 | 写 1 启动，写 0 取消 |
| 0x10 | 读 | DMA 完成位 |
| 0x14 | 写 | 看门狗间隔，写 0 停用 |
| 0x18 | 写 | 发布的样本值 |
| 0x1c | 写 | 任务结果和停止信号 |

[model.py](model.py) 将大端时间戳和数值 `0x1248abcd` 一次性写入 RAM。
[replay.py](replay.py) 在 Unicorn 的 MMIO 回调边界转换小端整数。
C++ 任务先检查等待时间，再处理完成信号。短时间间隔采用 32 位无符号减法处理回绕。
样本年龄以发布前做出判决的那次轮询读数为准。

## 指令回放结果

下表来自上述工具版本的实际回放。编译器变化可能影响刻度数。测试程序根据正常轮询延迟构造
年龄为 64 和 65 的边界样本，再根据无 DMA 场景的首次超时轮询安排同时完成的场景。

| 场景 | 观察结果 | 发布 | 每次启动的刻度数 |
| --- | --- | --- | --- |
| nominal | 样本年龄 6，接受 | 是 | 91 |
| timer-wrap | 定时器回绕后接受 | 是 | 91 |
| age-limit | 样本年龄 64，接受 | 是 | 91 |
| age-over | 样本年龄 65，拒绝 | 否 | 91 |
| future-stamp | 时间戳超前一个刻度，拒绝 | 否 | 91 |
| no-dma | 超时并取消 DMA | 否 | 145 |
| deadline-priority | 首次超时轮询时 DMA 完成，仍取消 | 否 | 145 |
| frozen-timer | DMA 完成但定时器未前进，拒绝 | 否 | 82 |
| watchdog | 定时器冻结且 DMA 未完成，复位后停止 | 否 | 287 + 33 |

等待阈值为 96 个刻度，本次首次检测到超时时已过去 97 个刻度。实验仅验证指令和状态转换。
寄存器映射、DMA 时序、虚拟时钟和复位过程均为合成模型，未覆盖实际板级启动、中断、
缓存一致性、实时性、物理验证或适航取证。实验无需操作系统调度，也不访问物理设备。

## Cortex-R5F 上的 OT12 接收端

**三个发送端各自增加 800 N，表决选中的推力却可能增加 860 N。**
倾角提案变化使表决从 0 号源切换到 2 号源。对同一批六份报文，0 号站的推力从
3,900 N 上升到 4,760 N，启用接收端限幅后只升到 4,700 N。随后在高推力试验中，
连续保持两帧时锁存值仍为 4,700 N，下一次接受请求后才升到 5,500 N。

先运行仅需标准库的测试，再执行大端指令回放。Linux x86-64、CPython 3.12 环境可在
仓库外安装 [requirements-linux-x86_64.txt](requirements-linux-x86_64.txt) 锁定的依赖包。

```sh
python3 -B simulation/peripheral/test_receiver.py
python3 -B simulation/peripheral/receiver.py --zig zig --out ../receiver-run
```

[receiver.py](receiver.py) 使用 C++20 编译[接收端](../distributed/receiver.cpp)、
[传输层](../../hardware/sil/transport12.cpp)、[表决逻辑](../../runtime/src/vote11.cpp)
和[边界检查](../../runtime/src/publication11.cpp)。ARM 入口和共享缓冲区保留 C 链接名称。
Zig 自带的 musl 源码按 C 编译。[链接脚本](virtual.ld) 禁止依赖全局动态初始化和已初始化的可写数据。
独立链接时只保留可达代码，
包括 Zig 自带的 musl `fabs`、`fmax` 及编译器内存操作例程。关闭函数内联与浮点运算收缩。
[receiver_task.cpp](receiver_task.cpp) 在第 0 帧初始化一个本地接收端，每批调用一次
`d13_decide`。测试程序提供栈，在 R5F 指令模型中启用 VFP，并将完整的 272 字节 OT12
副本及入口元数据写入虚拟 RAM。每次调用最多执行 1,000,000 条指令，以检测未正常返回。
接收端镜像只在本次运行中编译，不接收外部 ELF 或其他二进制镜像。

[receiver_cases.py](receiver_cases.py) 逐位计算 CRC-32C。
独立的 [Python 参考模型](../distributed/ballot.py) 计算预期表决和锁存值。
故障场景单独指定可用源和拒收次数。测试程序逐字节比较 15 个判决字段和下一帧编号。
新建的 `--out` 目录中会生成 `receipt.json`，记录源码、ELF、代码段和输入哈希、
编译参数、版本、函数入口计数及逐帧判决。省略 `--out` 时仅显示终端结果。

| 场景 | 检查内容 |
| --- | --- |
| `switch-0` 至 `switch-9`、`unlimited` | 六对推力和倾角、四个舵面、换源、两对或一对相容提案、保持与恢复。 |
| `integrity` | 任一路 CRC 错误、重复副本、两份校验有效但内容冲突、两路 CRC 均失败及持续隔离。 |
| `restart`、`age` | 新代次无效提案、旧代次重放、第 20 次连续有效观测后重入、在原 RAM 中重新初始化、接受 200 µs 而拒绝 201 µs。 |
| `strict`、`one-frame`、`two-clean` | 连续 20 帧完整后有一帧仅剩一路，严格策略到第 23 帧仍保持，另两种策略分别在第 21、23 帧恢复。 |

17 组场景共覆盖 223 次判决、1,323 份副本。另有两份延迟副本被复查，
`n12_receive` 和 `n12_crc32c` 各执行 1,325 次，`m11_pick` 执行 453 次。

### 可选的分布式轨迹复核

[构建 triplex_node](../distributed/README.zh-CN.md) 后，用[下降试验入口](../descent/run.py)
生成一组本地记录。已有对应记录时跳过第一条命令。

```sh
python3 -B simulation/descent/run.py --build ../ot-host --id endpoint-reset --out ../receiver-study
python3 -B simulation/peripheral/receiver.py --zig zig --trace ../receiver-study/runs/endpoint-reset --out ../receiver-trace
```

`--trace` 会额外运行十个独立接收端。[receiver_trace.py](receiver_trace.py)
要求目录名与场景 ID 一致，下降方案为 `endpoint`、恢复策略为 `strict`，
未设置 `latch_us`，事件仅限 `station-loss` 和 `restart`。入口检查常规文件、
大小、输入摘要和本地审核脚本哈希，重新计算 CSV 及观测结果，然后按发布后
100 和 200 µs 的到达时刻重放记录中的 A、B 两路原始字节。回执增加 `trace` 汇总。
`endpoint-reset` 实测 1,738 帧、17,380 次判决和 5 次限幅。由于双精度舍入，
相邻推力命令的最大差值为 800.0000000000005 N。

回执未签名。本入口不执行也不核验生成轨迹的引擎二进制文件，可另用分布式验证器检查。
实验仅覆盖独立接收端指令，未验证板级启动、中断与 DMA 集成、物理时序、飞行器响应、
整机安全性或适航取证。
