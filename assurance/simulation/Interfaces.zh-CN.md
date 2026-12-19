# 三条通道都启动了，配置就一致吗？

[English](Interfaces.md) · [系统安全评审](README.zh-CN.md) · [分区接口](../../runtime/avionics/README.zh-CN.md) · [双槽参数](../../runtime/LOAD.md)

**三个局部成功可以组成一个系统级反例。** 三路分别试用参数修订 2，只有两路确认。模拟重启后，每路都有完整、兼容的记录，读出的版本却是 `[2,2,1]`。只统计启动成功率，或只看多数版本，都会漏掉这次不一致。

这项工作从[开源航电讨论](https://homebuiltairplanes.com/threads/people-projects-working-toward-potentially-certifiable-hardware-or-software-in-the-open-source-avionics-space.51467/)的公开部分寻找线索，用项目原始资料界定证据，再用本仓库代码检验两个问题。以下实验没有引入第三方内核、引导程序、固件或许可数据包。

## 复现

在仓库根目录使用可信工具链和新的外部构建目录。需要 Python 3.10 以上、CMake 3.20 以上、Ninja 和 C++20 编译器。Windows 用户可按[构建说明](../../runtime/CMAKE.md)配置 Zig。

```sh
cmake -S . -B ../ot-tests -G Ninja -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-tests --parallel 3
ctest --test-dir ../ot-tests -R "load10|restart10|reentry" -V
python3 -B hardware/test/campaign.py ../ot-tests --injections-only
python3 -B runtime/avionics/reentry11.py --build ../ot-tests
python3 -B runtime/avionics/reentry11.py --build ../ot-tests --event commit-after
```

最后一条选出提交回调已切换镜像后发生同步重入的 48 例。可用 `--event wait` 复查等待阶段。完整结果按固定顺序对输入组合和观测值计算 SHA-256。摘要只便于比较，逐字段核对决定试验是否通过。

## 试验一　分区回调在同一调用栈里再次进入周期进程

[调度适配器](../../runtime/avionics/apex11.cpp)在 5 ms 周期中读取输入，准备候选镜像，发送准备诊断，再提交本地状态。准备诊断只说明准备阶段的情况。用[测试程序](../../runtime/avionics/host/test_reentry11.cpp)在服务或应用回调尚未返回时再次调用同一入口，可以区分以下三种失效。

| 触发位置 | 修复前可复现的错误 | 现在逐帧检查的结果 |
|---|---|---|
| `prepare-before` | 过早清理，外层回调返回后仍有候选 | 回调返回后清理一次，活动镜像逐字节不变 |
| `commit-after` | 同帧同时计入提交和丢弃，单钟末帧的完成状态还会覆盖首错 | 成功切换计一次提交，零次丢弃，保留 `REENTRY` 和原帧号 |
| `wait` | 健康监控记录当前帧，复核记录却进入下一帧并多读一次时钟 | 两份记录指向同一帧，不再读下一帧时钟，已提交状态保留 |

首错由首次失败锁存，只有外层调用者负责清理和报告。回调一旦开始执行，适配器无法强制阻止它切换镜像。提交回调必须在返回成功时已切换，在返回失败时保持活动镜像不变。`commit-before` 故意让回调继续并成功切换，`commit-fail` 则拒绝提交。已切换后才发现故障时 `failed_after_commit=1`。本版将普通等待超时也归入此类，状态仍为 `WAIT`。[历史表](../../docs/v011/data/partitions.csv)保留当时的标志值。重复进入清理或健康监控回调不会再触发第二次清理或报告。

[预期状态表](../../runtime/avionics/reentry11.py)独立列出各观测点的读钟次数、候选是否获接纳、诊断是否写出、活动镜像是否切换、是否清理以及首错。每个用例启动新进程，核对 15 个字段。每套接口与应用、启动方式的组合包含以下试验。

- 单钟共 59 例。17 类事件各在第 0、1、2 帧注入。3 种等待事件只在前两帧注入，末帧没有等待。另有正常运行和拒绝嵌套安装两项对照。
- 双钟共 74 例，增加 5 个检查点各 3 帧的重入。两套合成布局、悬停与倾转应用、冷与热启动合计 `2 × 2 × 2 × (59 + 74) = 1,064` 例。这些短序列只运行应用开头的三个周期。
- [指令仿真](../../runtime/avionics/cross11.py)用计数器应用复查驱动。两种大端架构各配两套接口，每组 34 例，含 10 个新增的重入用例。按[外设依赖说明](../../simulation/peripheral/README.zh-CN.md)准备 Zig、Unicorn 和 pyelftools 后运行 `python3 -B runtime/avionics/cross11.py --zig zig`。

这些试验限于单一所有者的同步重入。它们无法验证抢占、并发写入、线程安全、硬件时序或真实分区隔离。

### 台架怎样确认提交真的发生了

[分区台架](../../hardware/test/campaign.py)先让同一模型直接运行 12 帧，然后逐字节比较两套接口、10 种输入和冷、热启动下实际提交的轨迹。检查点位于第 3 帧，帧号从 0 开始。提交前失败只应保留前 3 帧，共 1,176 字节。提交后超时和等待超时应保留 4 帧，共 1,568 字节。等待失败时应有 4 次提交、0 次丢弃、20 次检查、1 次监控报告和 `after=1`。[历史台架表](../../docs/v012/data/injections.csv)在 `wait` 行保留原值 0。当前试验另行核对 20 份记录及 40 条轨迹前缀。

## 试验二　双槽参数独立确认与回退

[三通道试验](../../runtime/tests/test_load10_triplex.cpp)直接调用 [L10](../../runtime/src/load10.cpp)。每路有 64 种不完整写入预算、完整写入后未确认和完整写入后已确认，共 66 种结果。分别检查修订 1 到 2、2 到 3，覆盖两种活动槽方向。以清除易失上下文模拟重启。

| 重启后采用新修订的通道数 | 组合数 | 对指定新修订的检查 |
|---|---:|---|
| 0 | 549,250 | 三路仍为旧修订，拒绝 |
| 1 | 25,350 | 混合，拒绝 |
| 2 | 390 | 混合，拒绝 |
| 3 | 2 | 三路已确认且兼容，通过 |

合计 `2 × 66³ = 574,992` 组。每组将只读检查的结果逐路与独立重启的选槽结果核对。25,740 组混合来自穷举，**不能用于估计失效率**。在 `[2,2,1]` 中，第三路已尝试过修订 2，直接重试同一修订会被拒绝。三路分别确认修订 3 后，活动槽号即使不同也可通过。

### 在第 0 帧之前拦截不一致的配置

[悬停仿真](../../runtime/cli.cpp)可以从三路参数快照启动。以下命令分别运行，前三条预期退出码为 3，标准输出为空。第四条通过启动检查，完成 3,000 帧。Windows 下给可执行文件名加上 `.exe`。

```sh
../ot-tests/triplex_sil track --restart 2 confirmed confirmed tried
../ot-tests/triplex_sil track --restart 2 pending pending pending
../ot-tests/triplex_sil track --restart 2 confirmed empty confirmed
../ot-tests/triplex_sil track --restart 2 confirmed confirmed confirmed > ../ot-tests/track.csv
python3 -B tools/scenarios.py ../ot-tests/triplex_sil
```

参数依次是计划修订、P1、P2、P3。每次命令都从新的 RAM 构造记录。第一条在标准错误中显示 `selected=2,2,1`、`mismatch=4` 和 `committed=0`。第二条虽为 `2,2,2`，三路均待试用，`trial=7`。第三条缺少 P2，`unavailable=2`。掩码从最低位起对应 P1、P2、P3。启动报告中的提交数只统计初始化时刻。

| 每路输入 | 在修订 1 基础上模拟的历史 | 下次启动选中的修订 |
|---|---|---|
| `old`、`short`、`tried` | 保持原状、写入 63 字节、已试用 2 但未确认 | 已确认的 1 |
| `pending` | 完整写入 2，尚未试用 | 试用 2，拒绝进入悬停循环 |
| `confirmed` | 试用并确认 2 | 已确认的 2 |
| `empty` | 两槽为空 | 无可用记录，报告 0 |

[命令行核查](../../tools/scenarios.py)遍历两项计划与每路六种历史的 432 组组合。计划 1 的 27 组和计划 2 的 1 组通过，输出与同一构建的默认轨迹逐字节一致，其余 404 组均在首帧前停止。[启动试验](../../runtime/tests/test_restart10.cpp)还逐位破坏各路活动槽，共 1,536 次，检查本地回退后计划 2 仍被拒绝。

[启动入口](../../runtime/src/triplex10.cpp)仅对副本试读，重复检查不会消耗试用机会。各修订的物理参数固定，只有编号变化。计划来自可信调用方，若三路和计划一起回到旧版，本检查无法识别。该检查只约束 T10 悬停模型的冷启动，未覆盖飞行中重新加入或倾转模型。这里没有真实闪存、三路原子提交、数字签名或可信单调计数器。CRC 不能认证来源。

## 证据可追溯到哪里

| 本地试验 | 待验证需求 | 关口和后续试验 | 仍缺少的证据 |
|---|---|---|---|
| `prepare-before`、`commit-after`、`wait` | SW-05、SYS-07 | F04，A06 / A07，H03 | 实际调度、外部监视和硬件响应 |
| `test_load10_triplex`、`test_restart10`、`--restart` | HW-15、SW-04 | F06，A09，H09 | 可信版本来源、更新权限、断电介质与重新加入 |

[父需求表](../../runtime/trace.csv)、[关口](../gates.zh-CN.csv)与[实物试验表](../hil_cases.zh-CN.csv)保留各自的编号。这里列出相关性，所有载人关口仍开放，实物试验仍未运行。

## 参考项目怎样影响设计

| 一手资料 | 借鉴方法与证据边界 |
|---|---|
| [RTEMS 6.3 条件组合示例](https://docs.rtems.org/docs/6.3/eng/req/howto.html#example)、[追溯](https://docs.rtems.org/docs/6.3/eng/req/traceability.html)、[预鉴定](https://docs.rtems.org/docs/6.3/eng/prequalification.html) | 先列出输入和预期状态，再生成试验。记录计划数和漏测项。最终鉴定依赖具体系统和目标硬件。 |
| [ESA 2018 年资料，第 3–5 页](https://microelectronics.esa.int/gr740/rtems-smp-02122018-FSC_v3.pdf) | 第 3 页对 DAL-B 的描述限定为基于 RTEMS 4.8.0 的 EDISOFT 版本，鉴定数据包另行许可。第 5 页把 DO-178C 列在另一项 SMP 合同范围外。不能据此给 RTEMS 主线或本飞控标注民航等级。 |
| [Phoenix 公共示例](https://github.com/phoenix-rtos/phoenix-rtos-project)、[2026 年 1 月公告](https://phoenix-rtos.com/2026/01/12/phoenix-systems-and-licrit-announce-partnership-towards-aviation-certification-of-phoenix-rtos-178/) | 单独识别接口、具体内核和交付证据。公告描述了正在开展的工作，首阶段聚焦微内核，目标最高 DAL B。本项目只运行两种自建 APEX 接口替身。 |
| [wolfBoot 备份与恢复](https://www.wolfssl.com/products/wolfboot/)、[wolfCrypt 航电产品](https://www.wolfssl.com/wolfssl-support-178-dal/) | 将试用、确认与回退分开验证。这里仅研究 RAM 参数记录，未集成上述产品。 |
| [FlyONSPEED](https://www.flyonspeed.org/)、[Open-DO 访谈](https://opensource.com/government/13/4/can-do-interview) | 让贡献者能从[硬件设计](../../hardware/README.zh-CN.md)走到试验与反例。提交变更时给出受影响的假设、一条可复现的失败和修复后的对照。 |
