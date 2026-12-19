# E10 virtual effector endpoints · E10 虚拟作动端

[API / 接口](include/endpoint10.h) · [C++20 implementation / 实现](src/endpoint10.cpp) · [Host tests / 主机试验](tests/test_endpoint10.cpp)

**Offline software experiment only.** Six simulated thrust stations prepare one complete vector. The caller sees a new vector only after every station passes. No physical interface, motor driver or live bus exists here. A rejected transaction ends this model run. It provides no aircraft fallback response.

**仅供离线软件实验。** 六个虚拟推力站各自准备一份完整向量。六站全部验证通过，调用方才能看到新的输出。此模块没有物理接口、电机驱动或真实总线。拒绝事务意味着模型运行停止，不能据此定义飞机故障后的安全响应。

## Calling contract · 调用约定

Call `e10_reset` once per run. Pass one `E10State` to a single caller and use separate input and output arrays of six binary64 values in newtons. Frames start at zero and increase by one every 5 ms of model time. Reject a sequence gap, duplicate, unsupported event, invalid argument, frame rollover or authority epoch overflow. On success all six output values preserve the original binary64 representation, including signed zero. On failure return false, leave output bytes unchanged, clear `accepted_mask` and latch the first reason until reset. Discard stale outputs on failure. The preceding committed frame count, source mask, isolation and epoch remain available for diagnosis.

每轮先调用 `e10_reset`。单个调用方独占一个 `E10State`，输入与输出使用分开的六元素双精度数组，单位为牛顿。帧号自零起，每 5 ms 模型时间递增一次。跳号、重复、未知事件、错误参数、帧计数回卷或权限代次溢出都会被拒绝。成功时六个输出保持原始 binary64 位型，包括带符号零。失败时返回 false，输出字节保持原样，清空 `accepted_mask` 并锁存首个原因直到复位。失败后必须丢弃旧输出。此前的提交计数、来源掩码、隔离状态和权限代次保留用于诊断。

| Field / 字段 | Rule / 约束 |
|---|---|
| `votes` | Primary channels use bits 0–2 and require at least two. Backup channels use bits 3–4 and require both. No mixing. Valid masks are 3, 5, 6, 7 and 24. 低三位为主控，至少两票。高两位为备份，必须同时有效。主备不得混合。 |
| `isolated` | Six low bits map to array indices 0–5. An isolated entry must be zero. All entries must be finite in [0, 10000] N. These are test limits. 低六位对应下标 0–5。隔离通道指令必须为零，每项均为有限值。此范围仅作测试。 |
| `epoch` | Starts at 1 on first commit and increments on a changed voting or isolation mask. The enclosing system decides whether a source transition is permissible. 首次提交为 1，来源或隔离掩码变化时递增。是否允许切换由上层判断。 |
| `accepted_mask` | 63 after complete acceptance, 0 on rejection or reset. 全部接受后为 63，拒绝或复位后为 0。 |

## Prepare and publish · 准备与发布

Each approved source is modeled as sending each station an 84-byte little-endian command containing frame, epoch, masks, station, source, six values, release time and CRC-32. A separate 44-byte permit is derived from the expected context before reception and checked independently for station, authority, enable, window and CRC. No permission comes from the command itself. The permit window is [500, 4500) µs after release. Station k receives at 1000 + 50k µs and checks permission again for the common 3000 µs commit point. These are synthetic event times. The records are private to this test and incompatible with the earlier T6B1 record despite the same command length.

每个获准来源向各站发送模拟的 84 字节小端命令，含帧号、权限代次、掩码、站号、源号、六个推力值、释放时刻与 CRC-32。独立的 44 字节许可记录在接收前根据预期上下文生成，分别核对站位、权限、使能、时间窗及 CRC。命令本身不能产生许可。许可窗为释放后 [500, 4500) µs。站 k 在 1000 + 50k µs 收到命令，按统一的 3000 µs 提交时刻再次核验许可。上述时刻均为合成事件时间。命令长度虽与早期 T6B1 相同，布局彼此不兼容。

Every station requires exactly one valid copy from every source in the approved set. Compare complete vectors bit for bit within each station and across stations. Compare the final vector to the original proposal. A single publication point copies the prepared vector after all checks. Faults target the sixth station after five have prepared.

各站必须从每个预定来源恰好收到一份有效副本。站内跨通道、站间均逐位比较完整向量，最终再与原提案核对。只有全部检查通过才统一复制输出。故障注入针对最后一站，此时前五站均已准备。

| `fault` | Event / 事件 |
|---|---|
| 0 | Normal / 正常 |
| 1–3 | Missing source, corrupted payload, stale frame with recomputed CRC / 缺源、载荷损坏、重算 CRC 的旧帧 |
| 4–6 | Different vector at one station with valid CRC, expired permit window, explicit denial / 校验有效的站间分裂、许可过期、显式拒绝 |
| 7–9 | Duplicate source, mismatched isolation, wrong source / 重复来源、隔离不符、来源错误 |
| 10–12 | Early arrival, corrupt permit, conflicting channels with valid CRC / 提前到达、许可损坏、校验有效的站内通道矛盾 |

## Evidence and limits · 验证与限制

From the repository root with Zig on PATH, place the executable outside the checkout. 在仓库根目录运行以下命令，将可执行文件置于仓库之外。

```powershell
$test = Join-Path $env:TEMP 'test_endpoint10.exe'
zig c++ -std=c++20 -O2 -fno-exceptions -fno-rtti -Wno-missing-field-initializers -Wall -Wextra -Wconversion -Werror -Iruntime/include runtime/src/endpoint10.cpp runtime/tests/test_endpoint10.cpp -o $test
& $test
```

The host test covers 4,096 source/isolation mask pairs, 36 injected transactions, per-element bounds, invalid arguments, sequence and epoch edges, and 400 consecutive bitwise comparisons. The model copies an already selected proposal across simulated sources. Permits share expected context with the command producer. CRC detects accidental corruption and does not authenticate a sender. A single-process publication point cannot establish real distributed agreement under partition, independent monitoring, physical timing bounds, reboot protection, actual thrust or safe recovery. All six thrust stations can be marked isolated with zero commands in this protocol test. Aircraft-level feasibility requires separate evidence.

试验覆盖 4,096 组来源和隔离掩码组合、36 次事务故障注入、逐元素边界、错误参数、序号与代次边界，以及 400 帧连续逐位比对。各模拟来源复制已选出的提案。许可与命令生产者共享预期上下文。CRC 可检出偶发传输损坏，不能认证来源。单进程统一发布无法证明真实网络分区下的分布式一致性、监控独立性、物理时限、跨重启防重放、实际推力或安全恢复。协议试验可以用全零命令隔离全部六站。整机可行性仍需单独论证。
