# G10 system monitors · G10 系统监控

[API / 接口](include/guards10.h) · [Implementation / 实现](src/guards10.cpp) · [Tests / 试验](tests/test_guards10.cpp) · [Synthetic feed map / 合成分区](../engineering/config/jas_reference.json)

**Software simulation only.** All thresholds below are test assumptions. They imply no aircraft ratings, approved limits, independent physical monitoring or compliance finding. The monitor cannot issue thrust, tilt or lift-removal commands.

**仅供软件仿真。** 下列阈值全部为合成试验假设，不代表飞机额定能力、批准限制、独立物理监控或符合性结论。本模块没有发送推力、倾转或解除升力命令的接口。

## Contract · 调用约定

Initialize one `G10State` per simulation with `g10_reset`. Call `g10_step` once per 5 ms model interval, starting at frame zero. Zero means the monitor accepted this sample. A nonzero result latches the first rejection code until reset. `bad_index` identifies the affected zone, axis or left member of a pair. `UINT_MAX` indicates a general error. Invalid inputs, gaps, repeated frames and rollover also stop the monitor. Rejection leaves power and motion history at the last accepted frame, clears ground confirmation and prevents further advancement. When the enclosing transaction can fail, stage a copy and commit only after all checks. Do not resume by resetting a failed controller in flight.

每轮仿真用 `g10_reset` 初始化独立的 `G10State`，随后每 5 ms 模型时间调用一次 `g10_step`，帧号自零开始。返回零表示本次样本通过监控。非零时首个拒绝原因锁存到复位。`bad_index` 给出问题分区、轴号或差动对左端的下标，通用错误为 `UINT_MAX`。输入无效、跳帧、重复或回卷都会停机。拒绝时保留上一有效帧的功率和运动历史，清除地面确认并禁止继续推进。外层事务仍可能失败时应先对副本试算，全项通过后再提交。不得将复位模拟状态作为空中故障恢复方式。

## SW-14 · Four power zones · 四区功率

The caller supplies total nonnegative kW for each of four zones. The J24-SIL example uses station order LO, LI, LT, RO, RI, RT and zero-based feed pairs (0,1), (0,2), (0,3), (2,3), (1,3), (1,2). Each receives half the synthetic motor load `200 × (T / 4000)^1.5` kW, with T in newtons. At exactly 4000 N per motor each zone receives 300 kW before other loads. Use that value solely to check the arithmetic. Hover power has yet to be measured. In the integrated model, the greater of the current and proposed thrust sets each motor's estimate. The caller adds installation loads before evaluating the monitor.

调用方为四个分区分别提供非负总功率，单位 kW。J24-SIL 示例按 LO、LI、LT、RO、RI、RT 排列站位，分区编号从零开始，双馈组合依次为 (0,1)、(0,2)、(0,3)、(2,3)、(1,3)、(1,2)。每区分担相应电机合成功率 `200 × (T / 4000)^1.5` kW 的一半，T 单位为牛顿。当六台电机分别为 4000 N 时，未计其他负载的每区功率恰为 300 kW。此值仅供算例核对。集成模型取每台电机当前推力与拟议推力的较大值估算，另加安装负载后再执行监控。

| Zone load / 区功率 | Per-zone accounting / 分区独立计数 |
|---|---|
| 0–800 kW inclusive | Every four consecutive accepted cool frames retire one used peak frame. No credit accumulates above the original budget. 每连续通过 4 个低负荷帧，恢复 1 帧已用峰值额度，不可超额积攒。 |
| >800 to 900 kW inclusive | Continuous operation. Keep used peak time and discard partial cooling credit. 允许持续运行，保留峰值用量，未满 4 帧的冷却计数清零。 |
| >900 to 1000 kW inclusive | Spend one peak frame and clear partial cooling credit. Accept up to 400 accumulated frames (2 s). Reject the next peak frame with `G10_PEAK`. 每帧消耗一帧额度并中断冷却累积，峰值可累计 400 帧（2 秒），再申请峰值即拒绝。 |
| Negative, nonfinite or >1000 kW | Immediate `G10_POWER` rejection. 负数、非有限值或超过峰值上限均立即拒绝。 |

After all 400 peak frames are used, 1,600 accepted cooling frames (8 s) restore the full allowance if no rejection has occurred. Cooling cannot clear a latched fault. This counter model omits energy reserve, battery state, temperature, voltage, aging, winding loss and thermal transients. It checks a proposed load and cannot reallocate thrust or establish Q03.

用尽 400 帧峰值额度后，只要尚未触发拒绝，连续通过 1,600 帧低负荷运行（8 秒）可恢复全部额度。冷却不能解除已锁存故障。计数模型未包含剩余能量、电池状态、温度、电压、老化、绕组损耗及热瞬态。它只检查拟议负荷，无法重新分配推力或证明 Q03。

## SW-26 · Tilt motion · 倾转运动

The six measured angles and six commands are in radians. Commands must lie in [0, π/2]. Simulated measurements include a 0.020 rad margin beyond each endpoint. A nonfinite or out-of-range angle returns `G10_TRAVEL`. Check pairs (0,3), (1,4), (2,5) in both measured and commanded angles. An absolute difference over 0.040 rad returns `G10_DIFFERENTIAL`.

六个实测角与六个指令角均用弧度。指令范围为 [0, π/2]，模拟测量两端各容许 0.020 rad 余量。非有限值或越界返回 `G10_TRAVEL`。分别检查实测角和指令角的 (0,3)、(1,4)、(2,5) 三对左右差动，绝对差超过 0.040 rad 时返回 `G10_DIFFERENTIAL`。

The first sample establishes position. Thereafter, the current command describes the sampled interval. Its difference from the previous measurement determines the requested direction outside a ±0.001 rad deadband. Track the furthest measured progress in that direction. A retreat greater than 0.002 rad from that point returns `G10_REVERSE`, even across multiple small steps. A direction change resets the reference to the preceding measurement. Inside the deadband the monitor updates the reference without a reverse-motion test. It cannot detect all jams, unintended drift, sensor common modes, or physically unsafe transient loads. The near-hover plant does not supply independent tilt dynamics. Q01 and Q02 remain open.

首帧只建立位置基准。此后把本帧指令视为刚采样区间的目标，与前次测量之差超出 ±0.001 rad 死区时确定运动方向。跟踪该方向上的最远实测位置，即使由多个小步累积，只要从该位置反退超过 0.002 rad 即返回 `G10_REVERSE`。目标方向改变时以前次测量重新建立基准。死区内更新基准，不作反向检验。该机制不能覆盖全部卡滞、非指令漂移、传感器共模及危险瞬态载荷。近悬停模型没有独立倾转动力学，Q01 与 Q02 仍开放。

## SW-28 · Air/ground indication · 空地指示

`ground_mask` uses three low bits. A set bit means one simulated source reports ground contact. Other bits cause `G10_GROUND_INPUT`. At least two votes plus `pilot_idle` must persist for 100 consecutive frames (0.5 s) before `ground_confirmed` becomes true. Loss of either condition clears confirmation and restarts the count immediately. A single false contact indication cannot confirm ground, even with idle asserted. Confirmation remains advisory. Two correlated false indications, sensor independence, touchdown dynamics and actual lift management require separate verification.

`ground_mask` 的低三位分别表示三个模拟接地来源，置位表示报告接地。更高位非零时返回 `G10_GROUND_INPUT`。至少两票接地且 `pilot_idle` 持续 100 帧（0.5 秒）后，`ground_confirmed` 才为真。任一条件丢失立即撤销确认并重新计时。即使驾驶员已请求怠速，单个虚假接地指示也不能确认地面状态。确认仅作提示。双路相关误报、传感器独立性、接地动力学和真实升力管理仍需单独验证。

## Reproduce · 复现

Run from the checkout root with Zig on PATH. 在仓库根目录运行，确保 PATH 中可以找到 Zig。

```powershell
$test = Join-Path $env:TEMP 'test_guards10.exe'
zig c++ -std=c++20 -O2 -fno-exceptions -fno-rtti -Wno-missing-field-initializers -Wall -Wextra -Wconversion -Werror -Iruntime/include runtime/src/guards10.cpp runtime/tests/test_guards10.cpp -o $test
& $test
```

The standalone tests cover all four zones, interrupted and complete cooling, peak exhaustion, atomic rejection, all six motion axes, command reversals, all 16 ground-mask/idle combinations, invalid values, latching and reset. The code runs on a host without any physical inputs or outputs.

独立试验覆盖四区功率、冷却中断与恢复、额度耗尽、整帧拒绝、六个倾转轴、主动换向、全部 16 种接地掩码与怠速组合、非法值、闭锁和复位。所有试验仅在宿主机上运行，没有物理输入输出。
