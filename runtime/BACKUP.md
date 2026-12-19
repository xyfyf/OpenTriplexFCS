# B10 · 双路热备悬停研究 / Dual hot-standby hover study

**纯软件地面试验。** B1 和 B2 独立保留各自的测量噪声、状态和时序。两路共用进程、传感器建模假设、观察器和控制律代码。没有物理隔离、硬件、真实外设接入或飞行许可。此处的“备份”描述仿真中的功能角色。

**Offline ground simulation only.** B1 and B2 have separate noise streams, state and timing. Both use the same process, sensor modeling assumptions, observer and control law code. No physical segregation, hardware, real peripheral access or flight authorization is present. Backup describes a role in the experiment.

[接口 / API](include/backup10.h) · [实现 / Implementation](src/backup10.cpp) · [独立试验 / Standalone tests](tests/test_backup10.cpp)

## 输入和失效 / Inputs and failure behavior

两路用 `b10_reset` 分别初始化为 0、1，从第 0 帧并行热算，每帧 5 ms。每次调用 `b10_step` 只计算本路的机体向上推力和滚转、俯仰、偏航力矩需求，单位 N 和 N·m。非零 fault、帧序错误、无效输入、异常状态或超出研究范围均锁存本路失效。false 时输出保持原值，调用者必须丢弃。不会自动接管、清零推力或恢复权限。由外部仿真判定成对认可、权限代次、限幅和执行结果。

Initialize separate instances with `b10_reset` and lane indices 0 and 1. Run both continuously from frame 0 at 5 ms intervals. Each `b10_step` computes only that lane's body-up thrust and roll, pitch and yaw moment demands in N and N·m. Nonzero fault, sequence errors, invalid input, state anomalies and operation beyond the study limits latch a lane failure. On false, discard the unchanged output. There is no automatic takeover, thrust zeroing or authority restoration. The enclosing simulation owns pair agreement, authority epochs, limiting and execution.

## 合成器和观察器 / Synthetic instruments and observer

1. 只有 `instrument` 读取合成真值。B1 构造 NED 跟踪、机体坐标下的下向参考与前向轴水平分量。B2 构造 ENU 跟踪、前向轴方向和右轴、下轴的向上投影。两路独立生成有界扰动并用不同分辨率量化位置、速度、方向与陀螺。它们假设近场有可用的独立绝对位置、速度和方向参考，尚无对应的实物精度和时延证据。
2. `decode` 和 `observe` 只用量化观测。固定增益互补观察器积分机体角速度，利用方向参考修正姿态，利用速度推进位置，再用跟踪位置修正。离散跳变检查覆盖位置和姿态。没有输入主导航估计、协方差或主控制需求。
3. `demand_for_hover` 以 NED 原点和零航向为参考，按 2,400 kg、三轴惯量 4,800、6,200、8,700 kg·m² 计算有界的低阶反馈。试验只覆盖近悬停恢复，不含航线、倾转、接地、动力不足着陆或已验证的失去备份处置。

1. Only `instrument` reads synthetic truth. B1 generates NED tracking, a body-frame down reference and the horizontal components of the forward axis. B2 generates ENU tracking, forward direction and the upward projections of the right and down axes. Each lane adds independent bounded disturbances and uses different quantization for position, velocity, direction and gyro. The study assumes local absolute position, velocity and direction references. No physical sensor accuracy or latency evidence supports them yet.
2. `decode` and `observe` use only quantized observations. A fixed-gain complementary observer integrates body rates and corrects attitude from the directional reference. Velocity propagates position before tracker correction. Discontinuity checks cover position and attitude. The primary estimate, covariance and primary demand are absent from these inputs.
3. `demand_for_hover` uses the NED origin and zero heading as references, a mass of 2,400 kg and principal inertias of 4,800, 6,200 and 8,700 kg·m² for bounded low-order feedback. Coverage is limited to near-hover recovery. Routes, transition, ground contact, power-deficient landing and verified responses to loss of backup remain outside scope.

## 主机测试 / Host tests

在仓库根目录使用 Zig 0.13.0。Run with Zig 0.13.0 from the repository root.

```powershell
$exe = Join-Path $env:TEMP 'test_backup10.exe'
zig c++ -std=c++20 -O2 -fno-exceptions -fno-rtti -Wno-missing-field-initializers -Wall -Wextra -Werror -Wconversion -ffp-contract=off -Iruntime/include -Iengineering/sensors/include runtime/src/backup10.cpp runtime/tests/test_backup10.cpp -o $exe
if ($LASTEXITCODE -eq 0) { & $exe }
```

两次各运行 3,200 帧，均同时计算两路，仅将其中一路接入独立的合力和力矩模型。初始有位置、速度、姿态和角速度偏差，第 400–429 帧施加外扰。模型有 45 ms 一阶响应，无逐桨分配、供电、接触或真实安装误差。下表是每个分量的最大瞬时绝对差和最后 2 秒位置误差模长上界。

Both runs compute both lanes for 3,200 frames and use one lane at a time in a separate force and moment model. Initial position, velocity, attitude and rate errors are nonzero. A disturbance acts during frames 400–429. The model has a 45 ms first-order response. It omits individual propulsor allocation, power distribution, contact and real installation errors. Columns show the maximum instantaneous absolute difference for each component and peak position error norm during the final 2 seconds.

| 闭环 / Selected | ΔF N | ΔL N·m | ΔM N·m | ΔN N·m | 末段位置 / Final interval position m |
|---|---:|---:|---:|---:|---:|
| B1 | 6.591432 | 19.210817 | 23.675407 | 1.959718 | 0.0000913 |
| B2 | 7.163093 | 20.072747 | 22.889584 | 2.011787 | 0.0001440 |

各分量 100 N 或 100 N·m 仅用作回归判据，无法排除共同错误。末段误差取决于理想化参考和扰动模型，不能预测实机定位精度。另测失效锁存、错误帧号、非法通道、位置突跳、无效四元数、超限角速率、状态损坏和拒绝时输出不变。

The 100 N or 100 N·m component thresholds are regression criteria only. They cannot exclude common errors. Final errors depend on idealized references and disturbances and cannot predict physical positioning accuracy. Separate tests cover failure latching, incorrect sequence, invalid lane, position jumps, invalid quaternion, excessive angular rate, corrupt state and unchanged output on rejection.
