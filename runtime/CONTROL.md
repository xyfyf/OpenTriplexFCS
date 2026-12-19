# C10 near-hover control · C10 近悬停控制

**Offline simulation only.** This C++20 module maps a synthetic estimate and a target to a requested body wrench. It has no sensor, actuator, board or real-time interface. Its numerical limits are test assumptions. They cannot authorize a flight or establish a safe flight envelope.

**仅供离线仿真。** 本模块把合成估计值和目标转换为机体系推力、力矩需求。没有传感器、作动器、实板或实时接口。文中数值仅为试验假设，不能用于放飞或证明安全飞行包线。

[Interface / 接口](include/control10.h) · [C++20 implementation / 实现](src/control10.cpp) · [Host test / 主机试验](tests/test_control10.cpp)

## Contract · 调用约定

Call `c10_reset` before first use with a separate `C10State` for each simulated lane. Then call `c10_step` once per 5 ms of simulation time. Set `saturated` from the preceding allocator's limit or unmet-demand indication. Use false at initialization. The caller owns timing, freshness, sequence, mode and source checks. Pass nonoverlapping buffers. A rejected step returns false without modifying either state or output. Discard the output on rejection. If the enclosing frame can fail later, run the step on a temporary state and commit that state only when the entire frame is accepted.

每个模拟通道单独持有一个 `C10State`，先调用 `c10_reset`，再每隔 5 ms 模型时间调用一次 `c10_step`。首帧将 `saturated` 置为 false，后续使用上帧分配受限或需求未满足标志。调用方负责时序、新鲜度、序号、模式和来源检查。各缓冲区不能重叠。拒绝时返回 false，状态与输出均保持原值，调用方必须丢弃该输出。若整帧后续仍可能失败，先用状态副本运行，整帧通过后再提交副本。

| Input or output / 输入输出 | Convention and accepted bounds / 约定及边界 |
|---|---|
| `e.p`, `e.v` | NED north/east/down 北东地。Horizontal radius ≤12 m, horizontal speed ≤5 m/s, absolute down position ≤8 m, absolute down velocity ≤4 m/s。水平半径、水平速度、垂向位置绝对值、垂速绝对值依次受限。 |
| `e.q`, `e.omega` | Scalar-first quaternion [w,x,y,z] rotates forward/right/down into NED. Norm 0.99–1.01, normalized locally. Tilt ≤25°. Body rates ≤2 rad/s in magnitude per axis. 标量在前，机体前右下旋至北东地。四元数模长合格后局部归一化，倾角及各轴角速率分别限幅检查。 |
| `t.p`, `t.yaw` | Absolute NED target ±5 m per axis. Absolute heading ±2π rad. Positive heading turns north toward east. 北东地绝对目标每轴 ±5 m，绝对航向角在 ±2π 内，由北向东为正。 |
| `demand` | [T, L, M, N]. T along negative body Z in N. Right-handed body moments in N·m. T 沿机体负 Z，单位 N。滚转、俯仰、偏航力矩按机体右手系，单位 N·m。 |

## Control design · 控制设计

The fixed synthetic mass is 2,400 kg. Gravity is 9.80665 m/s² and principal inertias are [4800, 6200, 8700] kg·m². Changing a JSON configuration does not retune this code.

模型采用固定合成质量 2,400 kg、重力加速度 9.80665 m/s² 和主轴惯量 [4800, 6200, 8700] kg·m²。修改 JSON 不会自动更新本模块。

1. **Position and velocity.** Position error times 0.55 horizontally and 0.78 vertically gives velocity references, bounded at 1.6 m/s horizontally and ±0.9 m/s vertically. Velocity error gains are 1.45 and 2.0. Down acceleration is bounded at ±1.35 m/s². Horizontal acceleration is bounded by the available vertical specific force times tan(6°). From 12° to 25° of measured tilt this bound decreases linearly in cosine to zero.
2. **Integral protection.** Position error contributes acceleration through integral gains of 0.075 horizontally and 0.20 vertically. Per-axis limits are ±0.28 and ±0.40 m/s². Update only within 0.7 m of the target in the corresponding horizontal or vertical channel and only while that channel remains within its limits. Freeze all integrators on a prior allocator saturation or current output magnitude or slew limit. Frozen terms remain bounded. No achieved-wrench feedback is available.
3. **Attitude and body rates.** The first accepted step initializes the heading reference from measured yaw. Subsequent target increments use the shortest wrapped difference, with +π for an exact half-turn tie. Increments are bounded by 0.22 rad/s and the reference is also constrained to ±0.5 rad of measured yaw. Abrupt estimator jumps may move this constraint. The desired quaternion aligns negative body Z with the required specific force. Twice the signed vector part of the body-frame error quaternion drives rate targets. Gains are 2.7 for roll/pitch and 0.60 for yaw. Rate limits are 0.60 rad/s jointly in roll/pitch and ±0.24 rad/s in yaw.
4. **Wrench.** Total thrust compensates for measured tilt. Moment demands use angular rate errors with gains [8, 8, 1.8], principal inertia and gyroscopic coupling. Reset initializes the previous request to level hover. Bounds on [T,L,M,N] are [20000–30000, ±10000, ±10000, ±720]. Maximum absolute changes per 5 ms are [100,650,650,40]. These limits cannot establish feasibility for a given propulsor layout or failure.

1. **位置与速度。** 水平及垂向位置误差分别乘 0.55 和 0.78，得到速度参考。水平合速限 1.6 m/s，垂速限 ±0.9 m/s。速度误差增益分别为 1.45、2.0。向下加速度限 ±1.35 m/s²。水平加速度上界为垂直所需比力乘 tan(6°)，实测倾角从 12° 增至 25° 时，上界随倾角余弦线性减至零。
2. **积分保护。** 水平和垂向位置误差的积分增益分别为 0.075 和 0.20，各轴加速度积分项分别限于 ±0.28 和 ±0.40 m/s²。仅在对应水平或垂向误差不超过 0.7 m、对应通道未限幅时更新。上帧分配饱和、本帧需求限幅或限速都会冻结全部积分项。没有实际合力和力矩反馈。
3. **姿态与角速率。** 首个有效周期从实测航向初始化参考，沿最短圆弧变化，正好半圈时取 +π。增量按 0.22 rad/s 限制，另约束参考与实测航向相差不超过 ±0.5 rad。估计突变可使该约束随之移动。目标四元数将机体负 Z 对准所需比力。以机体系误差四元数按最短弧选符号后的向量部分乘二，生成角速率目标。滚俯和偏航增益分别为 2.7 和 0.60，滚俯合角速率限 0.60 rad/s，偏航限 ±0.24 rad/s。
4. **力和力矩。** 总推力补偿实测倾斜。角速率误差按 [8,8,1.8] 增益、主轴惯量和陀螺耦合项转换为力矩。复位后从水平悬停配平值起步。[T,L,M,N] 限制为 [20000–30000, ±10000, ±10000, ±720]，每 5 ms 最大绝对变化量为 [100,650,650,40]。这些约束不能证明指定布局或故障下存在可行分配。

## Reproduction · 复现

From the repository root, compile the two C++ files together. On Windows use `zig c++` in place of `c++` and run the resulting .exe. Keep strict floating-point semantics. No external library beyond the C math library is required.

从仓库根目录编译以下两个源文件。Windows 可将 `c++` 换为 `zig c++` 并运行生成的 .exe。保留严格浮点语义，仅依赖标准 C 数学库。

```sh
c++ -std=c++20 -O2 -fno-exceptions -fno-rtti -Wno-missing-field-initializers -Wall -Wextra -Werror -Wconversion -I runtime/include runtime/src/control10.cpp runtime/tests/test_control10.cpp -lm -o test_control10
./test_control10
```

The independent test fixture uses Newton–Euler dynamics, a one-frame delay and a first-order 45 ms wrench response. It omits allocation, aerodynamics, contact, measurement errors and hardware. The disturbance is a roll moment from frames 500 through 544. One case adds a persistent north acceleration bias. The final criteria are position error below 0.035 m, speed below 0.008 m/s and heading error below 0.005 rad. These are regression thresholds only.

独立试验夹具采用牛顿–欧拉动力学、单帧延迟及 45 ms 一阶力和力矩响应，未模拟分配、气动、接地、测量误差或硬件。滚转扰动力矩覆盖第 500 至 544 帧，另一个工况加入持续向北加速度偏置。终点要求为位置误差小于 0.035 m、速率小于 0.008 m/s、航向误差小于 0.005 rad。判据仅用于回归。

| Target NED in m / 目标 | Yaw start → target in rad / 航向 | Roll pulse in N·m / 扰动 | North bias m/s² / 偏置 | Frames / 帧 | Final 3D error m / 末点误差 |
|---|---|---:|---:|---:|---:|
| [2, −1, −0.65] | 0 → 0.33 | 0 | 0 | 4000 | 0.011980 |
| [5, −5, −5] | 0 → π | 900 | 0 | 6000 | 0.006518 |
| [−2, 1, 2] | 3.05 → −3.05 | 2000 | 0 | 4000 | 0.012982 |
| [0, 0, 0] | 0 → 0 | 2000 | 0.14 | 7000 | 0.004490 |

The test also checks malformed inputs, state and output rollback, quaternion sign equivalence, heading wrap in both directions, integrator hold and release, magnitude limits and per-step slew. No evidence is supplied for target timing, transition, cruise, landing, failure recovery or crewed operation.

测试同时检查畸形输入、状态和输出回滚、四元数正负等价、双向航向跨界、积分冻结及释放、幅值和单步变化限制。没有目标板时序、过渡、巡航、着陆、故障后恢复或载人运行证据。
