# 导航、角速度控制与输出复核
[English](Algorithms.md) · [首页](../README.zh-CN.md) · [飞控算法库](Flight-Control.zh-CN.md)

默认 CMake 主机构建为 **24-PID**。每条逻辑通道都有独立的双精度误差状态卡尔曼滤波器和角速度控制器。[独立航线库](../runtime/include/pilot11.h)接收已经过质量检查的估计值。[主机任务](../runtime/src/mission11.cpp)另有传感器建模和状态估计环节。在主机任务中加 `--managed` 启用新的固定翼交接。

## 为什么同时出现 24、22 和 15 维

四元数存储四个分量，局部旋转误差有三个自由度。完整[状态定义](../engineering/navigation/eskf.h)含 25 个名义状态标量、24 个误差分量和 24 × 24 协方差矩阵。下表从零编号。

| 误差下标 | 状态 | 单位 |
|---|---|---|
| 0–2、3–5 | 北东地位置、速度 | m、m/s |
| 6–8 | 机体系右乘姿态误差 | rad |
| 9–11、12–14 | 加速度计和陀螺仪零偏 | m/s²、rad/s |
| 15–17、18–20 | 地磁矢量和机体系固定磁偏置 | µT |
| 21 | 局部地形向下坐标 | m |
| 22–23 | 北向和东向风 | m/s |

- [PX4 生成的状态定义](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/modules/ekf2/EKF/python/ekf_derivation/generated/state.h#L12-L55)区分名义状态和切空间维数。[ArduPilot EKF3](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/libraries/AP_NavEKF3/AP_NavEKF3_core.h#L573-L589) 的 24 项中包含四个四元数分量，其[活动状态上限](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/libraries/AP_NavEKF3/AP_NavEKF3_Control.cpp#L214-L233)可以变化。仅凭维数无法判断算法相同或精度优劣。
- 22 维构建去掉风状态，差压融合返回不支持。[15 维基线](../engineering/sensors/include/nav15.h)保留历史预测和观测方程。自有实现统一使用 C++20 和 `.cpp`，包括驱动、估计、控制、分配、监控与分区适配。`.h` 保留供 C 程序调用的接口和固定布局，`.hpp` 提供具名 C++ 类型。重编所有调用端时要统一宏和头文件版本。语言选择本身不能证明适航符合性。

## 估计和数据完整性

[预测和更新](../engineering/navigation/eskf.cpp)采用 IMU 中点姿态、有界指数映射和 SO(3) 右雅可比。对同组观测联合进行归一化创新检验，使用 Cholesky 分解求解、Joseph 协方差更新和姿态校正后的误差重置变换。无效观测按组记录，数值故障回滚并锁存。诊断时应联合查看 `fresh`、`reason`、`nis`、`accepted` 和 `rejected`。

[前端](../runtime/src/observe10.cpp)为延迟 15 ms 的气压数据最多回放四帧。GNSS、三轴磁场和气压约束主导航解。合成的 20 Hz 向下斜距只修正地形。50 Hz 差压输入只修正风，要求最近 300 ms 内有有效 GNSS 更新、压差至少 25 Pa、预测轴向空速 ≥8 m/s。观测模型假设垂直风为零。主状态的不确定性会进入两种创新检验。当前不提供地形跟随或独立风完整性保证。任务空速监控仍使用单独的合成风基准。

## 从姿态指令到执行器发布

[姿态律](../engineering/control/attitude.cpp)分离倾斜和航向。[角速度环](../engineering/control/rate.cpp)计算 `Kp (ωsp − ω) + I − Kd filtered(dω/dt) + Kff ωsp`。对测量微分滤波可避免目标阶跃直接冲击微分项。积分随时间衰减，大误差时减弱积累。带符号的饱和反馈阻止继续积累，允许反向退积分。断帧会重置微分历史。重复和旧帧号无法改变积分年龄，调用方仍需拒绝过期样本。

[倾转控制律](../runtime/src/tilt_law11.cpp)用惯量和陀螺耦合项把角加速度换成力矩。[分配器](../runtime/src/tilt_alloc11.cpp)按实测倾角求解六路推力和四个舵面。[第二条计算路径](../runtime/src/tilt_recheck11.cpp)重构力和力矩。倾转路径的残差定义为请求减分配值，悬停路径在[反馈前反转符号](../runtime/src/triplex10.cpp)。分配缺口和执行器跟踪滞后是两个不同的量。复算与求解共享几何和系数，共同模型错误可能同时漏检。

可查阅 [PX4 姿态环](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/modules/mc_att_control/AttitudeControl/AttitudeControl.cpp#L148-L215)、[角速度控制](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/lib/rate_control/rate_control.cpp#L71-L122)、[分配残差](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/modules/control_allocator/ControlAllocator.cpp#L690-L709)、[ArduPilot PID](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/libraries/AC_PID/AC_PID.cpp#L242-L350) 和[电机限幅](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/libraries/AP_Motors/AP_MotorsMatrix.cpp#L277-L396)。PX4 对测量角速度求导，所引 ArduPilot 实现对滤波误差求导并另设前馈项。本项目采用测量微分。

## 转弯时，俯仰角速度怎样进入三个机体轴

先看[两帧换票](../engineering/control/client/attitude.cpp)。`FlightPlan::attitude_limits` 是两个参考角加速度上限，单位 rad/s²。全零沿用原来的角速度限幅。启用时两个值都要在 0.10–10.0 范围内。该范围只是软件输入校验，实际取值需要机体数据支持。

1. [姿态目标](../runtime/src/tilt_law11.cpp)结合纵向配平、气动侧力、航迹曲率和保护限制，给出滚转、俯仰目标。三路都从上次获选的角度和角速度起步，各路的传感器和控制积分独立保留。
2. [离散捕获](../engineering/control/AttitudeProfile.cpp)每 5 ms 计算一次末端角速度，按相邻角速度的均值推进角度。滚转、俯仰速率上限分别为 0.30 和 0.32 rad/s。每个方向都按[离散刹停距离](../engineering/control/DiscreteBraking.hpp)预留空间。曲率预瞄给出的滚转目标率只在这里用一次。
3. [保护接管](../engineering/control/AttitudeCommand.cpp)可以打断正常加速度限制。航迹走廊介入时滚转优先回收，能量不足时俯仰优先回收，气流或升力保护可同时接管两轴。恢复时每帧角度变化仍受限，相应轴的前馈清零。这里约束的是指令，飞机能否跟上取决于可用力矩和动力学。
4. [四元数姿态环](../engineering/control/attitude.cpp)将三个转轴分别转到当前机体系。滚转绕目标机头，俯仰绕目标航向右侧的水平轴 `[-sin ψ, cos ψ, 0]`，航向绕当地向下轴。飞机带坡度时，俯仰指令会同时影响机体系的俯仰和偏航角速度。
5. [发布复核](../runtime/src/AttitudeReview.cpp)从原始测量和上一帧积分重求配平及坡度目标，再核对起点、步长、末端角速度和前馈。两种错误目标即使碰巧都产生同一个限速步长，也不能互换。复核与控制共用配平模型。

## 表决后，各路怎样更新积分

[三路反馈示例](../engineering/control/client/feedback.cpp)给定相同的竖直短舱和不同的滚转角速度。第 1 路的整套指令获选。第 0 路和第 2 路的滚转力矩残差分别为 +240 和 −240 N·m。若各路只看自己的局部分配，三个残差都会接近零。

[CommandFeedback.cpp](../runtime/src/CommandFeedback.cpp) 在本路实测倾角处，计算获选指令相对本路候选的推力和力矩变化。用本路原始残差减去这个变化，再除以本路使用的转动惯量，得到角加速度缺口。另一条路径从六台电机、四个舵面和气动配平项重算绝对载荷。相同的机体模型错误仍可能影响两条路径。

- `voting_mask` 标出支持获选指令的通道。`feedback.tracking_mask` 标出需要跟踪它的通道。若 0 和 1 相容、1 和 2 相容，而 0 和 2 不相容，未计票的第 2 路仍可能在下一帧参与控制。它可以更新积分，不能否决第 0 和第 1 路的决定。隔离通道的输出行全零。
- [ForceWindow.cpp](../engineering/control/ForceWindow.cpp) 在六站行程和电机上限内，先取向上分力最大的一角，再按每损失 1 N 支撑可换得的目标方向分力排序，求维持承载下限的分力区间。上下端各带一组六站推力。区间没有预留三轴力矩，两个方向的极值也不一定能同时达到。
- 启用 `min_projected_support` 后，[ForceFeedback.cpp](../engineering/control/ForceFeedback.cpp) 将沿迹残差送给速度和总能量积分，将扣除机翼承载后的向上残差送给旋翼高度积分，将俯仰残差送给固定翼能量平衡积分。正负缺口分别处理，反向退积分可以回到零。每次复算都从衰减后的原值和同一次试算值开始。
- `OT_FORCE_FLOOR_IMPOSSIBLE` 表示连最大向上分力也不够。此时范围只反映电机行程。`OT_FORCE_FLOOR_MISSED` 表示获选向量未达到下限。读回滞后需要用下一帧的传感器数据另行判断。

核对 [test_command_feedback.cpp](../engineering/control/test_command_feedback.cpp) 的独立力臂求和，以及 [test_force_feedback.cpp](../engineering/control/test_force_feedback.cpp) 的等总推力、不同方向分力用例。

## 还能不能换一种分配，补足向上分力

[单帧算例](../engineering/control/client/balance.cpp)把四个力和力矩约束写成矩阵。前六列是推进器，后四列是舵面。令初始分配为 `u0`，新分配为 `u`。首行是六台推力的标量和，后三行是机体系滚转、俯仰和偏航力矩。若初始分配已有残差，换分配后仍须保留该残差。

```text
B (u - u0) = 0                    lo <= u <= hi
c[i] = min(up_measured[i], up_at_check_angle[i])
U(u) = sum(c[i] * u[i], i = 0..5)
horizontal_change = hypot(delta_along, delta_right)
```

1. [BalanceDirector.cpp](../engineering/control/BalanceDirector.cpp) 只在启用 `min_projected_support` 的正常控制中工作。若减少前倾已经能守住下限，保留原分配。否则取初次计算中支撑最好的允许角，逐站计算路径上的最小向上投影。
2. [MomentReserve.cpp](../engineering/control/MomentReserve.cpp) 先固定四片舵面。对可移动电机求约束秩，最多检查 240 个边界组合。用原四行重算载荷，另算分力上界。若数值退化或无法确认最优值，放弃这条候选。
3. [SurfaceReserve.cpp](../engineering/control/SurfaceReserve.cpp) 利用滚转舵差动、尾舵和差组合来补偿力矩。第六台的变化量等于前五台变化量之和的相反数。[五变量求解](../engineering/control/SurfacePolytope.cpp)从原可行点出发，最多换基 96 次。求解器从原始约束重算上界，返回的完整分配还要通过原始行程和力矩检查。
4. [SupportBalance.cpp](../engineering/control/SupportBalance.cpp) 只沿可行线段移动到刚好补足缺口的位置，留出极小数值余量。在实测倾角处重新计算水平分力变化。受管控制用 150 N 的研究门限。示例要达到 4,160 N，前向分力会减少 277.13 N，因此原门限下保留原指令。示例把独立函数的预算放宽至 350 N，才展示联动补偿。它没有修改飞控默认值。

在 [test_balance_release.cpp](../engineering/control/test_balance_release.cpp) 看 `f11_fly` 和三路接口。读 `FlightOutput::balance.method` 区分关闭、保留、仅电机、舵面联动。采用新分配时检查 `before_up_n`、`after_up_n`、`delta_along_n` 与 `delta_right_n`。原分配只作为本帧复核依据。更换分配之后仍须通过独立力矩复算、异步倾转下界、限幅、表决和发布检查。

这里的力矩等价只在当前动压、实测角和局部控制效能模型下成立。水平预算只复核两种候选，未穷尽所有满足水平限制的分配。求解次数有界不能证明满足 5 ms 最坏执行时间。

## 偏航指令已经跟上，为什么还要暂停交接

[固定输入示例](../engineering/control/client/moments.cpp)里，偏航力矩只差 −0.00062 N·m。若受到新的扰动，当前这组电机和舵面能再给多少纠偏力矩？

| 最低双向偏航余量 | 可再减小 | 可再增大 | 暂停前转 | 角速度积分受限轴 |
|---|---|---|---|---|
| 40 N·m | 53.14 N·m | 84.46 N·m | 否 | 无 |
| 60 N·m | 53.14 N·m | 84.46 N·m | 是 | 偏航 |

1. [控制效能矩阵](../runtime/src/Effectiveness.cpp)使用六个实测倾角、重心和动压。[余量检查](../runtime/src/MomentGuard.cpp)用上一帧已发指令、每帧行程和单站上限构造本帧可选范围。每站向上投影取实测角和拟发角中较小的一项。
2. [AxisReserve.cpp](../engineering/control/AxisReserve.cpp)依次求滚转、俯仰、偏航的两个方向。设当前分配为 `u`，增量为 `d`。约束为总推力增量为零、另外两个力矩增量为零、`u + d` 在行程内且其向上分力足够。求解时先消去一台电机和两个被保持的力矩行，再用[有界线性规划](../engineering/control/BoundedPolytope.hpp)求单方向极值。单次求解最多换基 96 次。
3. 每个端点都带有完整的六台电机和四个舵面位置。原矩阵复核可行性和上界差，再用力臂叉乘独立复核力矩变化。六个端点分别可达，不保证能同时调用三个轴的最大值。它们也不表示下一帧必然交付的力矩。气动与惯性模型、实际舵效、响应时间以及最坏执行时间仍需验证。
4. [角速度 PID](../engineering/control/rate.cpp)保留实测残差。若负向余量不足，积分只能增加或从正值退回零。双向均不足时，只允许在衰减后的原值与零之间变化。三通道用同一获选指令和本路几何重新计算这一限制。

可从[退化矩阵和解析解](../engineering/control/test_axis_reserve.cpp)、[控制权交接](../engineering/control/test_moment_transfer.cpp)和[表决与报告复核](../engineering/control/test_moment_vote.cpp)开始阅读。

## 三个轴能同时纠偏多少

偏航靠两片尾舵的差动，俯仰靠它们的共同偏转。把两项各自最大的舵角相加，可能会撞上同一片舵面的行程上限。可从[共享尾舵算例](../engineering/control/test_combined_moments.cpp)看起。单轴余量全部达标，最不利的联合方向却只能达到要求的三分之二。

[MomentRay.hpp](../engineering/control/MomentRay.hpp) 的 `moment_ray` 接收一组三轴力矩增量 `v`。在总推力不变、承载和行程都满足的条件下，它寻找最大的非负倍数 `t`，让同一套执行器产生 `t × v`。当 `t = 0` 时计算仍然可以有效完成。没有通过最优性或物理复核时，接口返回空值。

[CombinedMoments.cpp](../engineering/control/CombinedMoments.cpp) 对三轴门槛的八种正负组合逐一求解。以滚转、俯仰和偏航为第 0、1、2 位，置位表示正向。例如角点 5 为正滚转、负俯仰、正偏航。每个角点保留一套完整可行分配。取八个倍数中的最小值 `s`，得到全部方向都能覆盖的长方体。原因是冻结几何后的约束为线性约束，任何顶点的凸组合仍然可行。`mix_moments` 可在这个范围内插值，返回同时实现三轴增量的整套替代分配，并复核原始物理量。范围以外的特定方向可以另用 `moment_ray` 求解。

将 `plan.moment_floor.coupled` 设为 `1`，上述检查就进入受管控制链。若 `s < 1`，暂停交接并阻止角速度积分增长。若 `s ≥ 1`，每轴用于改变积分的额外预算为 `(s − 1) × 该轴门槛`。[IntegralBudget.cpp](../engineering/control/IntegralBudget.cpp) 先用转动惯量把退积分量换算为力矩，再用统一比例缩小各轴新增积分。退积分本身超出预算时，仍允许向零回退，`rate_budget.unwind_exceeded_mask` 标记超支轴，并停止其他增长。此时不能据此推断下一帧仍具备原来的余量。

这组计算只处理本帧可选指令。未在执行器上施加测试扰动。积分预算也不预测下一帧传感器、比例项或微分项的变化。

## 按需复核已有对照

只测试控制器请看[算法库指南](Flight-Control.zh-CN.md)。完整主机构建见 [CMake 指南](../runtime/CMAKE.md)。以下可选命令将结果写到源码树外的新目录。对照构建包括 `15-P`、`22-PID`、`24-P`、`24-PID`。不同布局的可执行文件与头文件不可混用。

```sh
python3 -B simulation/algorithms/compare.py --out ../ot-pairs --seeds 32
python3 -B simulation/algorithms/signals.py ../ot-pairs/build/24-PID/triplex_tilt
python3 -B simulation/algorithms/transition.py --build ../ot-pairs/build --out ../ot-transition --jobs 2
```

在本机打开 `../ot-pairs/control.html`，按 5 ms 查看八种基准幅度扰动下的两套控制器。[对照脚本](../simulation/algorithms/compare.py)另检查四种幅度。[信号复核](../simulation/algorithms/signals.py)区分分配力矩和模型响应。[倾转对照](../simulation/algorithms/transition.py)可选 `--full` 扩展网格，使用未开启 `--managed` 的参考任务。

### 导航结果

六种轨迹分别使用 32 个确定性种子。用输入指纹配对，每次 4,800 个样本。表中数值为各随机种子均方根误差的算术平均。4 秒 GNSS 中断只测试估计器，主机前端另设 3.5 秒有效性上限。

| 指标 | 15 维 | 22 维 | 24 维 |
|---|---:|---:|---:|
| 固定磁偏置下的姿态，° | 1.58210 | 0.73418 | 0.73418 |
| GNSS 中断期间位置，m | 0.02843 | 0.02960 | 0.02960 |
| 恢复后两秒位置，m | 0.02405 | 0.02388 | 0.02388 |
| 东风分量，直飞 / 转弯，m/s | — | — | 1.51554 / 0.19727 |

固定磁偏置姿态误差在 32/32 对中下降。GNSS 中断期间只有 15/32 对的位置误差改善。定航向下横风可观测性弱，静止时无法充分分离地磁场和固定磁偏置。合成误差未覆盖众多真实干扰。

### 悬停结果

[悬停对照](../engineering/control/benchmark.cpp)固定 24 维估计器和指令发布规则。八种输入、五种幅度组成 40 对，每项指标对各工况等权平均。另有一组未用于调参的[角速度输入序列](../engineering/control/test_rate.cpp)。这是工程回归，尚无独立飞行数据。

| 指标 | P | PID + 前馈 | PID 较小的组数 |
|---|---:|---:|---:|
| 绝对角误差峰值，° | 2.97425 | 2.89934 | 40/40 |
| 单站推力最大步长，N | 64.11960 | 53.01627 | 40/40 |
| 受扰时角误差绝对值积分，°·s | 2.95344 | 2.47011 | 31/40 |
| 第 20 至 22 秒角误差均方根，° | 0.00938 | 0.01205 | 7/40 |
| 模型力矩滞后峰值，N·m | 149.975 | 159.514 | 17/40 |

峰值步长改善的同时，平均末段残差和模型滞后有所增加。仅凭峰值下降不足以决定装机。以上数据无法证明实时余量、全包线性能、硬件独立性或适航符合性。
