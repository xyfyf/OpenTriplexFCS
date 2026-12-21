# 倾转过渡与固定翼控制

参见 [v0.14 飞行包线和单电机失效对照实验](Envelope.zh-CN.md)。下文的单故障表使用原始巡航输入，未启用新的推力分配偏好。
[English](Transition.md) · [编译飞控库](Flight-Control.zh-CN.md) · [单帧调用示例](../engineering/control/client/executive.cpp)

**按你要解决的问题找代码。** 本页门限是六倾转研究构型的假设，不能据此批准飞行、保证故障退出或认定通道独立。升级后应一起重编库和调用程序，机翼、选模和指令输出结构的大小有变化。

| 要解决的问题 | 先读这里 | 要看的变量 |
|---|---|---|
| 风和速度是否允许按计划转弯？ | [CruiseReview.cpp](../engineering/control/CruiseReview.cpp) | `restricted_legs`、`min_ground_mps`、`max_ground_mps` |
| 为什么拒绝选速或选航向？ | [FixedWingModes.cpp](../engineering/control/FixedWingModes.cpp) | `selected_axes`、`rejoining_axes`、`selection_flags` |
| 短舱还能不能继续前倾？ | [RotorSupport.cpp](../engineering/control/RotorSupport.cpp) | `combined_support_fraction`、`tilt_ceiling_rad` |
| 迎角或侧滑角是否正在接近边界？ | [FlowProtection.cpp](../engineering/control/FlowProtection.cpp) | `flow.limiting`、`flow.history.held`、`flow.bank_fraction` |
| 固定翼为何还没有完全接管？ | [conversion.cpp](../engineering/control/conversion.cpp) | `mode`、`protection_flags`、`energy_weight` |
| 爬升后还剩多少升力用来转弯？ | [WingLoad.cpp](../engineering/control/WingLoad.cpp) | `forecast_lift_ratio`、`climb_limit_mps2`、`lateral_limit_mps2` |
| 转弯为什么会改变推进需求？ | [energy.cpp](../engineering/control/energy.cpp) | `airspeed_feedforward_mps2`、`energy_rate_request_w_kg` |
| 这些需求最终怎样变成执行器指令？ | [tilt_law11.cpp](../runtime/src/tilt_law11.cpp) | `longitudinal` → `attitude` → `allocate` |

在 [FlightOutput](../engineering/control/FlightController.hpp) 和 `FlightOutput::wing` 中读取获选通道的诊断。它们描述本帧被接受的指令及估计量，实际执行情况需要独立反馈。

## 从两路回读到转弯指令

1. **这一帧能不能继续倾转？** 两条总线错相时，A 先更新并等待，B 在下一个周期补齐，B 的整套指令才有机会获选。看 `fresh_readback_mask` 和 `carried_readback_mask`。[回读和表决规则](Flight-Control.zh-CN.md)也适用于默认增益。
2. **转弯时谁负责产生力矩？** 在启动前设置 `plan.schedule_allocation = true`。默认关闭以便复现已有算例。[分配器](../runtime/src/tilt_alloc11.cpp)同时求六台推进器推力和四个舵角。机翼承载来自观测，短舱角由上游调度，二者都参与计算。动压从 400 增至 2000 Pa、最小实测倾角从 0.65 增至 1.46 rad、机翼承载从 35% 增至 85% 时，[舵面优先度](../runtime/src/Effectiveness.cpp)平滑上升，还受纵向、滚转和航向中最小控制权限制。等待回读、返转或气流受限时取消额外偏好。推力、舵角、单帧步长和力矩残差门限保持不变。`surface_priority` 是分配偏好，无法直接换算成舵面承担的力矩百分比。[双向偏航测试](../engineering/control/test_moment_transfer.cpp)在相同需求下检查尾舵差增大、推进器推力差减小。
3. **转弯中顺风增强怎么办？** 机翼接管后，[风趋势](../engineering/control/WindResponse.cpp)前看 0.75 秒，扣除空速计已经反映的损失。预报升力比从 1.18 降至 1.08 时，逐步提高空速下限，最多加 3 m/s。实测超速保护优先。没有有效的带时间戳风趋势时不增加预留。[55 m/s 算例](../engineering/control/test_wind_response.cpp)中，顺风以 4 m/s² 增长，`wing.wind_response.gust_reserve_mps` 为 3。总能量控制增加推进需求，协调转弯受剩余升力限制，爬升请求没有增加。[三路复核](../engineering/control/test_wind_release.cpp)会拒绝篡改后的预留值。

## 一台停机或一个短舱卡滞

正常航线仍拒绝这类故障。[RecoveryController](../engineering/control/RecoveryController.cpp)是独立研究接口，输出保留 `OT_FALLBACK` 和 `OT_NO_AUTHORITY`，不会送入正常发布器。调用方先独立确认故障和采样时间，传入上次公共指令和第一帧编号。随后每帧至少两路提供新回读、相同构型和相同单故障。控制器记录初始高度、地速和航迹，拒绝切换故障或重新加入失去的通道。失败不推进历史，禁止沿用旧输出。

| [固定巡航输入](../engineering/control/client/recovery.cpp)，2400 kg、60 m/s | 结果 |
|---|---|
| 1、2、4 或 5 号停机，编号从 0 开始 | 故障站推力归零，健康短舱保持角度，重新分配推力和舵角 |
| 外侧 0 或 3 号停机 | 单帧偏航力矩残差超过 50 N·m，拒绝候选 |
| 任一短舱偏离水平 0.02 rad 并卡滞 | 卡滞站保持实测角，其余每 5 ms 最多靠近 0.0015 rad |

每条支持通道都用获选指令重算推力和力矩残差，更新自己的 PID 积分。机翼承载按动压和坡度限幅，旋翼取测量与指令范围内较小的垂直支撑。合计不足机重 95% 时拒绝。[测试](../engineering/control/test_single_fault.cpp)对有解工况连续检查 16 帧，用上次指令作为下一帧回读。这个假设忽略执行器延迟，尚未证明长期稳定、自动改降或全包线单故障可控。

## 用一帧看懂为什么暂停减速

打开[五个固定输入算例](../engineering/control/client/transition.cpp)的第 5 段。给定机翼承载 95%、旋翼承载 5%，两者合计等于机重。再故意给出偏低的轴向空速 28 米/秒，检查飞控会不会继续相信这一份机翼承载。

[返转保护](../engineering/control/Reload.cpp)按 1.2 米/秒² 减速外推 1.5 秒，得到 26.2 米/秒。按该速度、密度和坡度估算机翼能保留的升力，并取它与实测翼载中较小的一项。为了达到 94% 的合计承载，旋翼至少要承担 69.0% 的机重，当前只有 5%。于是本帧置位 `OT_RELOAD_PROJECTED`。在按距离减速的算例中，减速度从 1.200 降到 1.198 米/秒²。实测沿向地速 35 米/秒对应约 562.92 米运动距离，剩余 400 米，短距计数加一。暂停会消耗剩余距离，不能据此认定能在终点前停住。

```mermaid
flowchart LR
  S["Six measured thrusts and angles"] --> M["Vertical projection"]
  A["Wing lift and axial speed"] --> P["Lift after slowing"]
  M --> G{"Rotor share sufficient?"}
  P --> G
  G -->|no| J["Ease braking at the jerk limit"]
  G -->|yes| B["Continue braking"]
  B --> V{"Speed and attitude settled?"}
  J --> R["Check remaining distance"]
  B --> R
  V -->|yes| Q["80 readbacks per lane"]
  Q --> C["Check current allocation and vote"]
  R --> D["Block planned descent if restricted"]
```

### 如何打开实测前转、按距离进近和航迹保护

```cpp
#include "FlightController.hpp"
#include "Departure.hpp"
#include "FinalApproach.hpp"
#include "CorridorProtection.hpp"
#include "VectorSupport.hpp"
using namespace opentriplex;
FlightPlan plan{.count = 2, .cruise_ground_speed_mps = 60.,
                .approach = example_approach, .launch = example_launch,
                .corridor = example_corridor,
                .min_projected_support = example_projected_support};
plan.waypoints[0].height_m = 12.;
plan.waypoints[1] = {.north_m = 4500., .height_m = 12.};
```

- [Departure.cpp](../engineering/control/Departure.cpp)把前向速度参考相对实测地速的超前量限制在示例给定的 4 米/秒附近。加速度和加加速度也受限，突然减速时可能暂时超出这个差值。高度损失、下沉、推力不足或短舱滞后会暂停继续前倾。恢复需要 40 次合格读回。剩余距离不足或严重偏离会中止出发。若还要在首点等待明确的出发指令，可另设 `plan.rotor.departure = HoverDeparture{.initial_height_m = 12.}`。
- 从位置保持进入前转时，沿航线向前偏 0.8 米会带来 −0.20 米/秒² 的回正指令。`OT_LAUNCH_CAPTURE` 将下一帧修正到 −0.197，退至零后才允许前向速度增加。主动返转和严重保护可以直接中止这个过程。此处限制的是参考值的变化，实际加加速度仍取决于机体响应。
- [VerticalPath.cpp](../engineering/control/VerticalPath.cpp)以沿航线距离 `s` 定义五次高度曲线。改变速度时，[选速重算](../engineering/control/PathRetiming.cpp)同时检查整段限制，并按 `h′v` 和 `h″v² + h′a` 更新爬升率和垂直加速度。查看 `vertical_path.max_speed_mps`。高度或垂速选模接管后，原曲线不再独立下发垂直指令。
- [EnergyProtection.cpp](../engineering/control/EnergyProtection.cpp)在推力受限、低于目标空速、功率不足且动能持续损失 30 帧后，降低正爬升上限，保留推进需求并抑制同方向积分。连续恢复 100 帧后才逐步放宽。查看 `wing.energy_guard`。
- [CorridorProtection.cpp](../engineering/control/CorridorProtection.cpp)在选择航向后仍按原始直线或圆弧检查两侧余量。[保护协商](../engineering/control/ProtectionVote.cpp)从完整候选指令中筛选同时满足支持通道的爬升上限、横向边界和转弯速度区间的方案。找不到一致方案或有两组互相矛盾的选择时拒绝发布。

### 返转、停止和允许下降是三个判断

1. 健康的主动返转可根据实测旋翼竖直分力和仍可用的机翼升力逐步交还控制权。保护退出时不能重新增加机翼权重。`reload`、`decelerate` 和最后交接帧都禁止继续前倾。六个短舱的最大实测角比上一条指令多 0.12 弧度以上，或极差超过 0.045 弧度时，触发退倾滞后保护。
2. 计划进近读 `approach`，按时钟或主动中止后的切线返转读 `tangent`。[切线减速](../engineering/control/TangentBrake.cpp)保留原停止点，暂停时按加加速度限制逐步消除加速度，恢复时从上次发布的参考继续。运动距离持续不足会置位限制。切线的主动备降始终置位 `diverted`，不能进入原计划下降。
3. 水平速度不大于 1.25 米/秒且速度参考与加速度均为零才进入位置保持。交回纯旋翼模式还要有垂直模式请求、最大实测倾角小于 0.05 弧度、爬升率绝对值不超过 0.5 米/秒、合格承载与零机翼权重。每个支持通道独立累计 80 次读回。重复读回不加分，分配残差超限会撤销本帧交接并清除计数。
4. 三路按完整指令表决。仅有一对相容观测时，先达标的一路可等一帧。若两路 100 Hz 总线交替更新，前一路只能沿用刚才已达标且仍合格的读回，另一路必须在本帧补齐自己的证据。两路都停更不能放行。见[固定输入反例](../engineering/control/test_reload.cpp)。实际下降还由独立的垂直程序检查位置、测距和新指令。

## 六台短舱转得不一样快，怎样限制前倾

[单帧示例](../engineering/control/client/vector.cpp)第 3 段给出一个极端算例。六台各出 1,000 N，三台向上，三台水平，初始向上分力为 3,000 N。若六台都到达目标角，向上分力是 4,200 N。若向上的三台已前倾、水平的三台还没动，向上分力只剩 2,100 N。要求至少 2,700 N 时，[倾角求解](../engineering/control/TiltReach.cpp)把公共目标从 0.7954 减到 0.4510 弧度。这组大角度仅用来说明几何关系。实际控制还限制每帧的运动量。

1. `min_projected_support` 默认值为 0，沿用原总推力控制。设为 0.90 至 1.00 后，正常模式按机重比例计算最低向上分力。故障后备律单独工作。[推力轴投影](../engineering/control/PropulsionAxes.cpp)用姿态、地面航迹切线和每台实测角求沿迹、向右和向上分力，保留负向上分力。
2. [总推力解算](../engineering/control/VectorCollective.cpp)对沿迹和向上需求加权拟合，再按上次指令、单站每帧 200 N 的变化量和供电上限修正。[单轴可达区间](../engineering/control/DirectionalAuthority.cpp)限制总量并给出六站分配偏好。随后由原有求解器把总推力和三轴力矩一起分给六台推进器及四个舵面。
3. [分配后复核](../engineering/control/VectorSupport.cpp)将每台从实测角到拟发角之间最小的向上分力相加。`OT_VECTOR_HELD` 表示削减前倾，`OT_VECTOR_SHORT` 表示仍有缺口。实测角下的分配不足时，`OT_VECTOR_SPLIT` 表示同总量还有更好的分法，`OT_VECTOR_TOTAL` 表示同总量的单轴上界也不够。各轴的极值不能证明力矩与升力可同时达到。
4. [接管检查](../engineering/control/test_vector_transfer.cpp)覆盖第 60 个合格样本。支撑不足或限角时，控制器可以从上次已提交状态重算一次。单纯限角会中断接管计数，持续分力不足会加入返转判据。可选力矩检查另有一次更严格的重算。每次都从同一份历史出发，积分器、航线和读回记录只推进一次。
5. [双路返转检查](../engineering/control/test_vector_release.cpp)让两路实测承载分居门限两侧。只有两路均已返转或已在纯旋翼模式定点定高、未发出新的交接许可、保护状态相容且整套指令符合双方约束时，才允许保留低侧告警并使用该路指令。不能用这项例外开始前转或放行下降。复核会检查投影、倾角上界和支持者资格。

以上下界假设姿态和已分配推力不变，各站在两个角度之间运动。电机响应、倾转超调、桨翼干扰及真实承载仍需独立证据。

## 升力够了，还能控制三个轴吗

在 [moments.cpp](../engineering/control/client/moments.cpp) 中，`plan.min_projected_support = .95`，`plan.moment_floor = {100., 100., 60.}`。三个门槛分别作用在滚转、俯仰、偏航的正负两个方向，单位 N·m。全零关闭。启用时三项都须在 0.01 到 100,000 之间，并开启矢量承载模型。数值范围只用于输入校验，示例门槛未经机型辨识。

- **前转。** 若任一方向余量不足，[控制律](../runtime/src/tilt_law11.cpp)从上次已提交状态撤回接管，禁止增加前倾及能量、滚转、航向权重。连续 20 帧能力不足触发返转。重算后即使余量恢复，`moment_hold` 仍记录本帧已经暂缓。
- **返转。** 继续允许后倾。若本帧没有足够操纵余量，清除旋翼接管计数，即便刚好收到了第 80 次合格读回。
- **多余度。** [投票检查](../runtime/src/MomentVote.cpp)把整套候选指令放回支持通道的实测几何中。单路无法改变其余两路一致的决定。正常表决失败后，只有物理指令相容、任务和其他保护均一致的通道才能协调暂缓。此时 `crossing_rule` 为 `F11_GATE_MOMENTS`。

读 `feedback.lane[i].moments` 时，`negative_mask` 和 `positive_mask` 的第 0、1、2 位分别指滚转、俯仰、偏航余量不足。低于支撑下限或无法验证最优解时，两组掩码均为 7。请用 `status` 区分这两种情况和真实的零余量。详见[力矩求解和积分反馈](Algorithms.zh-CN.md)。

若 `plan.moment_floor.coupled = 1`，还要检查 [八种三轴组合](../engineering/control/client/coupled.cpp)。`moments.box.short_corners` 指出哪些组合不够，`minimum_scale` 是全部组合都能维持的共同倍数。即使两个单轴掩码均为零，联合余量仍可能不足。`F11_MOMENT_BOX_UNVERIFIED` 表示单轴计算成功、联合解未通过验证。该状态下不授予联合控制余量。

## 固定翼怎样限制爬升

在 [climb.cpp](../engineering/control/client/climb.cpp) 里，质量 2,400 kg，真空速 60 m/s，计划空速加速度 0.05 m/s²，需要先为加速保留 7.2 kW。以下数值来自固定观测，假定上一帧每台电机指令为 740 N。

| 单台推力上限 | 最大剩余机械功率 | 估算对地爬升上限 | 1 m/s 请求经限制后 |
|---|---:|---:|---:|
| 940 N | 67.9 kW | 2.581 m/s | 1.000 m/s |
| 800 N | 18.0 kW | 0.458 m/s | 0.458 m/s |
| 730 N | −7.0 kW | −0.604 m/s | 0.000 m/s |

1. [AirPathPower.cpp](../engineering/control/AirPathPower.cpp) 从地速减去三维风速得到相对空气的运动方向。用实测姿态和各站倾角投影，再在单帧推力行程与最低承载条件下求上下限。轴向空速用于动压，沿空气速度方向的推进力乘真空速得到机械功率。电池端限功率仍由供电模块处理。
2. [PowerEnvelope.cpp](../engineering/control/PowerEnvelope.cpp) 假定当前坡度和浅航迹，以机翼承载机重估算阻力。从剩余功率扣除改变动能所需功率，除以机重，最后减去北东地坐标系中向下为正的风速。上限没有预留力矩，达到上限仍须分配和复核。
3. 启用六站投影、已取得固定翼模式、纵向控制权至少 90% 时，[ClimbPower.cpp](../engineering/control/ClimbPower.cpp) 限制正爬升。低升力、空气方向不可用或最低承载无解时，不给新增爬升额度。报告保留平飞功率缺口，控制器不会凭这个模型自动要求下降。实测或锁存超速有单独的恢复逻辑。目标空速过高并不会解除功率限制。
4. [能量控制](../engineering/control/energy.cpp)先应用功率上限，再检查实测能量趋势。到达上限时，正加速度前馈和继续增高的积分也要受限，旋翼分支不能在混合后重新加回这部分需求。[逐路复核](../runtime/src/ClimbReview.cpp)用各自的空速变化率和风向量确认同一条指令。两路即使当前爬升率相同，也可能因为正前馈而产生不同结果。

## 侧滑和转弯怎样分开

[SlipDamper.cpp](../engineering/control/SlipDamper.cpp) 从相对气流估算侧滑角，用俯仰和偏航陀螺分离带坡度俯仰产生的机体偏航分量。正常转弯从零建立到目标角速度的过程不重复加前馈。侧滑角、额外偏航角速度和慢积分共同修正机翼航向角速度，再交给原来的航向交接模块。

研究参数将额外修正限制在 ±0.025 rad/s，正常每帧最多变化 0.0005 rad/s。航向总角速度仍受 ±0.11 rad/s 限制。低动压、跳帧、固定航向或保护接管时撤回修正。重复读回不能新增积分。上次获选指令的偏航力矩残差超过 50 N·m 时，只阻止继续向饱和方向积累。直接用 `ot_wing_step` 的调用方需要明确提供同路陀螺并置位 `gyro_valid`。可对照[方向和边界测试](../engineering/control/test_slip_damper.cpp)。

## 不飞航线，先检查巡航段

`review_cruise` 按指定的巡航地速逐段检查编译后的航线。假设风和密度恒定，并给出轴向空速与水平空速之比的下界。可以直接调用，也可以在 `start` 前填写 `ExecutiveConfig::cruise`，此时未通过航前检查就不能启动。省略该配置时监督器返回 `NotRequested`，实时保护仍然生效。

```cpp
using namespace opentriplex;
FlightPlan route{.count = 2, .cruise_ground_speed_mps = 60.,
                 .final_orbit_radius_m = 3000., .entry = Entry::Cruise};
route.waypoints[0] = {.east_m = -3000., .height_m = 12.};
route.waypoints[1] = {.north_m = 4200., .east_m = -3000., .height_m = 12.};
const Aircraft aircraft{.mass_kg = 2400.};
const CruiseConditions air{.wind_mps = {.north = -7.},
                           .density_kg_m3 = 1.225, .axial_fraction = 1.};
const CruiseReview review = review_cruise(aircraft, route, air);
```

[固定输入示例](../engineering/control/test_cruise_review.cpp)把气动检查和估计器地图范围分开。直线段通过。盘旋到顺风侧时，满足升力余量所需的最低地速超过了转弯半径允许的最高地速。`restricted_legs == 2` 表示第 1 位为真，即第二段受限。这个圆还越过组合飞控计算机 ±5 公里的地图边界。使用外部估计值的独立控制器允许更大的北向范围。各项检查需要分别满足。

对每段圆弧，程序检查端点以及顺风分量和偏流需求在弧内的极值。只有末端盘旋才检查整圆。速度区间还考虑航线的五次爬升曲线和 77 米/秒的目标空速上限。该区间只对当前几何成立。改变巡航速度会移动加减速点，需要重新编译并检查。此检查不覆盖续航余量、地形、障碍物净空和旋翼承载航段。

## 风变了，地速指令怎么跟着变

打开 [wind_client](../engineering/control/client/wind.cpp) 就能读懂一次决策。计划地速 60 米/秒、授权调整 ±6 米/秒、逆风 20 米/秒，真空速上限 77 米/秒，则可行地速区间为 54 至 57 米/秒。目标选 57。首个 5 毫秒周期结束时，参考地速是 59.9999925 米/秒，加速度为 −0.003 米/秒²。参考值移动期间，能量控制和实测速度保护继续生效。

- [WindTriangle.cpp](../engineering/control/WindTriangle.cpp)把风投影到要求的地面航迹方向。水平对空速度为 `(地速 − 顺风分量, −横风分量)`，向上的对空速度为 `爬升率 + 向下风速`。同时求满足前向分量至少 5 米/秒、偏流角不超过 0.34 弧度、真空速和授权地速上下限的区间。风向量指向空气流动方向。求解器返回最接近计划的可行速度，或明确报告无解。
- 把 `FlightPlan::wind_speed_margin_mps` 设为大于 0 且不超过 12 的值，可授权固定翼接管后在等高航段自动调速。默认值为零。各通道独立计算最低空速。[WindDirector.cpp](../engineering/control/WindDirector.cpp)处理普通直线和末端盘旋，盘旋满足 `V²/R ≤ 1.25 米/秒²`。普通直线在下一门限前按授权最高速度预留至少 16 秒的回归距离。进入有限圆弧的预瞄范围时由下述算法接管。参考加速度和加加速度上限分别为 1.2 米/秒² 和 0.6 米/秒³。
- 对比 `FlightOutput::wind.goal_mps` 与 `target_ground_speed_mps`，目标值需要结合有效区间解读。授权范围内无解时，`OT_WIND_BLOCKED` 触发 `OT_WIND_LIMIT`，持续不利的观测计入固定翼连续 20 帧返转判断。中间速度或航迹仍可能越限，不能仅凭最终目标可行就解除保护。可直接看[几何算例](../engineering/control/test_wind_triangle.cpp)、[选模交接](../engineering/control/test_wind_director.cpp)和[三路表决](../engineering/control/test_pilot.cpp)。


## 顺风增强时，为什么空速尚够也会暂停交接

[固定输入示例](../engineering/control/client/changing_wind.cpp)让空速管一直读到 55 m/s。顺风每秒增加 4 m/s，维持当前地速和姿态时，0.75 秒后轴向空速预计只剩 52 m/s。升力比从 1.190 降至 1.064，低于研究门槛 1.08。控制器置位 `OT_LIFT_FORECAST`，撤销本轮接管计数，限制前倾和机翼权重增长。

| 读哪个量 | 控制器的处理 |
|---|---|
| `AirData::wind_time_us` | 使用风测量的实际采样时刻。传感器入口传入 `external_wind_mps` 和 `external_wind_time_us`。没有独立时刻时保留原稳态风计算。单次 IMU 推进不会产生新风观测。 |
| `wing.wind_response.trend` | [稳健拟合](../engineering/control/WindTrend.cpp)最多保留 9 个间隔至少 50 ms 的观测点。至少 5 点且跨度达到 300 ms 才能使用斜率中位数。超过 100 ms 的旧样本、超过 0.20 m/s 的拟合残差或超过 4 m/s² 的三维风速变化率都会撤销趋势修正。重复读数不增加证据。 |
| `forecast_rate_mps2` | [升力预报](../engineering/control/WingLoad.cpp)取零、滤波空速变化的轴向投影、风引起的轴向变化三者的最小值。同一损失只计一次。有利风不能预支动压。 |
| `correction_rad_s` | [航向运动学](../engineering/control/WindKinematics.cpp)用地面加速度减去风速变化率，再计算空速矢量方向的变化。修正限制为 ±0.015 rad/s，同向每帧最多增长 0.0003 rad/s，随后才进入侧滑抑制。选择固定航向、失去时效或保护接管时撤回。 |
| `feedback.lane[i].wind` | [复核](../runtime/src/WindVote.cpp)根据各路原始测量和历史重建该路的转向、爬升和坡度余量。参与表决的两路都必须支持获选的转向修正。 |

这些值描述沿当前航迹测到的变化，无法探测前方尚未穿过的风切变。三路共用一个风源时还可能同时偏差。以上时限和数值用于研究模型。

## 怎样决定入弯速度

[turn_client](../engineering/control/client/turn.cpp) 从北向东右转 90°，半径 3,600 米，计划地速 60 米/秒，授权调整 ±8 米/秒。运行示例时只需编译两个库和调用程序。下表每行都可以单独核对。

| 看哪个值 | 读哪个实现 | 本例怎么算 |
|---|---|---|
| `turn.goal_mps` | [TurnWind.cpp](../engineering/control/TurnWind.cpp) | 向西吹 20 米/秒，出口正逆风，77 米/秒的真空速上限将地速压到 57。换成北、东风速分量各 −14 米/秒，两个端点都能飞 60，但转到 45° 时上限为 57.201。 |
| `turn.reference_motion_m` | [SpeedChange.cpp](../engineering/control/SpeedChange.cpp) | 从 60 减到 57，用 2 秒增大制动、0.5 秒保持、2 秒释放。解析行程为 263.25 米。若进入时已经在加速，先算释放这部分加速度需要的余量。 |
| `turn.required_m` | [TurnSchedule.cpp](../engineering/control/TurnSchedule.cpp) | 同时检查已发布参考和实测沿程地速，取较大的需求。加上 0.5 秒响应、四个控制周期和 90 米滚转预瞄，预留 `60 × (4.5 + 0.5 + 0.020) + 90 = 391.20 m`。 |
| `turn.speed_mps` | [TurnDirector.cpp](../engineering/control/TurnDirector.cpp) | 切点还在 650 米外，首帧给出 59.9999925 米/秒。若切点处仍在手选速度或高度回归过程中，沿用上一帧速度、加速度和爬升率。横向回到原航线，滚转和偏航继续限速。 |

短直线连接的多个转弯共同求解一个地速区间。两个反向弯之间只有 50 米直线时，第一弯的滚转预瞄会延续到第二弯内 40 米。两侧曲率梯度可能叠加，此时按两倍单弯上界计算。见[连弯算例](../engineering/control/test_turn_schedule.cpp)。出弯还要留出恢复计划速度的距离，不能占用末端制动段。

当 `turn.flags` 非零时，读取 `FlightOutput::turn`。没有公共速度、入弯或出弯距离不足、加速度释放会超出授权速度范围，都会触发 `OT_WIND_LIMIT`。只有速度变化权限暂时丢失时，按加加速度限制退掉原加速度。保持或恢复控制权须继续满足机翼和分配保护。示例假定风在圆弧内均匀，速度轨迹、响应和滚转速率均未经实机辨识。

### 为什么横向距离也会不够

直线半宽 40 米，已向右偏 30 米，沿程速度 60 米/秒，仍向右漂 4 米/秒。若响应耗时 0.5 秒、横向能力为 1 米/秒²，只算等待和制动会刚好用完剩余的 10 米。[RollBudget.cpp](../engineering/control/RollBudget.cpp) 还考虑实测坡度角、相对气流投影和反向滚转。假定从水平以 0.30 弧度/秒建立左坡度，另需 0.339 秒，最终余量为 **−1.373 米**。看[双侧边界算例](../engineering/control/test_roll_budget.cpp)，可以比较初始向左和向右倾斜时的区别。这个局部估计将曲率、沿程速度和气流方向暂时视为常量。

## 顺着一帧看交接判据

1. **计算垂直承载。** 把六路实测推力向量分别投影到当地竖直向上方向，再加上独立输入的机翼承载比例。[旋翼检查](../engineering/control/test_rotor_support.cpp)分别改变俯仰、滚转、单台短舱滞后和上一帧推力。
2. **限制前倾。** 每个健康站下一帧至多可请求 `min(7000, previous + 200)` 牛顿。按各站共同倾角计算，在这个推力上界下还能承担剩余重量的最大前倾角。抬头时，即使短舱水平，推力也可能有向上的分量。实际可用推力还受供电、响应速度和力矩分配限制。当前倾角已超出上限时按允许速率往回收。
3. **判断承载不足。** 若上述推力上界下不存在能维持平飞的共同倾角，或总承载低于重量的 90% 且实际爬升率比指令低超过 0.5 米/秒，则置位 `OT_ROTOR_SHORTFALL`。前转加速或交接期间暂停继续前倾，连续 20 帧后请求返转。已进入固定翼的状态还有其他即时和持续退出条件。`reload` 期间指令不得继续前倾。
4. **查看空速趋势。** 假设迎角与侧滑角暂时不变，按滤波后的负空速变化率向前推算 0.75 秒。正变化率不会提前增加可用升力。当前余量仍满足 1.08、预测值会跌破时置位 `OT_LIFT_FORECAST`。丢帧会重置导数。这种外推不能预测阵风。
5. **分配升力。** 预测最大机翼升力除以质量，再除以 1.08，得到 `A`，单位为米/秒²。在实测坡度角 `φ` 下，向上加速度上限是 `clamp(A cos φ − g, 0, 2)`。先预留 `Z = g + max(0, a_up)`，剩余横向加速度受 `sqrt(max(0, A² − Z²))` 和制导上限共同约束。下降不能额外增加转弯余量。限幅后重新计算协调转弯偏航率。可对照[解析检查](../engineering/control/test_wing_load.cpp)。

## 为什么角度还没超限，倾转就暂停了

[FlowProtection.cpp](../engineering/control/FlowProtection.cpp) 用地速减去风速，转换到机体系后估计迎角 `α` 和侧滑角 `β`。轴向空速达到 25 米/秒时开始使用。每路先把输入变化率限制在 ±0.50 弧度/秒，再经过时间常数 75 毫秒的一阶滤波。对每个危险方向，取当前角度与 0.25 秒外推值中较不利的一端。丢帧会清空导数历史和恢复计数。

| 角度，单位为弧度 | 开始收缩余量 | 暂停前转 | 恢复区间 |
|---|---:|---:|---:|
| 最大 `α` | 0.185 | ≥ 0.218 | ≤ 0.175 |
| 最小 `α` | −0.090 | ≤ −0.120 | ≥ −0.080 |
| `β` 绝对值上界 | 0.145 | ≥ 0.220 | ≤ 0.130 |

例如 `α = 0.210` 弧度，滤波后的增加速度为 0.04 弧度/秒，预测上界就是 `0.220` 弧度。看 `output.wing.flow.limiting` 可知本帧触发了哪个方向，`history.held` 记录仍在锁存的方向。预警区内用 `bank_fraction` 缩减上面的横向余量，高迎角还会用 `climb_fraction` 缩减正爬升余量。高、低迎角分别压低俯仰上限、抬高俯仰下限，仍遵守俯仰变化率限制。旋翼承担的部分不计入机翼升力预算。

锁存后，直到三个量连续 50 帧都回到恢复区间，才允许恢复前转和增加机翼控制权。固定翼飞行中，本帧越限会计入连续 20 帧的返转判断。前转期间还要求最小倾角超过 0.50 弧度、实测机翼承载超过 28%。空速低于 25 米/秒时重置气流角估计，另有低速和升力检查。[固定读数测试](../engineering/control/test_flow_protection.cpp)与[三路表决](../engineering/control/test_pilot.cpp)覆盖上述逻辑。风或姿态发生共同偏差时，三路可能同时判断错误。这些门限没有经过失速试验验证。

## 固定翼怎样进弯和出弯

[TurnPreview.cpp](../engineering/control/TurnPreview.cpp)沿航线在实测进度前后对有符号曲率积分。升余弦函数给附近的航段更大权重，直线贡献为零，短弧只占窗口中相应的份额。完成首次进入后，末端盘旋按连续圆弧处理。制动或使用选定的移动切线时取消航线预瞄。计算无需推演未来机体状态。

窗口半宽 `h` 是计划速度乘 1.5 秒。在 60 米/秒、半径 3,000 米的转弯中，`h = 90 m`。单次进弯在切点处请求 0.6 米/秒² 的法向加速度，进入圆弧 90 米后为 1.2 米/秒²。`FlightOutput::wing` 中的 `path_curvature_per_m` 描述所在航段，`turn_curvature_per_m` 用于计划载荷、风补偿和转弯前馈。航点通过仍按实测几何位置判定。

[WingLoad.cpp](../engineering/control/WingLoad.cpp)在竖直需求不变的假设下求计划坡度角的导数。控制权、航迹偏差和当前限幅会减小或抑制 `roll_feedforward_rad_s`。[姿态控制器](../engineering/control/attitude.cpp)把目标滚转轴转换到实测机体系。[解析用例](../engineering/control/test_turn_preview.cpp)核对左右转弯、短弧和盘旋跨圈时的公式。实际飞行表现仍待验证。


## 从哪里开始减速返转

[FinalApproach.cpp](../engineering/control/FinalApproach.cpp)根据**沿最后一段直线的实测地速**和距终点的有符号距离决定何时开始减速。编译航线前显式启用。参数全部为零时沿用按时间减速的路径。末端盘旋没有计划停车点。

```cpp
#include "FlightController.hpp"
#include "FinalApproach.hpp"
using namespace opentriplex;
FlightPlan route{.count = 2, .cruise_ground_speed_mps = 60.,
                 .entry = Entry::Cruise, .approach = example_approach};
route.waypoints[0].height_m = 12.;
route.waypoints[1] = {.north_m = 4200., .height_m = 12.};
```

示例中，地速为 60 米/秒，减速度在 3 秒内增至 1.2 米/秒²，保持 47 秒，再用 3 秒退回零。[StoppingDistance.cpp](../engineering/control/StoppingDistance.cpp)对三段分别解析积分，低速时使用没有匀减速段的三角形曲线。运动距离 1,590 米，加上 0.5 秒响应预留的 30 米和悬停捕获的 1 米，**在终点前 1,621 米触发**。航前检查按 64 米/秒预留更长的末段直线。数值均为研究假设，不能用来证明真实飞行器的制动能力。

1. 看 `output.approach.gate_m` 获取触发距离。`margin_m` 为剩余距离减去含响应时间的估计减速距离。只有实测减速能缩短估计距离，计入的减速度不得超过指令值及能在停车前退出的上限。采样间隔偏离 5 毫秒就取消这项抵扣。
2. 每帧最多二分 18 次调整减速度。减速期间速度参考不再增加。参考归零且实测水平速度降到 1.25 米/秒及以下才进入 `OT_HOLD`。减速度刚退到零的那一帧，悬停位置环不能再使用一次加加速度余量。
3. 两路相容通道跨越减速门的时刻不同时，取较早的减速时刻，转悬停则等两路都达标。三路按多数判断。各通道保留自己的地速和控制历史。若选模尚未交回控制权，就沿最后接受的切线减速并置位 `diverted`。
4. 入口处剩余距离不足以完成减速、进入后地速超过预留上限、过快冲过终点或越过终点 3 米以上，都会锁存 `OT_APPROACH_RESTRICTED`，禁止原计划下降。已经下降时若丢失位置保持条件，则转入复飞。主动提前返转单独使用 `ot_brake`。可直接读[减速算例](../engineering/control/test_final_approach.cpp)、[三路表决](../engineering/control/test_pilot.cpp)和[垂直程序](../engineering/control/test_rotor_director.cpp)。


若只是动用了响应预留，`OT_APPROACH_RESERVE_USED` 会置位。若连不含响应时间的 `motion_m` 都放不下，入口立即限制，途中则按连续 20 帧短缺锁存。停稳后微小的位置误差交给悬停环处理。传感器重复读回、估计量共同偏差和未知的实际制动能力仍需单独评估。

## 侧风下加速，机头为什么要转

[航向参考](../engineering/control/YawReference.cpp)将旋翼偏流修正和固定翼迎风角按当前控制权混合。地速方向上的对空分量为 `u`，右侧横风为 `w`。在水平恒风近似下，转弯和变速共同产生 `(u·a横 + w·a纵) / (u² + w²)` 的航向变化率。地速 60 米/秒、向右横风 15 米/秒、纵向加速度 1.2 米/秒² 时，即使直飞也需要约 +0.00471 弧度/秒。低速区降低权重，分母下限取 225 平方米/秒²。

交接时，变化率还包含两支路航向差与控制权变化率的乘积。相邻发布帧从上一次获选的航向出发，按最短弧最多变化 0.00055 弧度。首帧直接初始化，丢帧期间不估算变化率。若显式收紧航向限制，禁止区优先于变化率限制。查看 `wing.yaw_rate_rad_s` 和[固定输入](../engineering/control/test_yaw_reference.cpp)。

## 转弯为什么会改变空速需求

风恒定时，单位质量动能的变化率等于空速向量和指令加速度的点积。下式各项单位为瓦/千克。`W_down` 向下为正，`climb` 和 `a_up` 向上为正。`a_turn` 来自有符号的计划曲率，短时修正航迹不会被当成持续转弯。

```text
d(V_air² / 2) / dt = (V_ground - W_along) * a_along
                    - W_cross * a_turn
                    + (climb + W_down) * a_up
```

[选模逻辑](../engineering/control/test_modes.cpp)同时检查目标值和本帧可达的航迹与速度。超出空速范围时，查看 `OT_SELECTION_LOW_AIRSPEED` 或 `OT_SELECTION_HIGH_AIRSPEED`。不合格的组合会释放全部选定轴，从上一次被接受的参考值开始回归。[发布检查](../runtime/src/publication11.cpp)再次核对升力分配、倾角与运动步长。它与控制器复用了一部分假设和代码，共同的建模错误可能通过两处检查。

**消除加速度还需要多少速度余量？** 地速 60 m/s、顺风 5.8 m/s 时，平飞真空速为 54.2 m/s。若正在以 0.6 m/s² 减速，加加速度上限为 0.6 m/s³，最快也需要 1 秒将加速度恢复到零。参考速度继续下降 0.3 m/s，真空速将降至 53.9 m/s。若下限为 54 m/s，哪怕新目标要求加速，[选模器](../engineering/control/FixedWingModes.cpp)也会报告 `OT_SELECTION_RELEASE_LIMIT` 和低空速原因，撤销组合选择，按变化率限制消除减速度。该告警不能消除已无法避免的越界。

计算使用 `Vg + a × |a| / (2J)`，在参考更新前后各查一次。检查固定当前风和航迹，在有高度剖面的航段按当前位置的坡度重算爬升率。它只估计局部参考变化。换票时，各通道延续获选参考，保留本路的走廊和航段锁存。[输出复核](../engineering/control/FlightController.cpp)用上一帧获选参考检查单周期速度和加速度变化。[换票用例](../engineering/control/test_pilot.cpp)覆盖两种相反的风估计。
