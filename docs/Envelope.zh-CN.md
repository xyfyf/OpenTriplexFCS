# v0.14 飞行包线与单电机失效

单帧检查之后的变化过程见 [v0.15 动态故障重构](DynamicRecovery.zh-CN.md)。

[English](Envelope.md) · [编译与安装](Flight-Control.zh-CN.md) · [倾转与固定翼](Transition.zh-CN.md)

**先看一个问题。** 如果 0 号外侧电机突然停机，其余五台电机和四个舵面能否在下一个 5 毫秒周期内补足推力和力矩？答案与故障前的推力分配和尾舵位置都有关。这个版本用相同输入比较两种分配方法，同时给正常飞行控制链增加可选的包线保护。

所有数字都来自六倾转研究模型。没有厂商的机型数据、实测结构限制或适航批准。仅用于主机软件研究，禁止用于飞行。

## 先跑一个对照实验

按[安装步骤](Flight-Control.zh-CN.md)构建库并配置客户端目录，将最后的目标换成 `envelope_client`。无需飞行模拟器。

```sh
cmake --build "$b/client" --target envelope_client
"$b/client/envelope_client"
```

Windows PowerShell 使用 `cmake --build $client --target envelope_client`，然后运行 `& "$client/envelope_client.exe"`。

[示例源码](../engineering/control/client/envelope.cpp)固定质量 2400 kg、地速 60 m/s、无风、水平短舱和 98% 机翼承载。初始每台 740 N。逐帧把上一条指令当作下一帧执行器回读，姿态和速度保持不变。第 301 次更新后，复制该帧指令，分别假设一个位置停机，每次重新启动降级控制器。表中数字是六种单独失效中能生成候选的数量。

| 固定输入 | 默认分配 | 启用巡航分配偏好 | 0 号停机的偏航残差绝对值 |
|---|---:|---:|---:|
| 俯仰 0.130 rad，尾舵初值 0.11000 rad | 0/6 | 0/6 | 497.4 → 12.1 N·m |
| 俯仰 0.134 rad，尾舵初值约 0.11573 rad | 4/6 | 6/6 | 528.1 → 1.9 N·m |

第一组为何仍然失败？固定姿态没有响应控制指令，尾舵走到约 0.18157 rad。即使偏航误差减小，俯仰力矩残差仍达约 963.7 N·m，超过 150 N·m 门限。第二组尾舵约 0.11876 rad，最差总推力残差约 145.6 N，离 150 N 门限很近。两组都不能用来推算真实飞行的成功概率。

输出中 `before` 是初始输入，`projected` 是保持原有舵角的静态推力分配，`after` 用控制器最终输出的推力与舵角重新计算。低六位依次代表 0 至 5 号电机，`0x36` 表示 1、2、4、5 号通过，`0x3f` 表示全部通过。`limits` 的低四位依次表示总推力、滚转、俯仰、偏航超限。其他拒绝原因还要看 `MotorLossSurvey::status`。

## 正常飞行时如何限制指令

```cpp
plan.envelope = opentriplex::example_envelope;
// 仅在离线筛选得到有效结果时，才考虑设置 plan.cruise_split = trim->split。
```

两个选项默认关闭。启用包线后，在每一路提供机体比力 `navigation.specific_force_mps2` 和与执行器回读同时采集的最高绕组温度 `hottest_winding_c`。从传感器接入时，温度由 `AirframeFeedback` 传入。库与客户端必须一起重新编译。

1. **启动检查。** [包线配置](../engineering/control/FlightEnvelope.hpp)有两组质量与重心界限。按质量线性插值，重心越界拒绝启动。
2. **每路测量。** [包线计算](../engineering/control/FlightEnvelope.cpp)用轴向空速乘以密度比的平方根，查五个速度点之间的允许倾转角和法向载荷范围。该速度只反映机身前向动压。机体坐标向下为正，法向载荷用 `-specific_force.down / g` 计算。示例表不代表完整结构 V-n 图。
3. **取共同范围。** [主控制器](../engineering/control/FlightController.cpp)对通过时间和空速数据检查的通道取交集，包括仍处于观察期的相容通道。任何一条已纳入的通道越过硬限，整帧拒绝。单路错误读数可能造成误拒绝，三路共同偏差也可能漏检。
4. **约束控制律。** 载荷距边界不超过 0.10 g 或绕组达到 90 °C 时，暂停增加前倾角、机翼控制权和角速度增益调度权重。机翼承担控制时，正爬升加速度和转弯共用一个法向载荷预算，警告期间上限收紧至 1 g。各路需分别取得三次新的正常回读才能解除等待。温度达到 110 °C、输入缺失或没有共同范围时拒绝。功率限制仍由外部供电预算给出，温度门限不包含电池或电机热模型。
5. **输出复核。** 各路独立求解并表决完整指令。检查倾角上下限、单帧可用推力和载荷预算，拒绝时保留上一帧历史。[飞控计算机](../engineering/navigation/FlightComputer.cpp)还会在提交前用更新前的状态复算。收到 `EnvelopeRejected` 后读 `Decision::envelope`，不得发送旧输出。接口没有提供越界后的自动改降策略。

## 如何筛选故障前的推力分配

[离线搜索](../engineering/control/MotorLossSurvey.cpp)在水平短舱下，按每侧外、中、内三个位置搜索对称推力分配，保持总推力及三轴力矩。每个候选都逐一检查六个停机位置，要求所有原参与通道支持同一条指令。筛选通过后，按最差归一化残差选取结果。示例得到每侧 20%、37%、43%。这组比例仅适用于示例输入，搜索不在 200 Hz 控制循环内运行。

正常分配器只把该比例用作巡航偏好，实际推力还要满足功率、舵角、步长和力矩约束。静态候选可能无法到达，必须对当前指令重新评估。[单故障控制器](../engineering/control/RecoveryController.cpp)仍独立于正常发布链，保留原有拒绝门限。调查不覆盖持续飞行、气动耦合、执行器延迟、故障检测延时、多个故障或安全着陆。

测试入口：[包线边界与回滚](../engineering/control/test_flight_envelope.cpp) · [六个停机位置与卡滞](../engineering/control/test_single_fault.cpp) · [传感器到软件发布](../engineering/navigation/test_executive.cpp)
