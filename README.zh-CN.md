<h1 align="center"><img src="docs/assets/opentriplex.svg" width="100%" alt="OpenTriplexFCS"></h1>

<p align="center">
  <a href="README.md">English</a> · <b>简体中文</b> ｜
  <a href="docs/Flight-Control.zh-CN.md#两帧看懂三余度">快速开始</a> ·
  <a href="simulation/distributed/README.zh-CN.md">仿真场景</a> ·
  <a href="docs/v012/Flow.zh-CN.svg">控制逻辑图</a> ·
  <a href="docs/Envelope.zh-CN.md">飞行包线与单电机失效</a> ·
  <a href="docs/DynamicRecovery.zh-CN.md">动态故障重构</a> ·
  <a href="hardware/README.zh-CN.md">硬件设计</a> ·
  <a href="docs/v012/Results.zh-CN.md">验证结果</a> ·
  <a href="CONTRIBUTING.md">参与共建</a>
</p>

**OpenTriplexFCS 是面向载人电动垂直起降航空器（eVTOL）的开源三余度飞控研究平台。** 我们希望把飞控计算机的软硬件设计、飞行仿真和适航验证方法放在同一个项目里，让开发者能从传感器读数出发，逐步追踪控制指令的生成和飞机的运动响应。

每个通道独立估计运动状态，计算一整套控制指令。一路异常时，另外两路仍有可能给出相容的指令。若高度基准同时出现相同偏差，三票一致也可能全错。项目保留了这两类失效的研究案例。

> **仅供研究和软件开发。** 项目未取得适航、装机或载人飞行批准。示例使用固定输入，不驱动实物执行器。

**哪些电机停转后还能垂直降落？** [看 v0.18 的 2400 公斤对照试验](simulation/recovery/Assisted.zh-CN.md)。在六个倾转站之外，模型增加了一对中央升力旋翼。逐一失去一台主电机，六种情况都能配平。双主电机失效时，15 种组合里有 6 种能配平。也可以对照[原六倾转构型](simulation/recovery/Terminal.zh-CN.md)、[故障识别与备降](simulation/recovery/README.zh-CN.md)和[前 100 毫秒的俯仰控制](docs/DynamicRecovery.zh-CN.md)。应急指令只用于仿真。

## 先读一帧飞控代码

飞控实现统一使用 C++20 和 `.cpp`。`.h` 保留可从 C 调用的接口，`.hpp` 提供 C++ 类型和算法接口。下列四个示例都输出六路推力、六个倾转角和四个舵面偏角。

| 已有数据 | 可运行示例 | 决策入口 |
|---|---|---|
| 三路导航估计、空速和执行器读回 | [单帧调用](engineering/control/client/main.cpp) | [FlightController](engineering/control/FlightController.cpp) |
| 标定后的惯性、气压、磁场和 GNSS 测量，加独立读回 | [从测量到指令](engineering/control/client/computer.cpp) | [FlightComputer](engineering/navigation/FlightComputer.cpp) |
| 上述测量、外部许可和四个供电区的可用功率 | [检查后发布](engineering/control/client/executive.cpp) | [FlightExecutive](engineering/navigation/FlightExecutive.cpp) |
| 分区供电受限，某台电机只能提供较小的推力 | [重新分配推力](engineering/control/client/power.cpp) | [功率分配](engineering/control/PowerAllocation.cpp) |

第一次跑项目，先跟着[两帧换票教程](docs/Flight-Control.zh-CN.md#两帧看懂三余度)编译和运行一个例子。看获选通道怎样切换，再改一个参数，对照预期输出。[顺风示例](engineering/control/client/changing_wind.cpp)演示相同空速下，持续增强的顺风怎样暂缓固定翼接管。

想继续追踪指令的去向，可以读[双路收发示例](engineering/control/client/link.cpp)。它将同一条已发布指令送入 A、B 两条内存路径，收集三路独立给定的读回，再交给下一帧检查。

按[飞控逻辑图和使用边界](docs/Flight-Control.zh-CN.md)顺着三路估计读到[倾转交接](engineering/control/conversion.cpp)、[固定翼飞行模式](engineering/control/FixedWingModes.cpp)和[三路表决](runtime/src/pilot11.cpp)。[构建指南](runtime/CMAKE.md)包含 Windows 和 Linux 步骤。下面的命令只编译两个库并检查固定输入。

```sh
git clone https://github.com/xyfyf/OpenTriplexFCS.git
cd OpenTriplexFCS
b=../triplex-flight
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_FLIGHT_ONLY=ON
cmake --build "$b" --parallel 4
ctest --test-dir "$b" -L controller --output-on-failure
```

**想先读控制律，可以打开[五个固定输入算例](engineering/control/client/transition.cpp)。** 例如机翼和旋翼的实测承载合计刚好等于机重，为什么飞控还会暂停减速？[倾转和固定翼指南](docs/Transition.zh-CN.md)从这一帧讲到前转、带风转弯、保速和返转悬停。

**转弯前要提前多远减速？** [入弯示例](engineering/control/client/turn.cpp)给出一条从北转向东的航线。地速从 60 降到 57 米/秒需要 263.25 米。计入响应、控制周期和滚转预瞄，飞控会预留 391.20 米。改两个风速分量，就能看到为什么只查入口和出口会漏掉弯道中间的超速。

**六台短舱转得不一样快，会少多少升力？** [推力分配示例](engineering/control/client/vector.cpp)先调用三通道控制器，再用一个极端角度算例说明，起点和终点的向上分力分别达到 3,000 和 4,200 N，中途仍可能降到 2,100 N。可以在这里读懂前倾限角的依据。

**三路投出一套指令后，另外两路怎样更新 PID？** [单帧反馈示例](engineering/control/client/feedback.cpp)可以看到三个不同的滚转力矩残差。只有获选指令会送往输出，各路仍保留自己的测量和积分历史。[爬升示例](engineering/control/client/climb.cpp)则展示电机降额怎样影响固定翼爬升请求。

**总推力够了，偏航还能纠正多少？** [单轴示例](engineering/control/client/moments.cpp)中，偏航力矩还能减小 53.14 N·m，或增大 84.46 N·m。[三轴联合示例](engineering/control/client/coupled.cpp)进一步说明，滚转、俯仰、偏航单独达标时，同时操纵三个轴仍可能超出电机或舵面行程。

## 按需运行机体仿真

当前的主模型有六组可倾转推进器、机翼和四个舵面。运行一次标称任务，可以看到飞行器从悬停爬升，逐步把升力交给机翼，进入巡航，再回转、下降并保持低空悬停。仿真到此结束，尚未模拟接地。

- **想对比飞控算法**　查看[导航、PID 和输出实验](docs/Algorithms.zh-CN.md)。当前主机构建为每个通道运行独立的 24 维误差状态滤波器和角速度 PID。已发布的 v0.12 轨迹保留原来的 15 维配置。
- **想先看结果**　阅读[42 个台架仿真工况](docs/v012/Results.zh-CN.md)和[倾转、共因失效研究记录](docs/v011/Review.zh-CN.md)。
- **想组合故障**　用[公开场景入口](simulation/README.zh-CN.md)在 JSON 中声明事件和预期，运行后保存逐帧轨迹。
- **想研究时序**　打开[截止与恢复实验](simulation/distributed/Timing.zh-CN.md)。第 203 帧，即使存在共同高度偏差，接收端也可能恢复投票。
- **想研究共同漂移**　从[高度与垂速实验](simulation/distributed/Height.zh-CN.md)的第 282 帧开始。长窗口发现了异常，两组飞机仍沿同一轨迹运动。
- **想研究失效后的运动**　比较[拒绝指令后的 9 条轨迹](simulation/continuation/README.zh-CN.md)和[13 个失站时刻的前馈对照](simulation/sensitivity/README.zh-CN.md)。这些对照都无法维持高度。可用[剩余推力与三轴控制储备分析](simulation/authority/README.zh-CN.md)检查哪些条件下已无法悬停。
- **想比较失站后的控制策略**　打开[失站下降对照](simulation/descent/README.zh-CN.md)，查看仅隔离故障站为何会加快穿越参考面时的下降速度，以及接收端换源怎样影响推力步长。可逐项[复核不利结果](assurance/simulation/Descent.zh-CN.md)。
- **使用 Windows**　按 [PowerShell 构建指南](runtime/CMAKE.md)编译，或构建[倾转离线实验室](tools/winlab11/README.zh-CN.md)。
- **使用 Linux**　安装 Git、GCC、G++、CMake 3.20+、Ninja 和 Python 3.10+。无需飞控板或商业系统开发包。

```sh
b=../triplex-build
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=g++
cmake --build "$b" --parallel 4
"$b/triplex_tilt" nominal --summary
"$b/triplex_tilt" nominal --stride 10 > "$b/nominal.csv"
"$b/triplex_bench" spi --details --frames 225 > "$b/spi.csv"
```

标称任务持续 138 秒。打开 `nominal.csv` 可以逐段对照空速（`pitot_mps`）、平均倾角（`tilt_deg`）和通道投票（`votes`）。再试一次 `"$b/triplex_tilt" loss0 --onset 5 --summary`，让 0 号推进站在第 5 秒失效。预期返回 `STOP / NO_EXIT` 和退出码 `3`，表示模型在当前条件下找不到可行的退出方案。[查看原因和复现步骤](docs/v011/Reproduce.zh-CN.md)

## 飞控是怎样工作的

`triplex_tilt` 和 `triplex_bench` 共用飞机模型、三路导航和控制算法。后者增加了许可时窗、双链路传输和十个接收端的表决，便于追踪不同位置的故障。[逐帧阅读代码](runtime/CMAKE.md) · [飞控计算机架构](docs/references/Architecture.zh-CN.md)

| 子系统 | 从哪里读起 |
|---|---|
| 感知与导航 | [七类设备驱动](engineering/sensors/drivers)覆盖惯性、静压、空速管、磁场、卫星导航、温湿度和测距。[24 维误差状态滤波器](engineering/navigation/eskf.cpp)估计运动、地形和水平风。[大气数据检查](engineering/control/AirDataMonitor.cpp)在控制计算前比对三路完整观测。 |
| 余度管理 | [三通道任务循环](runtime/src/mission11.cpp)每 5 毫秒更新一次，比较候选指令、隔离异常并检查重入条件。[独立的悬停试验](runtime/README.md)还提供双备份研究路径。 |
| 控制与飞机模型 | [姿态控制](runtime/src/tilt_law11.cpp)、[角速度 PID](engineering/control/rate.cpp)和[控制分配](runtime/src/tilt_alloc11.cpp)计算推力、倾转角与舵偏指令。[六自由度模型](runtime/src/tilt_plant11.cpp)计算下一时刻的运动，反馈给传感器。 |
| 计算机与实时软件 | [计算机架构](docs/references/Architecture.zh-CN.md)讨论电源、时钟、通信和监控独立性。[VxWorks 653 与 INTEGRITY-178 接入](runtime/avionics/README.zh-CN.md)用两套主机替身测试分区接口，尚未运行商业内核。 |
| 台架硬件 | [四张 KiCad 原理图、传感器转接板与器件表](hardware/README.zh-CN.md)配有[监控逻辑](hardware/logic/guard12.v)和[对应的 C++ 模型](hardware/logic/guard12.cpp)。实板电气性能和通道独立性仍需验证。 |
| 虚拟处理器 | 在 Cortex-R5 大端指令仿真中检查[启动、定时器与看门狗](simulation/peripheral/README.zh-CN.md)，再观察[合成中断与 DMA 竞态](simulation/peripheral/IRQ.zh-CN.md)如何让样本在发布前过期。执行接收端 C++ 代码，独立复查投票、换源与推力请求。 |
| 安全分析 | [危险与场景对照](assurance/simulation/README.zh-CN.md)把 7 个危险假设与需求、反例和开放关口联系起来。预期的失效得到复现时，回归检查可以通过。 |
| 系统安全与验证 | [共同原因失效研究](docs/v011/Review.zh-CN.md)、[需求追溯](runtime/TRACE.md)和[半实物试验计划](assurance/Bench.zh-CN.md)把故障假设、测试结果和待验证事项联系起来。 |

## 构型与适航研究

基准构型参考 [Joby JAS4-1 公开审定资料](https://www.govinfo.gov/content/pkg/FR-2024-03-08/pdf/2024-04690.pdf)。几何、气动、推进参数、控制律及故障数据均为本项目研究假设。其他构型需要重新建模并验证控制余度。TMS570LC4357 与 NXP QorIQ P3041 均为待评估的处理器。[查看硬件与软件验证缺口](docs/v012/Assurance.zh-CN.md)。

[中美欧适航依据](assurance/Basis.zh-CN.md) · [商业飞控硬件调查](docs/references/Commercial-FCC.zh-CN.md) · [芯片与算法对照](docs/references/Regional-Review.zh-CN.md) · [验证缺口](assurance/gates.zh-CN.csv) · [自动测试](https://github.com/xyfyf/OpenTriplexFCS/actions/workflows/verify.yml)

## 一起建设开源载人飞控生态

欢迎中国、美国及世界各地的开发者、试验工程师、飞行员和适航专业人员用中文或英文参与。第一次贡献可以是一个可复现的反例、一项传感器边界测试，或对一条安全需求的独立审阅。请只提交有权公开的材料。

研究团队可以贡献独立的动力学或传感器误差模型。企业团队可以核查接口假设，提交不含专有资料的最小复现。优先问题和验收方法见[开源路线](docs/references/Simulation-Ecosystem.zh-CN.md)。

[提交问题](https://github.com/xyfyf/OpenTriplexFCS/issues) · [贡献指南](CONTRIBUTING.md) · [提交代码](https://github.com/xyfyf/OpenTriplexFCS/pulls) · [私密报告](SECURITY.md)

本项目原创代码和文档按 [GPL-3.0-or-later](LICENSE) 发布，不提供担保。允许按许可商业使用，分发受许可覆盖的作品须履行相应义务。第三方权利见[许可与来源](NOTICE.md)。
