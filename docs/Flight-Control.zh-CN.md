# 飞控算法库与固定翼制导
[English](Flight-Control.md) · [首页](../README.zh-CN.md) · [状态估计与角速度控制](Algorithms.zh-CN.md)

**从控制器开始。** [C++20 调用示例](../engineering/control/client/main.cpp)传入三组估计值和一条航线。调用成功后得到整套指令，包含六路推力、六个短舱角和四个舵面偏角。独立库无需机体仿真器或 RTOS。参数与限制只描述一种假设的六倾转构型，尚无飞行批准或安全退出保证。

## 两帧看懂三余度

先跑 [`attitude_client`](../engineering/control/client/attitude.cpp)。它送入两帧固定观测。第一帧正常选出一条通道。第二帧前，示例把上一帧获选通道标为不可用，剩余两路继续表决。只需编译两个库和这一个客户端。

```sh
b="$PWD/../ot-controller"
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_FLIGHT_ONLY=ON
cmake --build "$b" --parallel 4 --target opentriplex_flight opentriplex_computer
cmake --install "$b" --prefix "$b/pkg" --component Flight
cmake -S engineering/control/client -B "$b/client" -G Ninja -DCMAKE_PREFIX_PATH="$b/pkg"
cmake --build "$b/client" --target attitude_client
"$b/client/attitude_client"
```

Windows 上在仓库根目录运行以下命令。需要把 CMake、Ninja 和 Zig 加入 PATH。

```powershell
$zig = (Get-Command zig.exe).Source
$src = (Get-Location).Path
$b = (New-Item -ItemType Directory -Force -Path ../ot-controller-zig).FullName
$client = (New-Item -ItemType Directory -Force -Path "$b/client").FullName
cmake -E chdir $b cmake -S $src -B $b -G Ninja "-DOPENTRIPLEX_ZIG:FILEPATH=$zig" -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_FLIGHT_ONLY=ON
cmake --build $b --parallel 4 --target opentriplex_flight opentriplex_computer
cmake --install $b --prefix "$b/pkg" --component Flight
cmake -E chdir $client cmake -S "$src/engineering/control/client" -B $client -G Ninja "-DOPENTRIPLEX_ZIG:FILEPATH=$zig" "-DCMAKE_PREFIX_PATH=$b/pkg"
cmake --build $client --target attitude_client
& "$client/attitude_client.exe"
```

预期输出如下。

```text
frame 0, lane 0, roll 0.031985, pitch 0.130012 rad, rates -0.0060 / +0.0050 rad/s
frame 1, lane 1, roll 0.031940, pitch 0.130050 rad, rates -0.0120 / +0.0100 rad/s
```

先看 `lane` 从 0 变成 1。再看滚转参考角速度从 −0.0060 继续到 −0.0120 rad/s。示例会比较新通道轨迹的起点与上一帧发布的滚转、俯仰角及其变化率，一项不同就以退出码 3 结束。屏幕上这些数是**控制器发布的参考值**，两帧输入中的机体姿态由示例预先给定。

试着只把示例里的 `roll_accel_rad_s2` 从 `1.2` 改成 `0.6`，重新编译和运行客户端。预期滚转参考角速度变为 −0.0030、−0.0060 rad/s，依然发生换票，俯仰参考角速度不变。每帧为 5 毫秒，所以滚转参考角速度每帧最多变化 `0.6 × 0.005 = 0.003 rad/s`。[参考整形实现](../engineering/control/AttitudeProfile.cpp)

顺着两处代码往下看即可。示例调用 [`FlightController::update`](../engineering/control/FlightController.cpp) 送入三路观测。最终由 [`Cycle::vote`](../runtime/src/PilotVote.cpp) 选择一套完整指令。继续读之前，可以用 `ctest --test-dir "$b/client" -R '^installed_attitude$' --output-on-failure` 检查换票示例。

## 五行看懂固定翼接管

按上一节装好库后，编译 [handover_client](../engineering/control/client/handover.cpp)。它从巡航配平开始，给控制器输入固定观测，只打印交接和换票的五帧。Windows 用 `cmake --build $client --target handover_client` 和 `& "$client/handover_client.exe"`。

```sh
cmake --build "$b/client" --target handover_client
"$b/client/handover_client"
```

```text
 59  votes=7 fresh=7 lane=0 transfer energy=0.22125 accel=+0.0000
 60  votes=7 fresh=1 lane=0 transfer energy=0.22125 accel=+0.0000
 61  votes=7 fresh=6 lane=1 wing     energy=0.22500 accel=+0.0000
401  votes=7 fresh=7 lane=1 wing     energy=1.00000 accel=-0.0030
402  votes=5 fresh=5 lane=0 wing     energy=1.00000 accel=+0.0000
```

* `votes` 表示参与最终表决的通道，`fresh` 是其中更新了执行器回读的通道。0、1、2 号通道各占 1、2、4。第 60 帧三路均可投票，只有 0 号更新。第 61 帧 1、2 号更新，控制模式进入 `wing`。此时纵向控制权 `energy` 只有 22.5%，其余部分仍由旋翼控制律承担。
* 第 401 帧选择 60 m/s 真空速。1、2 号估算出轻微逆风，0 号估算出轻微顺风。第 402 帧撤掉 1 号，0 号从上一帧发布的加速度开始调整。每帧 5 ms，加加速度上限 0.6 m/s³，所以参考加速度 `accel` 最多改变 0.003 m/s²。

## 仅编译控制器

需要 CMake 3.20+、Ninja、C++20 编译器。在仓库根目录构建库，直接输入固定传感器样本运行单元测试，再从第二个工程使用已安装的头文件和静态库。

```sh
b="$PWD/../ot-controller"
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_FLIGHT_ONLY=ON
cmake --build "$b" --parallel 4
ctest --test-dir "$b" -L controller --output-on-failure
cmake --install "$b" --prefix "$b/pkg" --component Flight
cmake -S engineering/control/client -B "$b/client" -G Ninja -DCMAKE_PREFIX_PATH="$b/pkg"
cmake --build "$b/client"
ctest --test-dir "$b/client" --output-on-failure
"$b/client/flight_client"
"$b/client/wind_client"
"$b/client/transition_client"
"$b/client/turn_client"
"$b/client/vector_client"
"$b/client/balance_client"
"$b/client/feedback_client"
"$b/client/climb_client"
"$b/client/moments_client"
"$b/client/coupled_client"
"$b/client/changing_wind_client"
"$b/client/attitude_client"
"$b/client/computer_client"
"$b/client/executive_client"
"$b/client/link_client"
"$b/client/inertial_client"
"$b/client/power_client"
```

```cmake
find_package(OpenTriplex CONFIG REQUIRED)
target_link_libraries(flight_client PRIVATE OpenTriplex::Flight)
target_link_libraries(wind_client PRIVATE OpenTriplex::Flight)
target_link_libraries(transition_client PRIVATE OpenTriplex::Flight)
target_link_libraries(turn_client PRIVATE OpenTriplex::Flight)
target_link_libraries(vector_client PRIVATE OpenTriplex::Flight)
target_link_libraries(balance_client PRIVATE OpenTriplex::Flight)
target_link_libraries(feedback_client PRIVATE OpenTriplex::Flight)
target_link_libraries(climb_client PRIVATE OpenTriplex::Flight)
target_link_libraries(moments_client PRIVATE OpenTriplex::Flight)
target_link_libraries(coupled_client PRIVATE OpenTriplex::Flight)
target_link_libraries(changing_wind_client PRIVATE OpenTriplex::Flight)
target_link_libraries(attitude_client PRIVATE OpenTriplex::Flight)
target_link_libraries(computer_client PRIVATE OpenTriplex::Computer)
target_link_libraries(executive_client PRIVATE OpenTriplex::Computer)
target_link_libraries(link_client PRIVATE OpenTriplex::Computer)
target_link_libraries(inertial_client PRIVATE OpenTriplex::Computer)
target_link_libraries(power_client PRIVATE OpenTriplex::Computer)
```

该目标导出 `OT_RATE_PID=1` 布局并链接数学库。所有编译单元必须使用同一 ABI。禁止直接序列化结构体填充字节或混用历史头文件。Windows 上两次配置均可加上 [Zig 构建选项](../runtime/CMAKE.md)。

## 一帧输入怎样变成指令

### 第一步，筛选本帧有效的测量

```mermaid
flowchart TD
    L["惯性和辅助传感器"] --> F["标定和可选振动滤波"]
    F --> N["每路独立运行误差状态卡尔曼滤波"]
    N --> E["三路导航估计"]
    P["空速管和静压"] --> A["空速与受力一致性检查"]
    E --> A
    W["外部风速及采样时刻"] --> A
    C["双路配对的执行器读回"] --> A
    A --> G["本帧可参与计算的通道"]
```

### 第二步，每路独立生成控制需求

```mermaid
flowchart TD
    G["本帧可用通道"] --> T["航段进度和飞行指引"]
    T --> H["旋翼和机翼交接"]
    W["各通道独立估计风速变化"] --> H
    H --> E["功率、爬升和俯仰配平"]
    H --> B["坡度限制和航迹保护"]
    B --> Y["协调转弯和侧滑抑制"]
    W --> Y
    E --> S["可选的滚转和俯仰指令整形"]
    B --> S
    R["上一帧获选的姿态参考"] --> S
    S --> Q["四元数姿态误差和三轴前馈"]
    Y --> Q
    Q --> PID["机体角速度 PID"]
    PID --> D["总推力和三轴力矩"]
```

### 第三步，检查执行能力并选出整套指令

```mermaid
flowchart TD
    D["总推力和三轴力矩"] --> A["分配六台电机和四个舵面"]
    P["分区供电和电机上限"] --> A
    R["上一帧获选指令"] --> A
    A --> T["重分配支撑力并检查各短舱倾转路径"]
    T --> M["核对单轴和三轴联合力矩余量"]
    M -->|"余量不足时从原状态重算"| H["限制交接"]
    H --> D
    M --> V["对各通道整套指令表决"]
    V --> I["按获选指令重算各路残差和积分"]
    I --> U["复核风场、姿态和执行器约束"]
    U -->|"直接接口"| O["输出指令"]
    U -->|"监督接口"| K["时序、许可和功率检查"]
    K -->|"通过"| O
    K -->|"拒绝"| X["不发布新指令"]
    O --> RX["可选双路传输"]
    RX --> J["下一帧独立实测反馈"]
```

### 第一遍读源码，沿一帧走

看[重分配示例](../engineering/control/client/balance.cpp)时，先固定同一组 6,000 N 总推力和三轴力矩。原分配提供 4,000 N 向上分力。只调整电机，最高到 4,150 N。两片尾舵各有 0.01 弧度行程时，最高到 4,172 N。单看总量会得到 4,200 N，漏算了力矩限制。控制器还要检查水平分力变化，推导见[控制分配](Algorithms.zh-CN.md)。

打开 [vector.cpp](../engineering/control/client/vector.cpp)，先看第 1 段。设置 `plan.min_projected_support = .95` 后，六站实测向上分力为 23,539.25 N。把读回推力换成本帧分配值，保持角度不变，得到 23,531.49 N。允许每台短舱独立运动后，保守下界是 23,530.31 N。三个数字分别来自 `thrust_vector.measured_up_n`、`allocated_up_n` 和 `allowed_up_n`。后两项是计算值。首次使用时请重编库和应用，航线、请求和输出结构的大小均有变化。

想看一个完整算法，可以先打开 [turn.cpp](../engineering/control/client/turn.cpp)。只跟三个数。输入是离切点的距离 `650 m`，[TurnSchedule.cpp](../engineering/control/TurnSchedule.cpp) 给出目标地速 `57 m/s`，[TurnDirector.cpp](../engineering/control/TurnDirector.cpp) 将本帧参考值 `59.9999925 m/s` 送到后续控制器。这个例子同时打印了横向还能剩下多少米。

先看 [pilot11.cpp](../runtime/src/pilot11.cpp) 里的 `f11_pilot_step`。只跟一次成功返回的调用，再从失败条件往回看。以下各步共用 [PilotCycle.hpp](../runtime/src/PilotCycle.hpp) 中的临时状态。

| 步骤 | 在哪里看 | 应该追踪的值 |
|---|---|---|
| 1. 形成候选 | [PilotLane.cpp](../runtime/src/PilotLane.cpp) | `prepare_route` 读取本路的位置、速度和推力。每路独立保存航段和控制器历史。 |
| 2. 协调切换 | [PilotGates.cpp](../runtime/src/PilotGates.cpp) | `compute` 先确定是否过线，再从上次提交的状态重算有分歧的通道。航向、实际剩余距离和推力仍取本路。 |
| 3. 选出完整指令 | [PilotVote.cpp](../runtime/src/PilotVote.cpp) | `vote` 排除离群路，检查保护约束。若只有一对几何相容，前转、返转和最终表决都沿用这一对。 |
| 4. 回算反馈 | [CommandFeedback.cpp](../runtime/src/CommandFeedback.cpp) | `track_issued` 用获选的六路推力、四个舵面和各路实测倾角复核载荷，再更新积分。 |
| 5. 复核和提交 | [GuidanceReview.cpp](../engineering/navigation/GuidanceReview.cpp) | 使用 `FlightComputer` 时，按获选传感器独立重算航向增量、剩余距离和减速需求，核对通过后才切换状态。 |

启用转弯调速后，先区分 `turn.goal_mps` 和 `turn.speed_mps`。前者必须同时满足支持通道给出的地速上下限，后者从上次发布的速度和加速度继续推进。[表决算例](../engineering/control/test_turn_vote.cpp)展示三路参考值几乎一样但目标不同的情况。[发布复核算例](../engineering/control/test_turn_release.cpp)展示了怎样用尚未推进的控制器调用 `confirms_turn`，核对获选通道和原始读数。这个调用只复核转弯部分。

**读一个具体例子。** 假设两路分别测得沿程位置 1999.88 米和 2000.18 米，切点为 2000 米。两路用中点 2000.03 米决定进入下一段。各自计算进度时仍用 −0.12 米和 +0.18 米。可直接看 [test_pilot.cpp](../engineering/control/test_pilot.cpp) 中的 `measured_fix_crossing`。

### 用固定输入检查控制结果

[changing_wind.cpp](../engineering/control/client/changing_wind.cpp) 只喂入 61 帧预先指定的测量。观察最后一帧，未标时的风保留原有空速趋势判断，接管计数达到 60。五次带时间戳的风观测显示顺风每秒增加 4 m/s，预测轴向空速从 55 降至 52 m/s，升力比从 1.190 降至 1.064，控制器清空接管计数。算法和假设见[倾转过渡](Transition.zh-CN.md)。

[attitude.cpp](../engineering/control/client/attitude.cpp) 只需两帧。将 `plan.attitude_limits` 设成 `{1.2, 1.0}`，首帧滚转和俯仰参考角速度分别为 −0.006 和 +0.005 rad/s。移除该帧获选通道后，下一路从相同角度、相同角速度继续到 −0.012 和 +0.010 rad/s。跟踪 `out.attitude_profile.origin` 和 `issued` 就能看到交接。

[moments.cpp](../engineering/control/client/moments.cpp) 在同一帧对比两组偏航门槛。先看 `out.moment_hold` 判断是否暂缓交接，再查 `out.feedback.lane[i].moments` 定位不足的方向。`blocked_rate_axes` 表示实际被限制了积分的轴。使用上帧状态的 `confirms_moments` 复核方向余量。

[feedback.cpp](../engineering/control/client/feedback.cpp) 只调用一次 `update`。第 1 路获选，另外两路滚转力矩分别差 +240 和 −240 N·m。打开 `out.feedback.lane[i]`，先读 `residual[1]`，再看 `blocked_rate_axes` 的第 0 位。六个短舱竖直时，总推力几乎没有误差，沿航迹仍缺 345.60 N。此时 `force.blocked` 只置位 `OT_BLOCK_SPEED`。

[climb.cpp](../engineering/control/client/climb.cpp) 固定姿态和空速，改变单台电机上限。观察 `maximum_ground_climb_mps`、`permitted_mps`。前者为负时，控制器会报告维持平飞的功率缺口。此模块最多取消正爬升请求，不能自行选择下降轨迹。

**复核顺序。** 在尚未推进的控制器上用 `confirms_turn`、`confirms_vector`、`confirms_moments`、`confirms_wind`、`confirms_attitude`、`confirms_slip`、`confirms_climb` 对照原始测量。在刚成功更新的控制器上调用 `confirms_feedback`，核对整套指令、投票与隔离掩码、三路残差和积分。上层 `FlightComputer` 自己保留两个状态副本。若用 C 接口，请区分本帧的 `f11_publication_ok` 与需要上帧状态的复核。库和调用端须一起重编。

[coupled.cpp](../engineering/control/client/coupled.cpp) 把三个门槛设置为 1,800、650 和 50 N·m。每个轴单独都够用，联合余量 `moments.box.minimum_scale` 只有 0.63047。把三个门槛都减半，联合余量变为 1.26093，`rate_budget.growth_fraction` 恢复到 1。两组门槛用于说明算法。`coupled` 全零时保留原来的逐轴判断。

### 调用约定

1. 用 [`ot_plan`](../engineering/control/plan.cpp) 编译 2 至 10 个局部航点。调用 [`f11_pilot_init`](../runtime/include/pilot11.h) 时显式提供起始帧号和上一次执行器指令。允许从稳定悬停或已对正航线的巡航状态进入。变更航线须重新初始化。
2. 每 5 毫秒逻辑周期调用一次 [`f11_pilot_step`](../runtime/src/pilot11.cpp)。每个有效位需要对应的 `sample_frame`。`F11Sense` 提供局部北东地位置和速度、机体到北东地的单位四元数 `[w,x,y,z]`、前右下机体系角速度、风、轴向空速、密度、质量、重心、机翼承载测量及执行器读回。传感器质量由调用方保证。单位为米、秒、千克、牛顿和弧度，正倾转把向上推力转向机头。
3. [航段管理器](../engineering/control/route.cpp)按实测位置越过切点的时刻推进。临界处，两路相容意见可确定应计算的航段。仅剩两路且分处边界两侧时，用相容位置的中点判断是否过线。`gate_rule` 和 `realigned` 记录判据和重算通道。角速度环仍使用各自的测量。跨越整个航段的位置跳变会被拒绝。
4. 各通道调用 [`f11_fly`](../runtime/src/tilt_law11.cpp)。只有物理量相容的[整套候选指令](../runtime/src/vote11.cpp)才能参与表决。被隔离通道需连续 20 帧同时匹配健康两路，含模式和控制权重。巡航掉帧后需要重新取得交接证据才能重入。重新取得资格不会清除真实保护锁存。
5. 返回 `F11_PILOT_OK` 时，`action.command` 和新状态同时有效。其他返回值保持两个对象不变，也不授权重发旧命令。外部监控负责时限、总线交付、共因检测、功率限制和失效退出。航线库拒绝报告机体设备故障的通道。独立的软件在环任务另有失效研究。

## 选择输入入口

[FlightController](../engineering/control/FlightController.hpp) 接收三路已判定质量的估计值。先看 [main.cpp](../engineering/control/client/main.cpp)，再看 [update](../engineering/control/FlightController.cpp)。[FlightComputer](../engineering/navigation/FlightComputer.hpp) 还管理三套估计器及观测历史，从 [computer.cpp](../engineering/control/client/computer.cpp) 跟到[整帧提交](../engineering/navigation/FlightComputer.cpp)。示例用三份相同读数演示调用，不能据此判断传感器彼此独立。

| 顺序 | 输入、处理与失败条件 |
|---|---|
| 1 · [采集](../engineering/navigation/SensorAcquisition.cpp) | 每套设备独立维护上下文。通过同步 SPI 和 I²C 回调读取 ICM-42688-P、LIS3MDL、BMP280 和 MS4525DO。按字节输入 UBX NAV-PVT。一次轮询完成时仍可能缺测，需逐项看状态。 |
| 2 · [对时](../engineering/navigation/NavigationLane.cpp) | 用已知位置、速度、姿态和当地原点对准。启动前可用 `prime` 等待慢速传感器。窗口保存六个 IMU 样本，最多接收迟到 25 ms 的观测。气压保留触发时间。GNSS 本地接收时刻可就近匹配到相差不超过 2.5 ms 的 IMU 样本，其余观测须准确匹配。 |
| 3 · [估计](../engineering/navigation/eskf.cpp) | 默认 24 维误差状态滤波器估计水平风。22 维构建需要外部风估计。需另行提供密度或外界静温，以及机翼承载比例、执行器读回和垂直风。已接受的气压、磁场和 GNSS 观测有效期分别为 100、250 和 300 ms。 |
| 4 · [准入](../engineering/control/FlightController.cpp) | 每 5 ms 一帧，相对初始时基允许 ±1 ms 偏差。导航、空速和执行器读回最多分别延迟 5、25、10 ms。导航时间戳必须前进。掩码从低位起对应 0、1、2 号通道。 |
| 5 · [提交](../engineering/navigation/FlightComputer.cpp) | 仅在 `accepted()` 为真时读取本帧指令。拒绝后保留上一帧控制与导航状态。诊断值描述本次尝试。禁止重发旧输出。总线读写无法回滚。错过截止期或失去多数时，需要独立监控处置。 |

IMU 中断超过 10 ms 后，被隔离通道需独立重新对准。航线中断超过 200 帧时，控制器可依据两条健康通道一致的航段、阶段和计时重建候选进度。重入通道的测量须与两路均相容。保护锁存、返转或意见分歧会阻止重建。禁止复制其他通道的滤波器或控制积分器，恢复后仍须经过表决观察期。估计器各轴位置范围是 ±5 km，比仅使用航线控制器的北向范围小。

[寄存器到指令测试](../engineering/navigation/test_acquisition.cpp)使用固定寄存器字节。[导航测试](../engineering/navigation/test_navigation_lane.cpp)对比延迟与按时观测的状态和协方差。[整机软件入口测试](../engineering/navigation/test_computer.cpp)覆盖拒绝、重试和单路 IMU 中断。这些检查没有测量物理总线时序和最坏执行时间。

## 怎样查明某一路传感器为何被排除

先读[输入帧定义](../engineering/control/FlightInputs.hpp)和[大气数据准入逻辑](../engineering/control/AirDataMonitor.cpp)。即使本帧被拒绝，也能读取 `Decision::air` 或 `ComputerReport::control.air`。这项检查在三个 C++ 入口中生效。直接调用底层 C 接口 `f11_pilot_step` 时，调用方仍须负责传感器准入。

| 字段 | 含义 |
|---|---|
| `timed_lanes` | 已通过时标、资格和帧号检查。 |
| `credible_lanes` | 各自通过量程、同一时刻读数不变和物理残差检查。 |
| `compared_lanes[i]` 和 `pair_issues[i][j]` | 先检查第 i 行的第 j 位。仅当两路确实比较过，零原因掩码才表示相符。 |
| `usable_lanes` | 可以计算候选指令。被隔离的通道仍需经过重入观察期。 |
| `FlightOutput::voting_mask` | 仅在本帧被接受后读取，表示实际支持获选指令的通道。 |

同一对通道必须同时满足空速、密度、动压、水平风、垂直风和机翼承载的容差。当三路都有表决资格时，若 A 与 B 相符、B 与 C 相符，但 A 与 C 不符，就找不到唯一一对，`AmbiguousPair` 会拒绝该帧。已被隔离的旁路不能否决健康两路。可对照[固定输入用例](../engineering/control/test_air_data.cpp)。

传感器入口把扣除偏置的 IMU 比力投影到当地向上方向，与实测旋翼及气动承载之和除以重量的结果比较。水平静止时，向上比力为 1 g。时标同步时，差值超过 0.55 g 立即拒绝，超过 0.18 g 须有四份不同时间的同向越限读回。两项门限都按 5 g/s 乘时间差增加。使用外部估计时，`force_checked == false` 表示缺少这项检查。用同一压差传感器估风可能掩盖空速偏差。共同的姿态、安装或标定误差也可能通过检查。残差无法直接定位失效器件。

### 一帧内采集五次惯性数据

用 [`inertial_client`](../engineering/control/client/inertial.cpp) 读取固定输入示例。默认每帧提供一次读数。高频通道须在对准时选择 `ImuSchedule::FiveAt1kHz`，从上一估计时刻开始，依次提供五个相隔 1,000 微秒的读数。整组丢失后该通道需要重新对准，禁止重复使用同一读数补齐。

| 输入来源 | 每 5 毫秒的调用 |
|---|---|
| 已标定的机体系数据 | 对每个[采样器](../engineering/navigation/InertialSampler.cpp)每毫秒调用一次 `push`。前四次返回 `S_WAIT`，第五次返回 `S_OK` 后才能调用 `Measurements::set_block`。 |
| ICM-42688-P 寄存器 | 初始化前填写 `SensorConfiguration::high_rate`。在第 1、2、3、4 毫秒分别调用 [`capture_imu`](../engineering/navigation/SensorAcquisition.cpp)，每次须返回 `S_OK`。第 5 毫秒调用常规 `poll` 读取末次惯性样本及其他设备。还要单独检查 `status.imu`。 |
| 轴转速传感器 | 将 0–5 号推进站的实测转速、采样与接收时刻交给 `observe` 或 `observe_rpm`。转速过期后相应陷波逐步退出，低通滤波仍保留。 |

[导航通道](../engineering/navigation/NavigationLane.cpp)连续推进五次状态与协方差，在末次采样时融合一次可用的辅助观测。遇到迟到修正时，重放此前保存的子样本。`inertial_samples` 表示新增的惯性样本数，`replayed_inertial_samples` 表示因修正而重算的历史样本数。[固定输入检查](../engineering/navigation/test_inertial_sampler.cpp)将其与单次逐点更新的结果对照。

[滤波器](../engineering/navigation/VibrationFilter.cpp)每根轴最多跟踪两个阶次，合并频率接近的陷波，再按配置做固定频率滤波。默认四阶低通，阶次为 1 和 2，品质因数为 6，低通截止频率为 60 Hz。阶次指轴转频的倍数，例如每分钟 2,400 转对应 40 和 80 Hz。实际叶片数和结构模态需要另行辨识。

**时延和衰减如何取舍。** 在示例的六轴转速均为 2,400 RPM、第五次采样、跟踪陷波深度为 20% 的条件下，用 `response(5.)` 固定当前系数，默认 60 Hz 四阶低通在 5 Hz 附近的群延迟约为 7.07 毫秒。示例选择 `TwoPoleWithFoldNotches`，使用 70 Hz 二阶低通和 200、400 Hz 两个固定陷波，得到约 3.72 毫秒。后者降低了这两个频率折叠到直流的影响，但在 100 Hz 附近抑制较弱。转速或陷波深度变化后要重新计算。陷波零点处 `phase_defined` 为假。

采样时标只能用于检查数据年龄。上述数值不包含传感器、通信、估计器和执行器时延，不能用于推断闭环稳定性或相位裕度。尚未验证 1 kHz 调度、最坏执行时间和滤波后的噪声模型。

### 从压差得到空速

`poll_with_temperature` 使用 BMP280 静压、外部测得的气流静温与 MS4525DO 冲压差。[AirDataComputer](../engineering/navigation/AirDataComputer.cpp)修正零点、芯片温漂和比例后，按干空气密度与亚声速等熵关系计算动压，供估计器使用。`AcquisitionStatus::air` 包含校准后的压差与换算得到的动压、轴向速度、当量空速和马赫数。两个芯片的温度都不能当作外界静温。原有 `poll` 接口仍可接收外部密度，直接把校准后的压差作为动压。

以空速管采样时刻为准，静压和外界静温的年龄上限分别为 75 ms 和 475 ms，为压差在下游保留 25 ms 留出时间。[解析检查](../engineering/navigation/test_air_computer.cpp)覆盖已知马赫数和计时器回绕。模型假设探头对准来流且未堵塞，尚未修正湿度、安装误差或旋翼下洗。


### 可选温湿度与测距探头

各通道在初始化前独立配置，两个选项默认都关闭。[寄存器用例](../engineering/navigation/test_acquisition.cpp)将解码结果传给实际估计器。一次采集调用成功时仍可能有单项缺测，需分别查看设备状态和可选样本。

```cpp
SensorConfiguration config{};
cal_identity(&config.calibration);
config.sht3x_address = 0x44;
config.lidar_lite_v3 = true;
SensorAcquisition suite{};
Measurements data{};
AcquisitionStatus status{};
if (suite.initialize(bus, config) == S_OK) {
    const bool acquired = suite.poll_from_probes(now_us, data, status);
    // Continue polling this same suite at each acquisition epoch.
}
```

- [SHT3x-DIS](../engineering/sensors/drivers/Sht3x.cpp)使用 `0x44` 或 `0x45`，每 100 毫秒发送一次 `0x2400`，至少等 16 毫秒后在后续周期读取六字节。两个数据字均须通过 CRC-8。校验失败后撤销温度缓存。干空气密度计算只用温度，安装温升和气流恢复温度误差需另行评估。见 [Sensirion 数据手册](https://sensirion.com/media/documents/213E6A3B/63A5A569/Datasheet_SHT3x_DIS.pdf)第 4.3、4.12–4.13 节。
- [LIDAR-Lite v3](../engineering/sensors/drivers/LidarLiteV3.cpp)使用 `0x62`，写寄存器指针后必须先发 STOP，再发起读取。总线管理器应保证两次事务间不被其他访问打断。驱动使用各自成功触发的时刻给测量加时间戳，限制延迟为 25 毫秒，检查健康位、处理错误、无有效回波、次级回波和信号饱和。后两项采用项目自定的保守排除条件。0.15–40 米仅为输入量程。见 [Garmin 手册](https://static.garmin.com/pumac/LIDAR_Lite_v3_Operation_Manual_and_Technical_Specifications.pdf)第 4、6–9 页。

[总线检查](../engineering/navigation/test_environment.cpp)使用固定字节。现有 Sense 图纸没有增加这两个接口。实际接入需另行设计总线、供电、电平转换与隔离。同步回调应自带超时，尚未测量端到端时序。


## 一帧指令什么时候能发出去

先看[带发布监督的完整示例](../engineering/control/client/executive.cpp)，输入是[一帧固定读数](../engineering/control/client/ExampleInputs.hpp)，无需机体模型。顺着 [FlightExecutive.cpp](../engineering/navigation/FlightExecutive.cpp) 的 `prepare` 和 `publish` 两个函数读。直接调用 `FlightComputer::update` 或 `FlightController::update` 会绕过这层监督。

| 调用 | 这一步做什么 |
|---|---|
| `align` → 可选 `prime` → `start` | 提供共同的局部原点、非零启动代次、首帧编号与时基、上一条指令、航线和四个供电区的额定值。时钟、代次和许可来自外部。 |
| `prepare` | 核对 [16 个执行器量](../engineering/navigation/ActuatorMonitor.cpp)，在备用内存中推进导航和控制。只交出票据和诊断，不交出指令。 |
| `publish` | 复核时刻、票据、授权、投票通道、数据年龄、行程和[分区功率](../engineering/control/PowerBudget.cpp)。只有 `published()` 为真才能读取新指令。导航、控制、跟踪历史和短时功率余额同步更新。 |
| `check_deadline` / `stop` | 即使没收到输入或许可，调用方也要主动检查时限。锁定后保留首个故障。外部重新启动须调用 `stop`、重新对准并递增代次。 |

以名义采样时刻 5,000 µs 为例，发布窗口是 **[8,200, 8,500) µs**。采样抖动不会移动窗口。许可须在窗口内签发，覆盖全部投票通道，且年龄不超过 200 µs。票据不匹配、调用过早或许可时间不合格，可以在窗口内重试。时钟倒退、越过截止时刻、投票数据过期、明确拒绝授权、跟踪失败、失去多数或功率不足都会锁定。失败时输出缓冲区可能仍保留旧值，禁止转发。各调用须串行，实例放在周期任务栈外。32 位微秒时间的比较间隔须小于半个计数范围。

[跟踪检查](../engineering/navigation/test_actuator_monitor.cpp)先比较各通道的整套读回，再按各轴滞后时间窗内已发布的指令上下界判断偏差。位 0–5 表示推力，6–11 表示倾转，12–15 表示舵面。默认需要四次连续同向越限，每次都要有两路新读数支持。重复读数不能增加证据。容差和滞后时间都是研究假设，三路一致仍可能存在共同偏差。

[供电计算](../engineering/control/test_power_budget.cpp)使用上一指令、投票通道读回、候选指令与外部给定的轴向空速上界估算功率上界。超过持续额定功率时，超出的千瓦数乘持续秒数，得到消耗的千焦数。低于持续额定功率时，只按配置比例恢复余额。预留量覆盖到下一帧的最晚发布时间。[研究模型](../runtime/src/supply11.cpp)无法推断电池电量、电机温度或供电丢失后的安全动作。[软件提交](../engineering/navigation/test_executive.cpp)不能证明设备收到指令、认证许可来源、代替后台看门狗或保证锁定后飞机安全。

[局部投影](../engineering/navigation/LocalProjection.cpp)使用固定的纬度比例、跨越 ±180° 的经度差和平均海平面高度。GNSS 与航线使用相同的局部坐标。组合入口拒绝对准原点不一致、航段或盘旋极值超出 ±5 公里以及新制动线终点越界的情况。可对照[跨经线和盘旋用例](../engineering/navigation/test_projection.cpp)。这些限制仅覆盖局部几何范围，跟踪误差与障碍物需另行检查。

### 一台电机降额，推力怎么重新分配

从 [power_client](../engineering/control/client/power.cpp) 开始读。质量 2,400 千克的水平悬停算例中，每台初始推力 3,922.66 牛顿。把 0 号电机限制到 3,850 牛顿，分配器可以调整其余五台和四个舵面以跟踪总推力与力矩。对比 `capped_stations` 与 `binding_stations`，前者表示指令范围缩小的站位，后者表示最终确实碰到上限的站位。

1. 设置 `ExecutiveConfig::require_power_preview = true`，调用 `prepare(frame, preview)`。供电预告须匹配启动代次和帧号，采样放行时年龄不得超过 1,000 微秒。缺失或过期时不产生候选。供电预告不能形成可用约束时锁定本次运行。未启用预告的兼容路径按运动学上限计算承载，发布时仍检查实际指令功率。
2. [PowerAllocation.cpp](../engineering/control/PowerAllocation.cpp)对每台电机取上一指令和通过检查的读回较大值，并预留一次最大前倾步长。按发布窗口两端计算能支撑至下一截止时刻的短时功率。每台电机的两个绕组分接两个供电区。一区到达上限，只停止给接入该区的电机增加余量。功率曲线为凸函数，线性插值给出保守的推力上限。最后再把全部上限同时代入功率模型。
3. [RotorSupport.cpp](../engineering/control/RotorSupport.cpp)依据这些推力上限计算允许前倾的范围。[分配器](../runtime/src/tilt_alloc11.cpp)在每台电机的上限和每帧 ±200 牛顿范围内逐路求解。约束冲突则拒绝指令。对能否保持承载判断不同的两路不能共同投票。表决后禁止再裁剪指令。
4. 提供新的发布许可。如果预告包含单台推力上限，许可也必须提供。[发布监督器](../engineering/navigation/FlightExecutive.cpp)复核本帧指令和倾转计算所用的整套上限。`PowerEnvelopeChanged` 表示当前指令仍可供电，但允许倾转的余量已不成立。只有实际接受的指令更新能量余额。见[功率算例](../engineering/control/test_power_allocation.cpp)和[发布算例](../engineering/navigation/test_power_release.cpp)。

这套约束会保守地拒绝某些联合调整推力和倾角后可能可行的情况。供电区失效或执行器卡死仍需独立的故障处置。这些结果来自数学模型，不能证明实际电机或电池性能。


### 怎样区分已送达和已测到动作

运行 [`link_client`](../engineering/control/client/link.cpp) 可读到两帧固定输入。首帧由外部提供初始读数，第二帧接收关联上一条指令的测量。下面采用示例逻辑时钟，单位为微秒，通道掩码 `7` 表示三路都参与。

```text
published_us=8300 delivered_us=8410 readback_lanes=7 tracking_lanes=7 next_frame=1
```

| 步骤 | 关键判断 |
|---|---|
| [编码](../engineering/navigation/ActuatorPackets.cpp) | 只有发布成功才把 `Publication` 交给 `expect` 和 `encode_command`。两条路径各携带整套指令。编码器检查字段，无法验证调用者身份和许可来源。 |
| [接收](../engineering/navigation/CommandReceiver.cpp) | 用实际路径和到达时刻调用 `receive`。接收端复查跨帧运动限制，两路一致后 `take` 只交付一次。两路都没消息也要轮询。有效报文冲突、时钟倒退或超时会锁定，须用新代次重启。 |
| [读回](../engineering/navigation/ReadbackCollector.cpp) | 每个来源提供实测值、已执行指令标识、共同的执行时刻和各自的采样时刻。另行提供采样时对应的机翼承载和风。`attach` 需要每个来源的 A、B 两路相符，且至少两个来源确认同一次执行。 |
| [核对](../engineering/navigation/ActuatorMonitor.cpp) | 只有 `attached()` 为真才能继续下一次 `prepare`。随后对整组实测向量做一致性和跟踪检查。调用失败时缓冲区可能仍有旧数据，禁止继续转发。 |

[接口](../engineering/navigation/ActuatorLink.hpp)假定从发布到交付和执行最多 500 µs，最晚必须早于名义采样后 4,000 µs，下一次采样为 5,000 ± 1,000 µs。按同一可回绕时钟顺序调用，重复使用帧号前要开启新的非零代次。单条指令路径丢失会阻止交付，读回端则可以排除一个异常来源。这些是主机研究假设，尚未验证实际总线、执行器锁存、物理隔离或故障后的安全飞行。

[OTAL v1](../engineering/navigation/test_actuator_link.cpp) 采用 164 字节大端报文。0–7 字节存放 `OTAL`、版本、类型、路径和来源。8–19 字节存放代次、帧号和发布或采样时刻。指令用 20–22 字节携带表决掩码、隔离掩码和模式。读回用 20–31 字节携带执行时刻、按 A 路计算的指令 CRC 和观测故障掩码。未用字段置零。32–159 字节按顺序保存 6 个推力、6 个倾转角和 4 个舵角，均为 binary64。末尾 CRC-32C 覆盖前 160 字节。已有[台架协议](../hardware/sil/transport12.h)传输表决前的提案，两种格式不兼容。

## 空中悬停出发与到达

[带发布监督的示例](../engineering/control/client/executive.cpp)从当地基准面上方 12 米悬停开始。首个航点高 18 米，最后一个航点高 12 米。起点和终点流程可分别配置。省略 `departure` 时仍按原来的前向加速曲线起步，省略 `arrival` 时航线以定点悬停或盘旋结束。库和调用端需要一起重编。

```cpp
route.rotor.departure = HoverDeparture{.initial_height_m = 12.};
route.rotor.arrival = HoverArrival{.surface_height_m = 2., .final_clearance_m = 4.,
                                   .escape_height_m = 20.};
frame.rotor = {.issued_frame = frame.number, .action = RotorAction::Hold};
```

| 阶段 | 指令与条件 |
|---|---|
| `DepartureHold` → `Climbing` | 至少两路各取得 20 份稳定的新读回后，持续更新 `Climb` 使高度参考值上升。前向加速时钟保持停止。 |
| `Ready` → `OnRoute` | 在首个航点高度稳定后，新发出一次 `Depart`。提前保持的指令需要先释放。出发等待中请求返转会锁存取消状态。 |
| `ArrivalHold` → `Descending` | 到达计划停止点并恢复旋翼模式。在两路测距彼此相符且与场面标高一致时，持续更新 `Descend`。中途返转不能启动计划下降。 |
| `FinalHover` | 示例场面标高 2 米，离地悬停 4 米，对应当地高度 6 米。没有接地、停桨或批准着陆的功能。 |
| `GoAround` → `EscapeHover` | 明确请求复飞，或下降开始后丢失位置跟踪或测距一致性，会锁存爬升请求。示例目标高 20 米，之后禁止再次下降。 |

[垂直制导](../engineering/control/RotorDirector.cpp)将指令上升率限制在 1.5 米/秒、下降率限制在 0.70 米/秒、加速度限制在 ±0.5 米/秒²。超过 40 帧未更新的指令按 `Hold` 处理，已锁存的复飞优先。由下降转爬升需要先消除原有下降速度，发出复飞请求不能保证实际爬升能力、净空或功率余量。

[读回检查](../engineering/control/RotorEvidence.cpp)假定已知的水平场面，下降起始离地高度至多 38 米，目标离地高度至少 3 米。传感器入口保留测距在原始 IMU 时刻的投影，直至发布时测距年龄都不能超过 100 毫秒。支持阶段转换的通道和最终指令投票通道至少要有两路相同。可查看 `output.rotor` 和[固定输入示例](../engineering/control/test_rotor_director.cpp)。主机逻辑没有独立手段保证航线或共同场面标高正确。


**悬停准入。** 六台推进器的竖直分力合计须至少达到机重的 85%，加上机翼后的总承载在 94% 到 115% 之间。开始爬升、放行离场或开始下降时，需要同一对稳定且有新读回的通道。下降还需要这两路测距有效。实测推力偏低时，仅有足够大的推力指令上限不能通过判定。重复时间戳下改动推力、倾角或舵面会触发 `ChangedReadback`。

两条 100 Hz 总线交替更新时，允许在相邻两个 5 毫秒周期内完成同一请求。前一路必须在上一帧实际获选，读回内容和时间戳不变且仍有效，另一路本帧必须取得新读回。开始下降还要求同一对通道在两帧均有一致的测距。`fresh_stable_lanes` 标识本帧新样本，`carried_lanes` 标识沿用的单路证据。两路都停更、换通道拼接、过期或撤回指令均不能借此放行。见[垂直程序反例](../engineering/control/test_rotor_director.cpp)。

## 倾转与固定翼的角速度参数

将 `FlightPlan::rate_schedule` 设为三套滚转、俯仰、偏航参数，即可在旋翼、倾转过渡和固定翼之间插值。每轴权重受本轴飞控权限、轴向动压、六个实测倾角的最小值及机翼承载共同限制。全零配置沿用默认角速度环。[`example_rate_schedule`](../engineering/control/RateSchedule.hpp) 只供主机开发使用，参数上下限也属于研究假设。

每路从上一帧获选权重开始计算，独立使用本路的惯性、空速和执行器读数。回读时间戳与该路上一帧相同时，本轮禁止增加固定翼权重。若新的空速或承载读数显示余量下降，权重仍可按下降速率回退。下一份有效的新回读最多恢复一个周期的增量。

单路复用旧回读时，默认暂停增加前倾角和固定翼控制权。[固定输入单测](../engineering/control/test_wing.cpp)先送入 59 份满足接管条件的新样本。沿用第 59 份时保持等待，有效的新样本到达后才完成第 60 次确认。机翼承载降低时，即便回读没有更新，控制权仍可回退。下文说明两路错相时怎样配对。

排查单帧时，查看 `out.rates.schedule` 的目标权重、发布权重和限制标志，再查 `out.rates.axis` 的 P、I、D、前馈和惯性耦合力矩。表决后的各路积分见 `out.feedback.lane[i].integral_rad_s2`。同一行的 `rate_schedule_flags` 标记该路是否复用了回读。需要一起重编库和使用方。[控制器单测](../engineering/control/test_rate_release.cpp)

[三路表决](../runtime/src/PilotVote.cpp)增加前倾角、固定翼控制权、PID 调度权重或首次进入固定翼模式时，获选通道必须有新回读。三路参与表决时，至少还有一条支持通道要在本帧更新。`fresh_readback_mask` 记录实际更新的投票通道，`OT_READBACK_HOLD` 表示等待配对。最终支持组不足时，仍有增量的候选会触发 `NoConsensus`，调用方不得沿用旧输出。

起飞程序主动暂停会设置 `OT_TRANSFER_PAUSED`。正常等待回读时，第 19 次确认仍有效，下一份合格观测可以完成第 20 次起飞航段交接确认。若此时出现新的控制分配超限，确认会清零。见[完整输出测试](../engineering/navigation/test_executive.cpp)和[航段交接测试](../engineering/control/test_pilot.cpp)。

仅剩两路 100 Hz 总线严格交替更新时，同一对通道可跨相邻两个 5 毫秒周期配对一次。上一帧只有 A 更新且因缺少同伴而等待，本帧 B 更新，A 的时间戳和读数不变、年龄不超过 10 毫秒，B 才可用这对证据推进一次。`carried_readback_mask` 标出 A。A 的 PID 仍按重复回读处理。两路同时停更、换投票组或请求返转均不能沿用这份证据。[六种通道顺序测试](../engineering/control/test_rate_release.cpp)用首帧双新样本和 59 次配对，在第 119 帧完成第 60 次确认。返转和悬停交接有各自的时序规则。更新公开结构后需同时重编译库和客户端。

联合分配、阵风保护和故障候选见[倾转控制说明](Transition.zh-CN.md)。完成本页开头的安装后，运行 `cmake --build "$b/client" --target recovery_client`，再运行 `"$b/client/recovery_client"`。Windows PowerShell 使用 `& "$client/recovery_client.exe"`。示例只打印候选和拒绝结果。

## 固定翼选模

稳定巡航的直线段上可以选择航迹或航向、高度或带目标高度捕获的垂速、地速或真空速。未选的轴保持默认值。各通道在航段协调后独立计算[选模制导](../engineering/control/FixedWingModes.cpp)。航线进度继续按实测位置更新。横向选择受偏航线距离限制，接近转弯或计划制动点时退出。

```cpp
frame.selection = {
    .issued_frame = frame.number,
    .lateral = opentriplex::LateralMode::Track,
    .vertical = opentriplex::VerticalMode::VerticalSpeed,
    .speed = opentriplex::SpeedMode::TrueAir,
    .angle_rad = 0.05,
    .height_m = 24.0,
    .vertical_mps = 0.8,
    .speed_mps = 60.0,
};
```

有意保持的选择需在 40 帧（200 ms）内续期。用 `frame.selection = {}` 回到航线。读取 `selected_axes`、`rejoining_axes` 和 [selection_flags](../engineering/control/modes.h)。即使整帧有效，选模请求仍可能被拒绝。高度和速度参考值的变化率受限。返转请求优先，并从当前选定的参考值开始捕获。这些逻辑仅供局部制导研究，尚无避障与安全恢复走廊保证。可对照[固定输入与预期值](../engineering/control/test_modes.cpp)。

转弯时，真空速选择按本帧可达航迹、侧风和垂直气流换算地速。若该风三角形无解，所有选定轴都从上一帧实际参考值开始回归航线。接近航段门限而强制回归后，须先释放全部选模才能再次启用。横向走廊保护触发后，须先释放横向选择。

## 飞行阶段与控制权

[倾转和固定翼指南](Transition.zh-CN.md)按代码顺序介绍巡航检查、旋翼承载、空速预测、爬升与转弯共享升力，以及选模被拒绝的原因。公开结构体更新后，请一起重新编译库和调用程序。

航线描述任务要求。实测承载和控制余量决定各轴如何交接。以下数值均为局部研究假设。

| [模式](../engineering/control/conversion.cpp) | 判据与作用 |
|---|---|
| `rotor` → `accelerate` | 前转或巡航请求启动加速。动压、承载份额和最慢短舱的滞后共同限制倾转。 |
| `transfer` | 最小实测倾角超过 0.45 rad、承载份额超过 0.28、升力能力比超过 0.55。确认接管前能量控制的目标权重上限为 60%。 |
| `wing` | 连续 60 帧通过接管判据。最小倾角 ≥1.46 rad、角差 ≤0.045 rad、承载份额 0.80–1.22、升力能力比 ≥1.18。还需满足迎角、侧滑、垂速、航迹、风及帧连续条件。 |
| `reload` → `decelerate` → `rotor` | 正常返转或保护退出时，短舱只允许以不超过 0.30 rad/s 的速率收回。进入悬停需垂直模式请求、机翼权重归零、每个支持通道独立累计 80 次合格读回，并通过本帧分配检查。详见[返转交接](Transition.zh-CN.md)。 |
| `fallback` | 主机任务把控制权交给已有中止、保留总推力或卡滞同步逻辑。独立标称航线控制器不授权此模式。 |

**升力与坡度。** 升力能力比为 `0.5 ρ u² S CLlimit cos(bank) / (m g)`。其中 `u` 是轴向空速，`S = 14 m²`，`CLlimit = 1.08`。实际承载份额是另一项输入。横向控制预留 8% 的模型升力余量。侧滑增大时优先减小航向控制权重。该估算未描述分离流、尾流干扰或执行器不确定性。

**航迹与能量。** [直线和盘旋制导](../engineering/control/track.cpp)使用带符号的横向误差、随地速变化的前视距离和受限截获角。正半径表示顺时针。偏离航迹越远，曲率前馈越弱。风三角形给出空速目标和偏流角。[能量控制](../engineering/control/energy.cpp)组合 `g Δh` 与 `(Vsp² − V²)/2`，单位为 J/kg。总能量率决定推进加速度，带权能量差调节爬升需求，再转换为垂直加速度。低速、高迎角、超速和功率余量不足会限制需求。配平求解器再分解为俯仰、总推力和倾角。这些方法由本项目独立实现。

**姿态与分配。** [四元数外环](../engineering/control/attitude.cpp)先对准机体法向，再修正绕法向的航向误差。倾斜误差大时降低航向权重。航向变化率投影至三个机体轴。角速度 PID 驱动有界分配。[发布复核](../runtime/src/publication11.cpp)检查带符号的力和力矩残差、模式、倾角上限与每帧步长。正常受管模式下，健康推进站每帧最多变化 200 N，自由舵面最多变化 0.014 rad。分配器在求解时施加这些约束。失效控制律有独立边界。

**航线边界。** 规划器允许目标地速 40–75 m/s、高度 2–80 m，北向坐标范围 [−5,000, 10,000] m，东向 ±5,000 m。检查切线长度、`V²/R ≤ 1.25 m/s²` 和五次高度曲线的爬升极值。末端盘旋由带符号半径指定。半径为零时执行制动和位置保持。盘旋中请求制动会沿当前切线退出。计算出的停止位置越过局部范围时拒绝请求。当前无地形规避、拉平接地、障碍物净空、备降或到达能源保证。几何规划通过仍需另行评估风与推进可行性。

## 在主机任务里使用同一套控制律

完整构建包含一条 138 秒、航向范围受限的演示任务，通过同一 `f11_fly` 接口发送定时任务意图。上面的航点入口支持全圆航向，按实测位置过点。用 `--managed` 选择反馈交接。不加该参数时保留原参考控制器，供已发布的对照试验使用。

```sh
b=../ot-full
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build "$b" --parallel 4
"$b/triplex_tilt" nominal --managed --turn 20 --wind-e 3 --wing-climb 6 --wing > "$b/wing.csv"
ctest --test-dir "$b" -R 'test_managed11|managed_conversion' --output-on-failure
```

分别查看 `phase`、`mode`、`wing_votes`、`return_votes`、`blend`、`lateral_blend` 和 `heading_blend`。投票字段是位掩码，`7` 表示 0 至 2 号通道。诊断位定义在 [wing.h](../engineering/control/wing.h)。悬停时不满足固定翼接管门槛属于预期现象。短航线的目标航向限制为 ±0.64 rad。所有数据均为合成输入。

## 上游控制策略对照

- PX4 的[倾转阶段](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/modules/vtol_att_control/tiltrotor.cpp#L132-L174)、[能量平衡](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/lib/tecs/TECS.cpp#L333-L389)、[总能量率](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/lib/tecs/TECS.cpp#L590-L633)、[方向制导](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/lib/npfg/DirectionalGuidance.cpp#L47-L102)和[协调转弯](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/modules/fw_att_control/FixedwingAttitudeControl.cpp#L278-L300)。
- ArduPilot 的[过渡和超时](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/ArduPlane/quadplane.cpp#L1524-L1564)、[控制权交接](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/ArduPlane/quadplane.cpp#L1603-L1648)、[能量权重](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/libraries/AP_TECS/AP_TECS.cpp#L996-L1035)和 [L1 截获](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/libraries/AP_L1_Control/AP_L1_Control.cpp#L282-L341)。
- PX4 [在过渡期间退出固定翼能量环](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/modules/fw_lateral_longitudinal_control/FwLateralLongitudinalControl.cpp#L417-L454)。本项目选择在满足条件的交接段逐步引入部分能量控制权。上游项目的算法验证结论不能移用于本模型。
