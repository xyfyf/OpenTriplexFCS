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
