# 中欧美飞控芯片与算法调查

[项目首页](../../README.zh-CN.md) · [English](Regional-Review.md)

> 早期参考资料。文内引文编号只在本篇内有效。下文的设计建议不代表 V0.9 已实现或验证的功能。

**T6 技术选型补充报告　｜　2026-12-15　｜　以公开民用与科研资料为限**

先看最接近项目的三项证据。中国商飞上飞院公开了状态反馈与 PID 异构通道的仿真研究，德国 DLR 公开了增量非线性动态逆与伺服电流控制结合的试飞研究，NASA Langley 公开了跨飞行阶段的统一控制与广义控制分配研究。三者分别回答主备怎么做差异、控制与作动如何配合、多个执行器怎么协调。它们都不能直接给出六倾转载人机的量产处理器件号。

**阅读口径**　按项目团队或设备来源归类，芯片品牌国别另计。板卡手册能说明板上有哪些芯片，源码说明算法在哪里运行，论文说明某种方法研究到了哪一步，型号批准文件才能界定装机适用范围。下文“未确认”表示本轮引用资料不足。涉及军工背景的单位，仅讨论其公开民用航电、通用平台和学术工作。

## 1　中国

### 1.1　载人机、航空工业及院所

| 单位或项目 | 可确认的技术内容 | 证据范围与芯片 |
|---|---|---|
| [亿航 EH216-S](https://www.ehang.com/cn/ehang216s/) | 多套飞控、多传感器和投票机制。故障处置包括续飞或应急就近降落的决策 | [民航中南局记录](https://zn.caac.gov.cn/ZN_DQYW/202404/t20240416_223537.html)能确认 TC 与 PC。具体主控、估计器、内环、票决门限未确认。载人无人驾驶多旋翼与有人驾驶倾转机的安全假设不同 |
| [中国商飞上海飞机设计研究院团队，2026](https://doi.org/10.4271/2026-99-2358) | 状态反馈通道与 PID 通道构成异构冗余，结合退化评估、可信度分配及带滞回的模式切换 | 纵向闭环模型仿真。可对照 T6 的主备切换和健康度定义。不能据此认定为 C919 量产控制律或推定芯片 |
| [航空工业西安飞行自动控制研究所团队，2025](https://doi.org/10.1109/ICMTAE66890.2025.11427981) | 面向飞控计算机的时间敏感网络 TSN 网卡设计 | 本次核到题名、作者单位及发表信息。只作为确定性通信研究线索，不能推出某型主处理器、网络型号或装机情况 |
| [上飞院团队，2024](https://doi.org/10.1109/MEAE62008.2024.11026408) | 电传操纵系统多作动器之间的力纷争抑制控制律研究 | 主题针对作动层。两个执行通道同时健康仍可能互相施力，需单独考虑位置偏置、载荷和同步误差 |

**对国产芯片的判断**　国内研发的飞控板可以采用海外 MCU。下表的 STM32 来自 ST，i.MX 来自 NXP。没有把自主设计板卡记作国产处理器。本轮未取得中国商飞、亿航、峰飞、时的科技、沃飞长空或小鹏汇天具体构型的主飞控 CPU 完整订货号与量产控制律组合，不能把任一款国产 CPU、DSP 或 FPGA 直接填进这些机型的物料表。

### 1.2　可核实到器件和源码的科研平台

| 板卡或团队 | 可查的处理器 | 算法运行位置和用途 |
|---|---|---|
| [浙大 FAST-Lab，Fast-Drone-250 课程](https://github.com/ZJU-FAST-Lab/Fast-Drone-250/tree/8ff64274b161bb829653faf5946656658e7e2c9f) | [采购清单](https://github.com/ZJU-FAST-Lab/Fast-Drone-250/blob/8ff64274b161bb829653faf5946656658e7e2c9f/purchase_list.xlsx)推荐的 [Holybro Pixhawk 4 Mini](https://docs.px4.io/v1.14/en/flight_controller/pixhawk4_mini.html) 主控为 STM32F765，同时列有其他选项 | 飞控运行 PX4，配套计算机的 [px4ctrl 源码](https://github.com/ZJU-FAST-Lab/Fast-Drone-250/blob/8ff64274b161bb829653faf5946656658e7e2c9f/src/realflight_modules/px4ctrl/src/controller.cpp)用位置与速度误差反馈、期望加速度前馈和重力补偿生成推力及姿态目标，并用带遗忘的递推最小二乘估计推力映射。不能将整个 ROS 工程归到 F765 上 |
| [CUAV V5+](https://docs.px4.io/v1.14/en/flight_controller/cuav_v5_plus.html) | 主算 STM32F765，I/O STM32F100 | 参考采集、输出和主算分工。I/O 处理器不等于独立备份飞控 |
| [CUAV Pixhawk V6X](https://docs.px4.io/main/en/flight_controller/cuav_pixhawk_v6x.html) | 主算 STM32H753，I/O STM32F103 | 多传感器试验与 PX4 开发。多组 IMU 仍可能共享供电与主算 |
| [CUAV X25 EVO](https://docs.px4.io/main/en/flight_controller/cuav_x25-evo.html) | STM32H743XI | 可作另一种 H7 平台对照。实际控制算法由加载的软件及参数决定 |
| [Holybro Pixhawk 6X-RT](https://docs.px4.io/main/en/flight_controller/pixhawk6x-rt.html) | NXP i.MX RT1176，M7 与 M4，另有 STM32F100 I/O | 可比较多核任务划分和外部存储影响。M7 加 M4 不能按两台物理独立的 FCC 计数 |
| [RflySim 公开教学平台](https://rflysim.com/en/0_Start/WhatIsRflysim.html) | [硬件教程](https://rflysim.com/en/3_Using/PixhawkHardwareSystem.html)列举 Pixhawk 1 等，板型可换 | MATLAB/Simulink、PX4 与[半实物仿真](https://rflysim.com/en/3_Using/HILSimulator.html)流程。适合借鉴模型与真实控制板的接口分层 |

**如何理解 PX4 算法**　[导航文档](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf)介绍 EKF2 扩展卡尔曼滤波。[控制文档](https://docs.px4.io/main/en/flight_stack/controller_diagrams)介绍多旋翼位置、速度、姿态和角速率串级控制，以及固定翼 TECS 总能量控制。板型不能唯一决定固件、估计器和具体控制律。现行文档也不能直接替代浙大项目锁定的旧版源码。

### 1.3　国内倾转飞行器算法研究

| 团队与原文 | 方法与试验层级 | T6 可复核的问题 |
|---|---|---|
| [北航，Cheng 等，2025](https://doi.org/10.1177/01423312251327297) | 倾转无人机悬停侧向抗风。用模糊逻辑调整扩张状态观测器 ESO 带宽，结合分段非线性状态误差反馈 NLSEF。论文摘要报告无风、逆风、侧风飞行试验 | 抗风改善能否在传感噪声、相位滞后和执行器饱和条件下保持。属于局部飞行任务，非完整过渡控制 |
| [南航，2023，倾转 eVTOL 稳定性与飞控](https://doi.org/10.4050/sm_2023_arf-732) | 建模、配平、小扰动线性化、飞行品质评估，在直升机模式设计显式模型跟踪并仿真 | 适合建立 T6 的空速、倾角、重心和载荷配平点数据库 |
| [南航，Wen 等，2023](https://doi.org/10.3390/aerospace10121001) | 对可预见故障用多模型切换，对难预测的效能损失用自适应控制。非线性全包线仿真，故障例子位于过渡后段 | 区分已知降额和未知效能损失，分别验证可控性与接管瞬态 |
| [南航，He 等，2025](https://doi.org/10.3390/aerospace12080684) | 用径向基函数网络调整自抗扰控制 ADRC 的 ESO 和 NLSEF 参数，研究四倾转无人机姿态抗扰 | 保留为研究对照，需评估在线改变参数后的边界和重复验证成本 |
| [西工大，2013](https://doi.org/10.4028/www.scientific.net/AMR.850-851.640) | 改进 BP 神经网络 PID，研究倾转过渡阶段，摘要报告仿真 | 有历史研究价值，未从该文核到载人飞行或目标芯片证据 |

以上论文只按可核验题名、作者单位和摘要描述试验层级。未把算法名称与不相关的飞控板配成装机组合。

## 2　欧洲

| 对象 | 处理器或系统 | 算法与证据级别 |
|---|---|---|
| Airbus 历史客机 | A320 ELAC 用 Motorola 68010、SEC 用 Intel 80186。早期 A330/340 PRIM 用 80386、SEC 用 80286。A380 PRIM 用 PowerPC 755、SEC 用 SHARC DSP | [IEEE CQR 2016 报告，第 3–5 页](https://cqr2016.ieee-cqr.org/06-ETR-RT16_Yeh.pdf)介绍指令与监控分通道、主动与待命切换。属于历史硬件与监控架构。报告明确未确认 A350 处理器更新，不能据此为 A350 填同一料号 |
| 英国 Vertical VX4 项目 | [与 Honeywell 的公告](https://vertical-aerospace.com/wp-content/uploads/2025/05/Vertical-Aerospace-Honeywell-expand-partnership-to-bring-VX4-eVTOL-to-market.pdf)写明紧凑型电传系统。Honeywell 为美国供应商 | [产品级公告](https://www.honeywell.com/us/en/press/2019/06/honeywell-unveils-compact-fly-by-wire-system-for-urban-air-vehic)描述三余度及锁步。具体 CPU、过渡控制律与最终批准构型未确认 |
| 德国航空航天中心 DLR | [Pollack 等，2019](https://doi.org/10.2514/6.2019-0130)，该题录未确认 CPU | 增量非线性动态逆 INDI 与伺服电流控制结合的控制律设计和试飞。研究控制律和执行机构动态之间的关系 |
| 荷兰代尔夫特理工大学 | [INDI 与角加速度预测](https://doi.org/10.2514/1.49978)及[稳定性分析](https://doi.org/10.2514/1.G003791) | 用测得的运动响应修正所需控制增量。对传感器和执行器时延、滤波相位以及局部控制效能估计敏感。适合对比模型误差较大的过渡点 |
| 瑞典 Bitcraze 公开科研平台 | [Crazyflie 2.1+](https://www.bitcraze.io/products/crazyflie-2-1-plus/) 主应用 MCU 为 STM32F405 | [控制器目录](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/sensor-to-control/controllers/)列有串级 PID、Mellinger、INDI 等可选实现。[状态估计目录](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/sensor-to-control/state_estimators/)列有互补滤波与 EKF。可用于同一平台的算法比较，不代表同时启用 |

**欧洲对 T6 的价值**　把 Airbus 的冗余管理与 DLR、代尔夫特的控制研究分开评审。前者回答哪条通道有权输出，后者回答该通道应该算出什么。历史 PowerPC 755 的使用经历不能转给 QorIQ P3041，更不能替代当前多核验证。

## 3　美国

| 对象 | 处理器或系统 | 算法与证据级别 |
|---|---|---|
| Boeing 777 | [Bartley，第 11 章 §11.4、11.6、11.8.1](https://helitavia.com/avionics/TheAvionicsHandbook_Cap_11.pdf)描述 3 台 PFC、每台 3 条计算通道、4 套 ACE。此处不推断处理器型号 | 俯仰控制采用 C\*U。C\* 将俯仰角速率与载荷因数结合，U 引入相对配平空速的速度稳定性。可参考巡航操纵品质设计，不能直接套用于悬停 |
| Collins Aerospace / Wind River | [民航多核平台论文](https://www.windriver.com/sites/default/files/2022-06/Collins%20Aerospace%20paper.pdf)记录从 P3041 转向 T2080 | 是美国航电企业公开的多核平台取证路径研究。未据此证明具体飞机全权限主控使用 T2080 |
| NASA Langley，升力加巡航构型 | [统一控制与广义控制分配](https://ntrs.nasa.gov/citations/20205003015)，未指明量产 FCC | 用鲁棒最优设计生成执行器权重，以仿射广义逆进行控制分配。值得比较多操纵面在不同动压下的分工。T6 的推进器旋转方向会随倾角改变，控制效能矩阵必须重建 |
| NASA Langley，自适应增强 | [L1 Adaptive Control Augmentation](https://ntrs.nasa.gov/citations/20220017506) | 配平点线性基线控制与分配，加 L1 自适应增强。公开结果为仿真，考察未建模动态、效能下降和时变扰动 |
| NASA 收录的有人通航机试飞 | [2026 年报告](https://ntrs.nasa.gov/citations/20260003488)在机内装 Pixhawk Cube Orange。[PX4 同名板手册](https://docs.px4.io/main/en/flight_controller/cubepilot_cube_orange.html)列 STM32H753VI 和 STM32F103，报告未锁定板卡批次 | 实时估计气流角，与机翼测杆数据对照。试验设备搭载有人飞机只证明这项测量任务，不能推为主飞控 |
| 美国 ModalAI VOXL 2 | [平台资料](https://docs.px4.io/main/en/flight_controller/modalai_voxl_2.html)列 Qualcomm QRB5165，PX4 在传感器 DSP 上执行 | 适合研究感知计算和飞行控制共平台的资源隔离。不能据此推断已满足载人主控要求 |

**与 P3041 直接相关的加拿大旁证**　[CMC PU-3000 规格书第 2 页](https://cmcelectronics.ca/wp-content/uploads/2023/08/CMC-PU3000-23-009.pdf)明确列出 P3041、ARINC 653 与 Green Hills INTEGRITY-178 tuMP。[厂商公告](https://cmcelectronics.ca/cmc-electronics-obtains-certification-for-the-worlds-first-multicore-avionics-computer/)披露的是飞行指引系统 CAN-TSO 授权，符合 TSO-C198。保留其公开资料作为平台参考，单独核对获批配置和资料复用权。

## 4　落实到 T6 的开发选择

| 开发决策 | 建议基线 | 希望通过对比试验回答的问题 |
|---|---|---|
| 快速原型 | H753 类板卡搭配 PX4 做独立对照，保留上位机六自由度模型 | 对相同输入和时间戳，区分算法差异、驱动时延和传感器质量问题 |
| 自研控制器 | [TI TMS570LC4357](https://www.ti.com/product/TMS570LC4357) 为首选台架候选。锁步、ECC 和自检用于器件级诊断 | 代表性负载下能否满足时间、存储、总线及故障处置要求。未获得航空项目支持及勘误关闭证据前不冻结 |
| 多核对照 | [P3041 已标 End of Life](https://www.nxp.com/products/P3041)，保留 e500mc 软件验证。先询证 [T2080](https://www.nxp.com/products/T2080) 成熟模块及长期供货 | 是否有必要引入外部 DDR、多核干扰和更复杂的板级支持。需取得原厂和平台商的具体承诺 |
| 状态估计 | 主通道评估误差状态 EKF，备份评估独立的简化估计器 | 共用传感器偏差、时间错位、气动干扰和共同标定错误能否同时误导两套算法 |
| 主控制律 | 按空速、倾角和配平状态调度的模型跟踪或状态反馈。先建立显式、可回放的基线 | 在相同模型下与 INDI、ESO 抗扰对比，看过渡段跟踪、裕度、噪声放大、速率饱和和接管瞬态 |
| 控制分配 | 按有效推力、倾角、舵面效能和速率约束研究加权最小二乘或有界二次规划 | 先判别物理可行域，再比较求解时间、残差、指令连续性和无解时的处置。不能用求解器掩盖控制能力不足 |
| 独立备份 | 用结构更简单的控制律，按最低任务重新论证所需传感器、控制权限和分配能力 | 限推时两个备源是否仍各自有解，单一故障能否使其共同退出。只换芯片无法解决几何或算法共因 |

**试验排序**　先取得全重心范围的推力与力矩包线，再做悬停、过渡、巡航配平与线性化。主备使用相同的故障集和独立判据测试，记录指令与实际响应，最后在实板验证最坏执行时间和物理隔离。自适应、神经网络、在线优化都可以进入研究对照组，量产候选仍需能复核边界、时序和退化行为。

**本项目已验证范围**　V0.4 仅在合成悬停模型实现主备简化观测器、串级控制、主通道受限分配与备份固定混控。尚未实现上表中的全包线 EKF、增量动态逆、全包线调度或真机 I/O。一次限推试验中主控仍能工作，两条备份同时失去分配能力，随后再失去两路主源便停止仿真。对本项目而言，确定备份能接管哪些降额状态比提高主控峰值算力更紧迫。
