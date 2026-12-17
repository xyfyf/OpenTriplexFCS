# 多余度飞控仿真底座与开源路线

[English](Simulation-Ecosystem.md) · [运行公共场景](../../simulation/README.zh-CN.md)

OpenTriplexFCS 的目标是成为载人 eVTOL 多余度飞控的开放仿真参考工程。项目可以在没有实物设备的情况下持续开发、回放和评审。第三方若将来在载人机型中采用这些成果，装机、符合性及试航证据由相应整机审定项目建立。

## 向成熟项目学什么

| 对标 | 成熟项目提供的底座 | 对本项目的要求 |
| --- | --- | --- |
| PX4 | 飞行控制模块、设备驱动和 uORB 消息总线。内部仿真和 Gazebo 可提供不同精度的闭环，支持锁步和无图形运行。 | 定义飞控与动力学之间的状态、坐标系、单位和时间协议。保留快速内置模型，再接独立动力学实现。 |
| ArduPilot | 仿真运行同一套飞控 C++ 代码，动力学可替换。AutoTest 将飞行行为和故障回归组织成可在本地及持续集成重复执行的用例。 | 新故障场景通过数据文件贡献。把预期、逐帧记录、提交编号与可重跑命令连在一起。 |
| GitHub | 星标用于关注和查找项目。活跃项目由源码、文档、问题反馈、审查制度和版本发布共同支撑。 | 用外部复现、首次贡献成功率、问题得到验证的时间、回归稳定性和独立评审作为维护指标。 |

[PX4 架构](https://docs.px4.io/main/en/concept/architecture) · [PX4 仿真](https://docs.px4.io/main/en/simulation/) · [ArduPilot SITL](https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html) · [ArduPilot AutoTest](https://ardupilot.org/dev/docs/the-ardupilot-autotest-framework.html) · [GitHub 星标说明](https://docs.github.com/en/get-started/exploring-projects-on-github/saving-repositories-with-stars)

这两个项目的公开仿真与开发资料可以验证工程实践。载人机型对某一版本和构型的适航认可应查对应机型及批准文件。

## 现在具备什么，还差什么

| 底座 | 已有能力 | 下一项可验收工作 |
| --- | --- | --- |
| 公共仿真入口 | 六自由度闭环、统一 JSON 场景、合成故障组合、逐帧检查和自动回归。 | 让独立贡献者从干净环境复现一个反例，提交最小用例并通过 CI。维护场景格式、接口版本和可重放发布包。 |
| 三通道与时间 | 三条逻辑导航和控制链、双路径、十个接收端、共因故障及提交检查。它们共用一个仿真进程。 | 分离三个虚拟通道、每个接收端和时间源。分别注入漂移、暂停、重启、迟到和不一致视图。检查接收端能各自验证的条件。 |
| 动力学与控制 | 六倾转悬停、双向转换、巡航、返航和低空悬停；低空失站 `NO_EXIT` 已复现。 | 定义稳定的模型协议，用独立模型交叉核对包线，逐步覆盖滑流、动态失速、地效、接地、复飞和故障后可达性。 |
| 指令、分区与外设 | Cortex‑R5/e500mc 指令回放、合成 APEX 服务、RTL 和电路模型。 | 从选定任务扩展到可重复的启动和虚拟机外设模型。逐项列出时钟、定时器、MMIO、中断、DMA、复位及故障覆盖范围。 |
| 证据与社区 | 开放源码、双语指南、反例记录、基础 CI 和安全报告入口。 | 发布带接口版本和变更日志的仿真版本。公开可复跑的分项结果，留下独立复核记录及待查的反例。 |

建议优先补齐两个互相检验的闭环。一个让各虚拟通道可以独立推进并隔离故障，另一个让独立动力学模型可以复现同一故障输入。用它们追查低空失站时可用力矩、能量与退出路径；如果在有效模型边界内仍然不可达，要保留失败并明确构型和飞行条件的限制。

## 仿真与工程保证的界线

软件在环可复现算法、接口和可观察故障。指令仿真可检查目标编译和所选指令的行为。外设、RTOS、逻辑及电路仿真的结论取决于各模型的覆盖范围。仿真执行耗时无法证明真实计算机的最坏执行时间。物理独立性、环境鉴定、飞机飞行品质和符合性审查继续作为开放项记录。

[中国民航局动力提升航空器标准](https://www.caac.gov.cn/XXGK/XXGK/GFXWJ/202602/P020260226344192407264.pdf) · [FAA AC 20-115D](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_20-115D.pdf) · [EASA SC-VTOL](https://www.easa.europa.eu/en/document-library/product-certification-consultations/special-condition-vtol) · [项目工程关口](../../assurance/gates.zh-CN.csv)
