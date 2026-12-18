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
| 三通道与时间 | [三条控制通道和十个接收端各用独立进程](../../simulation/distributed/README.zh-CN.md)，支持双路径、漂移、冷启动、迟到和不同选源。共用仿真调度器。 | 让每端独立决定截止时间，加入时钟停振。验证保持到期、延迟重启与授权冲突，保留混合指令反例。 |
| 导航与共因 | [共同漂移、连续故障](../../simulation/distributed/Height.zh-CN.md)、同步对照和[通道精确重放](../../simulation/distributed/replay_lanes.py)。报警后机体轨迹仍可能没有改变。 | 用独立误差模型核对共同标定、时钟与传感器假设，寻找会误否决或让错误提案全票通过的故障序列。 |
| 动力学与控制 | 六倾转悬停和转换、[拒绝后续算](../../simulation/continuation/README.zh-CN.md)、[独立数值积分](../../simulation/reference/README.zh-CN.md)、[13 对失站时刻对照](../../simulation/sensitivity/README.zh-CN.md)、[三轴静力储备](../../simulation/authority/README.zh-CN.md)与[按时标对齐推力反馈](../../simulation/feedback/README.zh-CN.md)。 | 改变几何、质量、功率和重心。以独立来源的气动模型比较不对称失效，覆盖滑流、地效、接地和动态退出。 |
| 指令、分区与外设 | Cortex-R5/e500mc 回放、[虚拟启动](../../simulation/peripheral/README.zh-CN.md)、[合成中断与回读](../../simulation/peripheral/IRQ.zh-CN.md)、DMA、APEX 主机替身、RTL 和电路。 | 可信外观的错误确认仍可能通过。检查身份与编号复用、接收结果未知、分区与外设按不同顺序重启。 |
| 证据与社区 | [一键实验室](../../simulation/lab.py)、[双语离线回放](../../simulation/viewer/README.zh-CN.md)、[危险追溯](../../assurance/simulation/README.zh-CN.md)、CI 与[发布预检](../../tools/publication/README.zh-CN.md)。 | 记录独立复现，变更基线前复审反例，随版本公开接口变化。 |

## 下一步如何验收

1. **推进和控制。** 2,400 kg 下失去 0 号站，当前构型的三轴静力配平不足以维持悬停。替代方案要写明改动的假设，先核对力与力矩可行性，再验证瞬态载荷、离地间隙和能源直到明确的任务终点。原失败保留在 CI。
2. **共同原因。** 保留三票一致的错误估计、40 mm/s 漂移漏检和相差一帧导致第二次故障处置变化的反例。新选源策略都要报告漏警、误隔离、首个受影响帧和实际运动，并与去掉前次故障的相同输入对照。
3. **指令交付。** 每项恢复策略都比较最长保持时间、错误重入、交付力矩与可用票数损失，至少包含两个接收端看到相同现象、实际成因不同的场景。
4. **外部评审。** 先提供最小公开输入、执行命令和失败测试，结论变化前由另一人复现。可用中文或英文按[贡献指南](../../CONTRIBUTING.md)报告证据缺口。

高校团队可比较独立模型，平台工程师可开发虚拟设备和时序模型。企业评估复用时需核查 GPL 分发义务和数据权利。受限 SDK 和运营资料留在各自受控环境中。

## 仿真与工程保证的界线

软件在环可复现算法、接口和可观察故障。指令仿真可检查目标编译和所选指令的行为。外设、RTOS、逻辑及电路仿真的结论取决于各模型的覆盖范围。仿真执行耗时无法证明真实计算机的最坏执行时间。物理独立性、环境鉴定、飞机飞行品质和符合性审查继续作为开放项记录。

[中国民航局动力提升航空器标准](https://www.caac.gov.cn/XXGK/XXGK/GFXWJ/202602/P020260226344192407264.pdf) · [FAA AC 20-115D](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_20-115D.pdf) · [EASA SC-VTOL](https://www.easa.europa.eu/en/document-library/product-certification-consultations/special-condition-vtol) · [项目工程关口](../../assurance/gates.zh-CN.csv)
