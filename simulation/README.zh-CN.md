# 全仿真开发入口

[English](README.md) · [底座与社区路线](../docs/references/Simulation-Ecosystem.zh-CN.md)

使用新建的默认 CMake 目录开发[24 维估计和角速度控制](../docs/Algorithms.zh-CN.md)。[独立飞控库](../docs/Flight-Control.zh-CN.md)可以直接接收传感器估计值。下方实验室命令固定采用 15-P，以复现封存的 v0.12 工况。

从源码运行六倾转飞机、三条逻辑通道和十个接收端。用 JSON 组合故障、声明预期并复核逐帧结果。快速回归只需 C++20 编译器、CMake 和 Python 3.10+ 标准库。

## 一条命令打开实验室

用 CMake 3.20+、Ninja、Python 3.10+ 和 C++20 编译器，从仓库根目录运行[实验室入口](lab.py)。若系统的 Python 命令为 `python` 或 `py -3`，可替换 `python3`。

```sh
python3 -B simulation/lab.py --out ../triplex-lab
```

在浏览器里打开 `../triplex-lab/review/index.html`。先选择“推进站选源分歧”，切换到第 200 帧，再看“舵面端选源分歧”。在“低空失站”里点击三条诊断色带，可比较推力请求接近边界、分配残差超阈和机体越界的先后。

- 默认构建 `triplex_node` 并运行 38 个短场景。加 `--full` 运行 42 个场景，包括四条 138 秒倾转任务。输出目录必须在仓库外且尚未创建。已安装 Zig 的 Windows 用户可加 `--zig zig` 或指定 `zig.exe` 的完整路径。
- 可用 `--build ../ot-host` 复用已有构建。加 `--from-run ../triplex-lab/records` 可从已有结果重新核验并生成报告。必须指定原构建和相同的 `--full` 选项，并另选新的 `--out` 目录。
- 入口核对记录、危险场景和四项力矩对照。新建实验室还会用选定的引擎[逐帧重放三条通道](distributed/replay_lanes.py)。`--from-run` 核对记录时不会启动该引擎。它拒绝输入链接，并在生成本地目录前检查文件是否变化。完整运行数据约 687 MiB，保存在 `records` 下。构建、记录和回放均留在本地。

打开 `review/compare.html` 可同步比较 9 组实验。选第一组并跳到第 282 帧，观察增加第二个时间窗口后，报警掩码、实际用到的测量和飞机高度各有什么变化。

## 选择要验证的问题

| 问题 | 可执行入口 | 检查结果 |
|---|---|---|
| 平衡偏航力矩会怎样影响升力？ | [偏航与升力边界](authority/Yaw.zh-CN.md) | 检查 30 种重心和失站组合的可行域与边界证书 |
| 失站处置会让后果更严重吗？ | [失站下降对照](descent/README.zh-CN.md) | 运行 29 或 339 个合成场景，对照确认、限幅、缺票与机体运动 |
| 短暂失推后能恢复吗？ | [降额与恢复试验](descent/Recovery.zh-CN.md) | 逐帧比较 62 或 290 个场景中的确认、误判、垂速备份与实际请求 |
| 虚拟处理器与主机一致吗？ | [失站判据](peripheral/Loss.zh-CN.md)和[垂速备份](peripheral/Rate.zh-CN.md) | 在大端 Cortex-R5F 指令仿真中运行局部 C++ 函数，核对主机轨迹 |
| 十端各自表决时，飞机实际收到哪条指令？ | [分布式闭环](distributed/README.zh-CN.md) | 38 个短场景和四条完整任务，重建报文、票组、保持和分配残差 |
| 包龄合格还能错过表决吗？ | [物理截止与恢复](distributed/Timing.zh-CN.md) | 在 `review/timing.html` 第 200–203 帧同时查看五组结果 |
| 速差能判定哪个来源有故障吗？ | [可观测性](observability/README.zh-CN.md) | 复现观测歧义，查看收紧门槛后的误警与漏检 |
| 两套构建结果一致吗？ | [跨平台逐帧比较](comparison/README.zh-CN.md) | 检查 94 个精确字段与 10 项实数误差 |
| 两组高度源同时漂移会怎样？ | [位置、垂速与惯性核对](distributed/Height.zh-CN.md) | 在同样的故障下，比较异常检测、测量替代与轨迹变化 |
| 悬停时还剩多少控制储备？ | [静态控制余度](authority/README.zh-CN.md) | 比较失站后配平、逐轴以及三轴同时要求力矩时的推力上限 |
| 拒绝指令后飞机往哪里运动？ | [拒绝后续算](continuation/README.zh-CN.md) | 三个终止前缀，各比较三种开环假设 |
| 失效时刻会改变控制策略的优劣吗？ | [爬升失站扫描](sensitivity/README.zh-CN.md) | 比较 13 个起点的穿越时间及下沉速度 |
| 推力反馈迟到会误报健康站吗？ | [离线失站诊断](feedback/README.zh-CN.md) | 将新鲜、迟到、冻结或时标错误的回读与本通道提案对照 |
| 能独立核对数值结果吗？ | [动力学复算](reference/README.zh-CN.md) | 单步与 100 步窗口，另算局部选源对力矩的影响 |
| 过期数据在什么时刻漏过检查？ | [处理器轮询](peripheral/README.zh-CN.md)和[合成中断](peripheral/IRQ.zh-CN.md) | 9 个轮询、22 个中断与 17 个回读实验，区分任务判决和实际接收 |
| 怎样复查一帧并追溯到危险假设？ | [离线回放](viewer/README.zh-CN.md)和[系统安全评审](../assurance/simulation/README.zh-CN.md) | 按端点定位首帧，检查两个仿真层各自的证据与局限 |

下文的六个场景使用原有集中提交规则。若要研究有分歧时各端继续执行的后果，选择上表第一行。两套入口的 JSON 格式、终止条件和回执各自独立。

## 运行六个集中提交场景

在仓库根目录运行。示例使用 Ninja，Linux 和 Windows 使用同一个 Python 入口。

```sh
cmake -S . -B ../ot-sim -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-sim --target triplex_scenario
python -B simulation/run.py --build ../ot-sim --out ../ot-sim-run
```

用 `--case simulation/scenarios/combined-split.json` 选取单个场景。可重复使用 `--case`。输出目录应是新目录。每个场景保存原始 JSON、完整 CSV、标准错误和 JSON 回执。回执对场景、执行文件和原始轨迹计算 SHA-256，并提供统一为 LF 换行后的轨迹摘要，方便跨平台比较。意外结果也保留原始记录。预期中的停算可通过回归检查，风险仍保留在仿真结果中。

## 增加场景

复制[组合链路分歧](scenarios/combined-split.json)并修改编号、帧数、事件和检查点。帧从 0 开始。事件区间为 `[start, end)`。同类并发事件的掩码按位合并。区间结束时撤销注入，恢复和重入仍按飞控逻辑执行。

| 事件 | 额外字段 | 行为 |
| --- | --- | --- |
| `imu-drop` | `lanes` | 虚拟惯导读取失败 |
| `path-drop` | `lanes`、`path` | 指定路径抑制这些来源的消息副本 |
| `receiver-cut` | `lanes`、`path`、`receiver` | 只抑制指定接收端的副本 |
| `monitor-veto` | `lanes` | 模拟监控器撤销发送许可 |
| `station-loss` | `stations` | 模拟指定推进站失效 |

`lanes` 是 1 到 7 的位掩码，最低位对应 P1。`stations` 是 1 到 63 的位掩码，最低位对应推进站 0。路径为 `a` 或 `b`，接收端从 0 到 9。单个场景最多 27,600 帧和 128 个事件。`expect` 给出提交帧数、终止阶段、飞行原因及关键帧上应满足的 CSV 字段。

Python 检查器从故障表和 C++ 仿真的发送许可记录独立推导十个接收端的来源集合，并核对收包计数、投票来源、提交和检查点。发送许可属于被观测数据，候选指令值与飞机模型的物理真实性需另行验证。

## 相关仿真层

- **主机闭环**　[已有六自由度、导航和链路仿真](../docs/v012/Guide.zh-CN.md)。
- **分区服务**　[APEX 主机替身](../runtime/avionics/README.zh-CN.md)覆盖启动、采样、超时和提交。
- **处理器指令**　[Cortex‑R5 和 e500mc 回放](../engineering/README.zh-CN.md)覆盖选定程序、大端 ABI 及序列化。
- **逻辑和电路**　[KiCad、RTL 和无源电路检查](../hardware/README.zh-CN.md)。

公共场景使用合成时间。实物环境、最坏执行时间和机型装机符合性仍需各自适用的独立证据。
