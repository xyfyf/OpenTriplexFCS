# 全仿真开发入口

[English](README.md) · [底座与社区路线](../docs/references/Simulation-Ecosystem.zh-CN.md)

从源码运行六倾转飞机、三条逻辑通道和十个接收端。用 JSON 组合故障、声明预期并复核逐帧结果。快速回归只需 C11 编译器、CMake 和 Python 3.10+ 标准库。

## 运行公开场景

在仓库根目录运行。示例使用 Ninja，Linux 和 Windows 使用同一个 Python 入口。

```sh
cmake -S . -B ../ot-sim -G Ninja -DCMAKE_BUILD_TYPE=Release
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

Python 检查器从故障表和 C 仿真的发送许可记录独立推导十个接收端的来源集合，并核对收包计数、投票来源、提交和检查点。发送许可属于被观测数据，候选指令值与飞机模型的物理真实性需另行验证。

## 相关仿真层

- **主机闭环**　[已有六自由度、导航和链路仿真](../docs/v012/Guide.zh-CN.md)。
- **分区服务**　[APEX 主机替身](../runtime/avionics/README.zh-CN.md)覆盖启动、采样、超时和提交。
- **处理器指令**　[Cortex‑R5 和 e500mc 回放](../engineering/README.zh-CN.md)覆盖选定程序、大端 ABI 及序列化。
- **逻辑和电路**　[KiCad、RTL 和无源电路检查](../hardware/README.zh-CN.md)。

公共场景使用合成时间。实物环境、最坏执行时间和机型装机符合性仍需各自适用的独立证据。
