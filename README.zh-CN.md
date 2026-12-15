# OpenTriplexFCS

**面向载人 eVTOL、以适航标准为设计目标的开源三余度飞控研究平台**<br>
Open-source triplex flight control research for crewed eVTOL aircraft

[English](README.md) · [编译指南](runtime/CMAKE.md) · [运行场景](runtime/README.md) · [需求追溯](runtime/TRACE.md) · [参与共建](CONTRIBUTING.md) · [GPL-3.0-or-later](LICENSE)

**v0.10 · 软件在环研究**<br>
三条通道投票一致，飞机还会偏离目标吗？会。你可以在本地复现这个反例，接入备份高度观测，再观察两路备份也失效后的风险。

欢迎中国、美国及世界各地的工程师、研究者和学生用中文或英文参与。一个能复现的反例、一项需求的独立审查、一段测试代码，都能帮助我们共建开源载人飞控生态。[从第一个贡献开始](CONTRIBUTING.md)。

> **用途与限制**<br>
> 所有指令只进入六个垂直推力站的近悬停合成模型。三主双备共用一台主机，尚无物理隔离、实机作动接口、经验证的机载实时操作系统集成或飞行批准。[53 条拟议需求](runtime/trace.csv)和[12 项产品关口](assurance/gates.zh-CN.csv)全部开放，[13 项硬件与安装试验](assurance/hil_cases.zh-CN.csv)均未执行。

## 先用两组试验复现高度共因偏差

以下命令适用于装有 CMake 3.20+、Ninja 和 Clang 的 Linux 主机。Windows 可按[双语指南](runtime/CMAKE.md)使用 Zig 0.13.0。C 主程序无需下载运行时依赖。

```sh
git clone https://github.com/xyfyf/OpenTriplexFCS.git
cd OpenTriplexFCS
cmake -S . -B ../triplex-build -G Ninja -DCMAKE_C_COMPILER=clang -DCMAKE_BUILD_TYPE=Release
cmake --build ../triplex-build --parallel 4
ctest --test-dir ../triplex-build --output-on-failure
../triplex-build/triplex_sil bias > ../backup-available.csv
../triplex-build/triplex_sil common > ../backup-lost.csv
```

在第 1 秒，让两路导航位置估计和高度监控值一起向下偏移 1 米。`bias` 场景下，两个备份估计相互一致，系统转入备份悬停。`common` 场景下，两路备份同时不可用，两路错误的主通道估计仍能相互支持，模型最高爬升约 **1.08 米**。CSV 采用**向下为正**的坐标，图中高度向上为正。

![两路备份可用和丢失时的高度变化](docs/bias.svg)

[场景定义](runtime/cli.c) · [数据检查](tools/scenarios.py) · [绘图代码](tools/plot.py) · [试验结果与限制](runtime/RESULTS.md)

## 当前可运行的模块

| 方向 | 实现 | 可以核查的内容 |
|---|---|---|
| 原始传感器与导航 | [五类设备驱动](engineering/sensors/drivers) · [寄存器仿真](runtime/src/observe10.c) · [15 状态误差滤波器](engineering/sensors/frontend/nav15.c) | SPI、I²C、UBX、标定、协方差、延迟更新与断流 |
| 控制律和分配 | [位置、速度、四元数姿态与角速率控制](runtime/src/control10.c) · [约束分配器](engineering/flight/allocator.c) | 指令限幅、抗积分饱和、六路推力、残差与饱和 |
| 三主两备 | [多数判定与接管](runtime/src/triplex10.c) · [备份观测器和控制律](runtime/src/backup10.c) | 整组指令一致性、隔离观察、恢复和备份锁定 |
| 监控和端点 | [分区功率、倾转与空地监控](runtime/src/guards10.c) · [六个虚拟端点](runtime/src/endpoint10.c) | 故障注入、许可、时效、回滚和模拟回读 |
| 调度和启动 | [静态周期执行器](runtime/CYCLIC.md) · [APEX 接口契约](runtime/avionics/README.md) · [参数双槽](runtime/LOAD.md) | 5 ms 帧、100 ms 主周期、超期故障和配置恢复 |
| 包线边界 | [C 六自由度模型](runtime/src/plant10.c) · [过渡退出检查](runtime/TRANSITION.md) | 缺少已验证气动数据时拒绝过渡。目前不涵盖动态倾转与着陆。 |

早期构型参考公开的六推进器机型资料。几何、动力学、传感器误差和功率均为合成假设。未获得任何机厂背书，不声称掌握其专有设计或具备同等性能。

## 工程保证和版本沿革

- [当前程序](runtime/README.md)和[53 条需求追溯](runtime/TRACE.md)将研究假设、实现、测试和待补的机型证据逐项对照。
- [中美欧适用性](assurance/Basis.zh-CN.md)、[实板及半实物计划](assurance/Bench.zh-CN.md)和[官方来源](assurance/sources.csv)。VxWorks 653、INTEGRITY-178 是待评估平台，仓库不含供应商 SDK 或板级支持包。
- [V0.9 历史回归](engineering/README.zh-CN.md)、[离线查看器](Demo.zh-CN.html)和[台架档案检查](bench/README.zh-CN.md)。下载后在本地浏览器打开 HTML，其中 810 次试验属于旧控制器，不能算入本版。
- [概念架构](docs/references/Architecture.zh-CN.md) · [商业硬件对标](docs/references/Commercial-FCC.zh-CN.md) · [中美欧芯片和算法调查](docs/references/Regional-Review.zh-CN.md)。引文编号在各报告内独立使用，量产处理器尚未选定。

## 许可和协作

本项目原创代码与文档采用 [GNU GPL 第 3 版或任何后续版本](LICENSE)，不提供担保。允许依许可条款商业使用，分发受许可覆盖的作品须履行相应源码和许可义务。第三方依赖与引用材料保留各自许可。详见[第三方说明](NOTICE.md)及[私密问题报告](SECURITY.md)。
