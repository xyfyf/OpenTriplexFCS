# OpenTriplexFCS

**面向载人 eVTOL、以适航标准为设计目标的开源三余度飞控研究平台**<br>
Open-source triplex flight control research for crewed eVTOL aircraft

[English](README.md) · [复现试验](docs/v011/Reproduce.zh-CN.md) · [工程评审](docs/v011/Review.zh-CN.md) · [商业 RTOS 接口](runtime/avionics/README.zh-CN.md) · [参与共建](CONTRIBUTING.md) · [GPL-3.0-or-later](LICENSE)

**v0.11 · 离线软件在环**　用 C11 跑通一段 138 秒的六倾转任务，从悬停、爬升、向前倾转到机翼承载巡航，再回转、下降并保持低空悬停。可以注入单站失效、空速同漂和时钟停滞，检查三路控制如何投票，在哪一帧失去可用的退出方案。

![合成标称任务的沿航迹速度与倾角。1,939 个场景中 265 个停算，其中 130 个缺少模型内退出路径](docs/v011/overview.zh-CN.svg)

**[下载双语交互评审页](https://raw.githubusercontent.com/xyfyf/OpenTriplexFCS/main/docs/v011/Review.html)**，保存为 HTML 后用浏览器打开。也可直接打开仓库中的 [Review.html](docs/v011/Review.html)。无需联网即可对比 33 条代表轨迹，查看共因、供电和两套 RTOS 主机接口，按编号或终止原因查找 [1,939 组试验](docs/v011/data/tilt.csv)。

> **仅限仿真研究。** 总体构型参考 [Joby JAS4-1 公开资料](https://www.govinfo.gov/content/pkg/FR-2024-03-08/pdf/2024-04690.pdf)。几何、气动、推进能力、控制律和失效数据均为本项目合成假设。未运行商业内核，未验证物理隔离、接地着陆或完整安全飞行包线，没有载人飞行、商业装机或适航批准。

## 从一条命令看到故障

[Windows x64 离线复算工具](tools/winlab11/README.zh-CN.md)将同一套 C 程序封装为中英文运行器。构建后，评审电脑无需安装 Python。可以先看 32 次快速演示，再执行 9,725 次分区检查。完整索引包含 12,048 次调用，其中包含需要保留的停算和漏检反例。

Linux 使用 CMake 3.20+、Ninja 和 GCC。Windows 见 [PowerShell 与 Zig 构建指南](docs/v011/Reproduce.zh-CN.md)。主程序无需厂商 SDK。

```sh
git clone https://github.com/xyfyf/OpenTriplexFCS.git
cd OpenTriplexFCS
b=../triplex-build
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=gcc
cmake --build "$b" --parallel 4
ctest --test-dir "$b" --output-on-failure -j 2
"$b/triplex_tilt" nominal --stride 10 > "$b/nominal.csv"
"$b/host_vxworks653" tilt_checked_pre
"$b/host_integrity178" tilt_checked_post
"$b/triplex_tilt" loss0 --onset 5 --summary
```

标称任务提交 27,600 帧，最高平均倾角 90°，巡航目标 62 m/s，最大高度误差约 0.247 m。最后一条命令**预期退出码为 3**。在 2,400 kg 模型爬升时失去 0 号站，1,003 帧后返回 `STOP / NO_EXIT`。增加 `--mass 2100` 可复现局部保持。进入保持或维持前飞后能否安全降落，仍需研究。

## 本版能验证什么

| 方向 | 已实现 | 值得复核的发现 |
|---|---|---|
| 商业 RTOS 接入 | [VxWorks 653 和 INTEGRITY-178 两套合成接口](runtime/avionics/README.zh-CN.md)，12 项 APEX 服务、双缓冲状态、代次、采样口、健康监控和双钟检查 | 92 + 93 个主机场景，另有 [110 组启动试验](docs/v011/portability/launch.csv)。提交前超时可以丢弃候选，提交后只能报告。尚缺供应商 SDK、BSP、真实调度与隔离证据。 |
| 导航和控制 | [五类设备驱动](engineering/sensors/drivers)、[15 状态误差滤波](engineering/sensors/frontend/nav15.c)、[倾转控制律](runtime/src/tilt_law11.c)、[约束分配](runtime/src/tilt_alloc11.c)、[六自由度模型](runtime/src/tilt_plant11.c) | 三条主通道共用代码和仿真环境。倾转任务尚未具备[旧版双备悬停](runtime/README.md)的全程等效能力。 |
| 共因与供电 | [高度与局部参考](runtime/src/pad11.c)、[832 组逻辑失联](docs/v011/data/outages.csv)、[1,860 套供电布线筛选](tools/common_power11.py) | 全部高度基准同漂时仍可无告警偏移约 1.032 m。五重心的单站失效静力分析显示，当前每站 7,000 N 的上限不足。 |
| 时序与数值 | [7,720 组延迟注入和跨平台回放](docs/v011/Portability.zh-CN.md) | 默认系统数学库的两套构建有 25 帧选通不同。启用有界回放后，两套主机在本次比较中 49,224,461 帧逐字节一致。 |

## 一起做可复核的开源载人飞控

欢迎中国、美国及其他地区的开发者、试验工程师、适航人员和研究者用中文或英文提交 [Issue](https://github.com/xyfyf/OpenTriplexFCS/issues) 或 [Pull Request](https://github.com/xyfyf/OpenTriplexFCS/pulls)。你可以从一条反例、一组边界测试、一条需求的独立复核或双语文档改进开始。请附可复现命令、编译器和预期行为。只提交有权公开的合成数据和原创材料。[贡献说明](CONTRIBUTING.md) · [私密问题报告](SECURITY.md)

- [50 条补充追溯](docs/v011/trace.csv)关联 [53 条拟议需求](runtime/TRACE.md)。[12 项保证关口](assurance/gates.zh-CN.csv)均开放，[13 项实板与安装试验](assurance/hil_cases.zh-CN.csv)均未执行。
- [中国、美国、欧洲的审定依据](assurance/Basis.zh-CN.md) · [实板与半实物试验计划](assurance/Bench.zh-CN.md) · [官方来源](assurance/sources.csv)。
- [概念架构](docs/references/Architecture.zh-CN.md) · [商业飞控硬件对标](docs/references/Commercial-FCC.zh-CN.md) · [中美欧芯片与算法调查](docs/references/Regional-Review.zh-CN.md)。TMS570LC4357 和 QorIQ P3041 保留为候选。
- [历史 v0.9 回归](engineering/README.zh-CN.md) · [历史查看器](Demo.zh-CN.html) · [台架档案检查](bench/README.zh-CN.md)。历史 810 次试验单独计数。

原创代码与文档按 [GNU GPL 第 3 版或任何后续版本](LICENSE)发布，不提供担保。允许按许可商业使用，分发受覆盖作品须履行相应的源码和许可义务。第三方组件保留原许可。详见[许可与来源](NOTICE.md)。
