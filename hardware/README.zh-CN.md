# 飞控计算机台架硬件

[English](README.md) · [首页](../README.zh-CN.md) · [控制流程](../docs/v012/Guide.zh-CN.md) · [故障试验](../docs/v012/Results.zh-CN.md) · [适航工作](../docs/v012/Assurance.zh-CN.md)

**设计状态。** v0.12 提供单通道台架接口的四张 KiCad 9 原理图、一张传感器转接板 PCB、器件表、引脚表和可执行的许可逻辑模型。三通道组合目前只在软件中运行。处理器、独立监控模块、物理收发器、外接传感器模块和隔离电源仍需选型与验证。没有完整飞控计算机 PCB、生产放行或上电记录。

![Sense 传感器转接板裸板渲染](../docs/v012/Sense.png)

*Sense 两层通孔转接板的 KiCad 渲染。图中没有实装器件。*

## 从接口看设计

| 工程 | 本次设计内容 | 需要另行实现或确认 |
|---|---|---|
| [Link](kicad/Link.kicad_sch) | 限流 24 V 台架输入、3.3 V 降压、慢看门狗、发送许可、隔离诊断串口。J2 对 Lane J3。 | 输入瞬态、保护配合、环路稳定、温升、主机端独立供电和断电反灌。 |
| [Lane](kicad/Lane.kicad_sch) | 计算模块 COM、监控模块 MON、外部时窗模块的边界。J10/J11 和 J20/J21 为 A/B 两路模块接口。 | 模块内部、时钟源及跨时钟域设计、总线收发器、末级独立禁止与回读。与 Link 共参考地。 |
| [Sense](kicad/Sense.kicad_sch) · [PCB](kicad/Sense.kicad_pcb) | SPI 惯性模块、串口 GNSS、共用 I²C 辅助设备和单独的观测通路。 | 模块电平、启动顺序、线束、磁干扰、气路、采样同步、参考仪表的真实性和独立性。 |
| [Branch](kicad/Branch.kicad_sch) | 用三套外部 I²C 控制器接口和独立正电源代替 Sense 的 J5 至 J7，共地。 | 仅有原理图。须核查多路限流、供电耦合、地故障、I/O 回灌及共用处理器。 |

按 [BOM](kicad/bom.csv) 的 `board,ref` 和[逐针连接表](kicad/pins.csv)查找器件。四图合计 168 个位号、457 个连接点、102 个图内网络。Branch 是替代方案，不能把四图总数当作整机装配数量。每图在 KiCad 中打开对应 `.kicad_pro`。符号、封装与库表均随项目提供。只有 Sense 有板图，尺寸 132.08 × 83.82 mm，标称厚度 1.6 mm，36 个封装、81 个焊盘、65 段走线和两个背面参考地铺铜区。两个参考区之间的设计间隔 7.62 mm 不能直接换算成额定隔离电压。

| Sense 接口 | 从 1 脚开始的信号 | 对应软件 |
|---|---|---|
| J1 / J2 | J1 为 3V3、GND。J2 为 SCK、MOSI、MISO、CS_N、SDA、SCL、GNSS_RX、GND | [主机总线替身](../runtime/src/observe10.cpp)。J2 无正电源脚。 |
| J3 | 3V3、IMU_SCK、IMU_SDI、MISO、IMU_CS_N、GND | [ICM-42688-P](../engineering/sensors/drivers/icm42688p.cpp) |
| J4 | GNSS_TX、GND。接收机独立供电。 | [UBX 字节解析](../engineering/sensors/drivers/ubx_nav.cpp) |
| J5 / J6 / J7 | 3V3、SDA、SCL、GND。七位地址依次 0x76、0x1E、0x28。 | [BMP280](../engineering/sensors/drivers/bmp280.cpp)、[LIS3MDL](../engineering/sensors/drivers/lis3mdl.cpp)、[MS4525DO](../engineering/sensors/drivers/ms4525do.cpp) |
| J8 / J9 | W_CLK、W_DATA、W_CS_N、W_GND。独立参考区仅连接观测适配器和 MON。 | [垂向观测模型](../runtime/src/vertical11.cpp)只生成模拟量。外部协议未定。 |

## 电气筛选

[计算脚本](analysis/levels.py)直接读取图纸 BOM。[630 组结果](analysis/corners.csv)包括旧值、试选值和现图值。独立用 ngspice 42 对同一批理想无源网络复算，最大差约 0.50 µV 与 0.0051 ns。下表限制均为项目的初步筛选条件，不能替代器件全温区规格、瞬态仿真或测量。

| 问题 | 观察和处置 |
|---|---|
| 电源正常、看门狗信号在拔线后是否仍为高 | 在 0 至 50 µA 假定漏电下，原 10 kΩ / 47 kΩ 与试选 4.7 kΩ / 18 kΩ 的断开电压最高 2.374 V 和 0.909 V。现图使用 3.9 kΩ / 13 kΩ，断开最高 0.657 V，释放最低 2.146 V。电源正常输出的 165 Ω 模型不能代表看门狗的全温区低电平。 |
| 许可线释放是否足够快 | 在 50 至 400 pF 下，10 kΩ 试选下拉有 24/120 组超过 5 µs。改成 5.6 kΩ 后，降至 0.8 V 最慢约 4.205 µs。 |
| I²C 上升时间 | 2.2 kΩ 上拉、30% 至 70% 幅度，30 组中 **12 组超过 300 ns**，均在 200 或 400 pF。此次离散筛选仅 50、100、150 pF 通过。须计入模块自带上拉、线束和探头，实测上升时间、灌电流及低电平。 |
| 降压电源 | 单独的 96 组理想连续导通估算为 3.261 至 3.369 V，电感纹波峰峰值 0.220 至 0.500 A。须验证限流、饱和、实际电容、散热与环路。此项没有使用开关电源厂商模型。 |

器件核对入口为 TI 的 [LMR36510](https://www.ti.com/lit/ds/symlink/lmr36510.pdf)、[TPS3431](https://www.ti.com/lit/ds/symlink/tps3431.pdf)、[SN74LVC1G08](https://www.ti.com/lit/ds/symlink/sn74lvc1g08.pdf)、[SN74LVC1G126](https://www.ti.com/lit/ds/symlink/sn74lvc1g126.pdf) 和 [ISO7721](https://www.ti.com/lit/ds/symlink/iso7721.pdf)。TPS3431 的 CWD 通过 10 kΩ 接 VDD、SET1 为高，超时范围 170 至 230 ms，典型 200 ms。这个器件只能做慢监控，无法保障单帧 5 ms 截止期。

## 许可与传输

- [监控 RTL](logic/guard12.v)和 [C++20 模型](logic/guard12.cpp)模拟两个时钟域。每个 5 ms 周期划为 50 个假定 100 µs 时隙。完成信号在 2 至 31 槽内翻转一次。两路门控均满足时，32 至 34 槽可许可。复位后需先观察 ARM 低、再观察高。丢失一个时钟可能由另一个通路限制许可。两个时钟同时在高电平许可时冻结是保留的反例。
- [对照脚本](logic/verify.py)核对参考向量与 RTL 及综合后仿真输出。迁移至 C++20 前的 C 版存档记录中，269,917 个向量均逐项一致。Yosys 对局部断言做 107 周期有界检查和归纳，并检查组合逻辑。人为引入 B 路请求接错会被检出。没有物理时序、亚稳态、异步复位释放、毛刺或共源时钟独立性证据。
- [OT12](sil/transport12.cpp) 是内存消息格式。每包 272 B，含 20 B 大端头、31 个 binary64 和 4 B CRC-32C。核查源、路径、代次、帧号、发送及到达时间，接受时窗为 [3,200, 3,500) µs，最大消息年龄 200 µs。两个副本内容冲突就排除该源。CRC 不提供身份认证。外层 APEX 计时与此处使用不同的合成时间轴。
- 标称每帧按三源、两路、十个目的端计 60 份接收副本。没有实际串行化、交换排队或收发器时延。单包 2,176 bit，若一个出口须在 200 µs 内依次发完三份单播，仅载荷就需 32.64 Mbit/s。物理架构、组播、协议开销和余量必须单独预算。

## 传输排队的 480 个反例与对照

[triplex_wire](analysis/wire12.cpp) 每次用同一个标称首帧，把不同副本的排队延迟送入 `b12_step` 进行实际编码、接收、表决与提交。[独立计算](analysis/network.py)用有理数逐个推进队列，核对[全部记录](analysis/delivery.csv)。这些时序组合单独运行，未改变原有 42 个长任务的固定延迟。

假设三路同时在 3,200 µs 放行，A/B 并行，每条路径有三条并行入口。一次传输按 272 B 加 42 B 开销计，含前导、带标签的帧头、校验及保留间隔。整帧存储后转发。每份副本的年龄为固定延迟加入口一次、出口排到本包为止的序列化时间及前排负载占用，最后向上取整到 µs。考察 10、50、100、250 和 1,000 Mbit/s，固定延迟 10、100、110 µs，前排负载 0、1,200、1,542、3,084 B。十个并发出口或一个串行复制队列各测试同序双路、B 路逆序、仅 A 路和仅端 9 增加前排负载。

| 100 Mbit/s 示例 | 最慢副本年龄 | 接收端结果 |
|---|---:|---|
| 并发出口，同序，无前排负载，固定 10 µs | 111 µs | 十端三票 |
| 串行复制，同序，无前排负载，固定 10 µs | 789 µs | 仅端 0、1 有票，`NO_PAIR` |
| 并发出口，同序，仅端 9 前排 1,200 B，固定 10 µs | 207 µs | 端 9 两票，其余三票，`SPLIT` |
| 并发出口，同序，无前排负载，固定 100 µs | 201 µs | 每端仅 P1、P2，仍可提交 |
| 同上但 B 路逆序 | 201 µs | 每端两路合并后有三个来源，共 20 份迟到副本 |

480 项中 148 项提交，327 项至少一端无相容对，5 项各端可投票但意见不同。该分布取决于选取的离散条件。逆序策略不能保证任一路丢失后的完整性。模型没有突发流量反馈、重传、真实交换设备、实测时钟或最坏情况调度证明。

## 复核与变更

从仓库根目录执行。前五条只用 Python 3.12，后续需 KiCad 9 CLI、ngspice、GCC、Icarus Verilog 和 Yosys。输出目录须为未使用的仓库外路径。

```sh
python3 -B hardware/cad/generate.py
python3 -B hardware/cad/review.py
python3 -B hardware/test/test_drawings.py
python3 -B hardware/analysis/levels.py
python3 -B hardware/analysis/network.py
python3 -B hardware/cad/review.py --native ../cad-export
python3 -B hardware/cad/review.py --read ../cad-export
python3 -B hardware/analysis/levels.py --spice ../passive
python3 -B hardware/logic/verify.py ../logic
```

构建主机程序后，另运行 `python3 -B hardware/analysis/network.py --binary ../ot12-linux/triplex_wire` 验证实际 C++ 接收器。KiCad 9.0.9 对四图 ERC、Sense DRC、未连接项和图板一致性均报告零项。`--native` 另导出 PDF、XML 网表和 JSON 报告。检查器逐针核对导出网表，再对板上几何与网络做针对性检查。[故意引入的错误](test/test_drawings.py)包括错接、断线和铺铜错误。

KiCad 9.0.2 的 JSON 可能没有 `included_severities`。仅在 `--native` 新建目录并实际执行全严重度、发现违规即失败的检查时接受该旧格式。`--read` 始终要求报告明确列出错误和警告两档。所有模式都检查未连接、图板一致性和各页违规记录。

原理图、器件表和项目库由 [boards.py](cad/boards.py)、[footprints.py](cad/footprints.py) 和 [generate.py](cad/generate.py) 管理。`generate.py --write` 会覆盖生成文件。PCB 直接用 KiCad 编辑，改图后另行同步、复查并保留差异记录。硬件在环工作见[实物试验清单](../assurance/hil_cases.zh-CN.csv)。
