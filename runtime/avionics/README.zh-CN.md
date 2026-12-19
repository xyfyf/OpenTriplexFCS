# VxWorks 653 与 INTEGRITY-178 接入评审

[English](README.md) · [复现实验](../../docs/v011/Reproduce.zh-CN.md) · [结果与反例](../../docs/v011/Review.zh-CN.md) · [分区重入与配置一致性](../../assurance/simulation/Interfaces.zh-CN.md) · [历史 APEX10](APEX10.md)

**当前级别为主机接口验证。** 两套候选共用一个分区应用。项目用两套刻意不同的 C 接口替身检查 APEX 调用、消息、状态提交和错误处理。两套布局均为本项目假设，未使用厂商头文件。未编译商业 SDK，未运行商业内核，未生成分区映像，未验证时间或空间隔离。没有接入飞行器的物理输入输出。

## 先在主机复现

在仓库根目录按[构建指南](../CMAKE.md)生成 `../triplex-build`。下列命令使用 64 位主机、Python 3.12 和支持 C++20 的 GCC。也可用 `--cc clang++` 或 `--zig /path/to/zig`。省略 `--build` 时，两套分区替身直接从源码编译，沿用 NAV15、速率 PID 关闭的配置。CMake 默认使用 NAV24 并启用速率 PID。

使用 `python3 -B runtime/avionics/cross11.py --zig /path/to/zig --compile-only` 可为 e500mc 和 Cortex-R5 编译并链接分区及编解码探针，无需加载模拟器，也不执行生成的映像。

```sh
python3 -B runtime/avionics/run.py --cc g++ --build ../triplex-build
python3 -B runtime/avionics/paired11.py ../triplex-build
python3 -B runtime/avionics/capture11.py ../triplex-build --repeat 3 --out ../receipts
python3 -B tools/windows11.py ../triplex-build
python3 -B tools/stalls11.py ../triplex-build
python3 -B tools/restarts11.py ../triplex-build
python3 -B tools/launch11.py ../triplex-build
python3 -B runtime/avionics/test_contracts11.py
python3 -B runtime/avionics/test_project11.py
```

`host_vxworks653 --cases` 与 `host_integrity178 --cases` 列出用例。单独运行 `host_vxworks653 tilt_checked_pre` 和 `host_integrity178 tilt_checked_post` 即可对比提交边界。序号从 0 起，`committed=7608` 表示最后提交的是第 7607 帧。测试程序的 `PASS` 表示实际行为与测试预期一致，包括预期的拒绝、漏检及停算。

## v0.12 台架分区

`bench_vxworks653` 和 `bench_integrity178` 把同一套[台架应用](../../hardware/partition/app12.cpp)接到 `p11_launch`。编译选项 `P11_ENABLE_BENCH12` 在原有编号之外增加 1200 至 1241 号[场景](../../hardware/sil/cases12.cpp)。启动先核实计划时刻、场景与帧数，再预留代次。冷启动使用 1，主机 `--warm` 使用模拟存储的 2，并从同一初始状态开始。热启动试验验证旧权限被拒绝，未实现空中热切换。

```sh
b=../triplex-build
"$b/bench_vxworks653" spi --frames 225
"$b/bench_integrity178" spi --frames 225 --warm
python3 -B hardware/test/campaign.py "$b" ../bench-check --quick
```

48 B 输入的四个字段须为零。输出依次是投票、可表决端、过期许可和拒绝来源掩码。`PREPARED` 之后还须核对所有十端的票、选中通道、原始观测集合和指令。下表列出不同导航配置的台架状态和应用大小。`P11Images` 联合体仍须容纳最大的应用，另算栈和系统开销。内部 272 B 消息和外部 48 B 采样口是两个接口。内部 3,200 至 3,500 µs 传输窗与 APEX 脚本计时独立，不能将两者相加推断物理时限。

[完整复现与反例](../../docs/v012/Results.zh-CN.md)提供 42 个工况。以下单独两次注入预期均返回 3。比较 `committed`、`discarded`、`diagnostics`、`after` 和 `hm`。

```sh
"$b/bench_vxworks653" nominal --frames 12 --inject pre
"$b/bench_integrity178" nominal --frames 12 --inject post
```

## 接入决策

| 检查项 | VxWorks 653 候选 | INTEGRITY-178 候选 |
|---|---|---|
| 目标选择与家族标识 | `P11_VXWORKS653`，653 | `P11_INTEGRITY178`，178 |
| 合成时间单位、进程和端口 ID | 1 ns，均为 4 字节 | 1,000 ns，均为 2 字节 |
| 合成栈与优先级 | 65,536 × 1 B，21 | 32,768 × 2 B，37 |
| 合成进程属性、入口偏移、名字容量 | 72 B、16 B、32 B | 64 B、48 B、24 B |
| 首轮厂商问题 | 确认精确版本、处理器与板级组合、APEX 组件、模块调度及配置工具、BSP 勘误和可使用的保证资料 | 确认产品变型、启用核心、APEX 接口包和受限服务、MULTI 工具链版本、资源配置、异常恢复和生命周期资料 |
| 目前结论 | 92 个主机场景 | 93 个主机场景，额外覆盖无法整除 1 µs 的首帧时刻 |

上表中的参数来自[主机替身](host/fixture11.h)与[本次编译布局](../../docs/v011/data/layout.csv)。**不要把这些数值抄入厂商配置。** 不推断两家 API 相同，也不推断任何候选已支持 TMS570LC4357 或 P3041。以选定 SKU、CPU 修订、板号、核心配置、编译器、BSP 和服务包的正式支持矩阵为准。

[绑定选择](binding11.h)拒绝缺失、混用及混入主机替身的外部声明。每套接口均运行 13 项参数或字段容量错误、12 项结构布局错误，以及 12 个服务和一个进程入口的签名错误，另加 3 个错误调度常量，每套合计 41 项编译拒绝检查。[services11.h](services11.h) 使用 C++20 检查本地函数指针类型是否一致。公开适配器和主机替身保留 C 链接。外部映射遇到不同原型时须提供经过审查的具名包装函数。[abi11.py](abi11.py)为 3 个结构的 13 个成员生成 32 个 C++20 静态断言，核对大小、对齐、成员宽度及偏移。[review11.cpp](review11.cpp)另查 ID、名字、消息、时间、栈和状态容量。本地签名与布局相符后仍须审查厂商实际声明、调用约定、枚举、符号性、链接、字节序和运行行为。

## 周期进程和接口

[apex11.cpp](apex11.cpp) 与 [apex11.h](apex11.h)采用 ARINC 653 Part 1 服务名称。这里定义本项目使用的子集和约束。按项目受控标准修订版与厂商声明核实每一项。

| 服务 | 本地约定与拒绝条件 |
|---|---|
| `GET_PARTITION_STATUS` | 核对冷/热启动、5 ms 周期、3.5 至 5 ms 持续时间。该属性不能证明实际窗口连续。 |
| `CREATE_SAMPLING_PORT`、`GET_SAMPLING_PORT_STATUS` | `T11_SIL_IN` 为目的端，`T11_SIL_REVIEW` 为源端。检查名称、不同的有效 ID、方向、48 B 与 2 ms 刷新期。 |
| `CREATE_PROCESS`、`START`、`SET_PARTITION_MODE` | 创建唯一 `T11_SIL` 周期进程，申请 HARD 和 3.5 ms 预算。进入 NORMAL。真实初始化不依赖成功切换后返回。 |
| `GET_TIME`、`READ_SAMPLING_MESSAGE` | 每帧检查本地时钟、有效位、实际长度、完整性、版本、场景、代次、帧号与采样年龄。 |
| `WRITE_SAMPLING_MESSAGE` | 只发送 `PREPARED` 诊断，不授权控制，不表示候选仿真状态已提交。 |
| `PERIODIC_WAIT` | 非末帧等待一次。不补跑丢失帧。 |
| `RAISE_APPLICATION_ERROR`、`STOP_SELF` | 运行期首次失败保留原因，若有候选则丢弃，再尝试报告一次 8 字节的项目事件并停止。初始化失败由调用方处置。 |

`P11Plan` 只在新的进程映像安装一次，支持 1 至 40,000 帧。`release_ns` 须来自同一时间原点下的模块调度表。`epoch` 严格大于 `previous_epoch`。上下文寿命覆盖整个进程，只允许单一所有者，停进程后再读 `p11_review()`。没有并发写保护或热备接管授权。不能以进程停止代替整机故障响应。

[传输实现](../src/link11.cpp)在 48 字节中采用大端序。0 至 3 为 `OTF1`，4 至 7 为版本和类型各 16 位，8、12、16 为 32 位代次、帧号、场景号，20 为 64 位纳秒时间戳，28 开始为 4 个有符号 32 位字段，44 为前 44 字节的 CRC-32C。CRC 不提供身份认证。悬停输入为北东地毫米和偏航毫弧度。[倾转应用](mission_port11.cpp)通过 611 至 622 的固定场景选择内部合成激励，输入四字段必须全零。输出仅为投票掩码、阶段、空速告警和受限位。

## 按调度表启动

[启动入口](launch11.cpp)与[调用类型](launch11.h)将调度、代次和双钟检查连接到单一应用。`p11_launch` 使用 `P11Images` 联合体，选择 610 号悬停或 611 至 622 号倾转任务，限 1 至 27,600 帧。受控输入包含主周期起点、首个时隙序号、独立提供的首帧计划时刻、安装标识、当前计数器、双槽状态、推进回调和第二时钟。调用者需要保证上下文有效且只有一个所有者。

1. 私有对象编译从 `P11-C1` 调度表传入主周期、相位和时钟误差。单钟误差声明不得超过试验预留的 10 µs。[配置测试](test_contracts11.py)每套各拒绝 43 种错误。启动函数先检查参数、时隙、刻度和整个任务的时间范围，再比较 `主周期起点 + 相位 + 序号 × 5 ms` 与调用者提供的首帧时刻。此阶段拒绝不会改写代次。
2. 按所属方与场景预留代次。保留或回读失败时不调用 APEX 安装。发生过计数器推进后，即使进入 NORMAL 失败也不得使用旧代次。一次启动尝试后在同一映像重入返回 `P11_BOOT_REPEAT`，须保留首次结果。
3. 只调用 `p11_install_checked`。切换到 NORMAL 后可能先执行周期进程，甚至不返回初始化代码。`p11_boot_review` 可能仍为 `BUSY`。运行情况以进程结束后的 `p11_review` 为准。`STARTED` 也允许实际首帧因迟到、见证时钟身份错误或旧输入而停算。

[110 组启动记录](../../docs/v011/portability/launch.csv)由[独立脚本](../../tools/launch11.py)按 100 ms 主周期、每周期 20 个 4 ms 窗口和 0.5 ms 相位核对。每套 55 例，包括全部 20 个有效时隙及相邻越界、冷/热启动、完整倾转、旧数据、模拟断电及端口和模式错误。`boot` 对应 `P11BootCode`，`reserve` 未尝试时是 4294967295。`epoch` 为成功预留的代次，`counter` 是单独观察到的值。`advances` 记录推进尝试，`starts` 记录 APEX START，`committed` 记录成功提交。三者不能互相替代。

主机例程 `launch_vxworks653 mission` 与 `launch_integrity178 mission` 从启动运行到完整倾转任务。`set_mode` 应保留已推进的 2 号代次且无提交。`power_cut` 在推进后丢失确认，计数器为 2，预留结果失败。模拟存储在内存中，未实现实板持久化、时钟溯源、分区装载或任意断电过程。启动检查与[重启矩阵](../../docs/v011/data/restarts.csv)分开计数。

## 时限与提交

[悬停应用](../src/stage11.cpp)和倾转应用先复制完整活动映像，再在另一缓冲区执行一帧。时限核对合格后才切换活动索引。超期、诊断写失败或应用拒绝会保留原活动映像。

下表为 GCC 13.3 在 x86-64 上编译时得到的 `sizeof`，单位为字节。双缓冲含管理字段。各行均不含栈、其他全局变量或 RTOS 对象。目标平台须用自己的工具链复核。

| 导航与速率 PID | 悬停双缓冲 | 倾转双缓冲 | 台架单份状态 | 台架双缓冲 | `P11Images` |
|---|---:|---:|---:|---:|---:|
| NAV15 / OFF | 51,704 | 26,800 | 16,792 | 33,888 | 51,704 |
| NAV24 / ON | 101,720 | 78,192 | 42,488 | 85,280 | 101,720 |

- 本地时钟按 `release_ns + frame × 5,000,000` ns 计算。开始偏移为 0 至 250 µs（含边界），读取及候选完成须早于 3,200 µs，诊断发送后必须在 3,500 µs 前通过末次本地检查。读取时年龄为 0 至 2,000 µs。上述均为试验参数。
- `p11_install_checked` 另在释放、读取、算完、切换前、切换后读取第二时钟。身份、帧、检查点与严格递增时间都要有效。假设单钟误差 10 µs、两钟偏差至多 20 µs，给尾部预留 100 µs。开始允许 10 至 240 µs，读取与计算早于 3,190 µs，年龄 20 至 1,980 µs，切换前早于 3,390 µs，切换后早于 3,490 µs。缺失第二时钟直接拒绝。
- `tilt_checked_pre` 在 7,609 条诊断后仅提交 7,608 帧。`tilt_checked_post` 已提交 7,609 帧才发现超期，此时只能记录。真实系统仍需独立的执行许可、硬件限时和接收端约束。
- [时序矩阵](../../docs/v011/data/windows.csv)共 1,182 项。每套接口、每种模式采用 180 组时序组合和 17 组输入异常。只统计 180 组时，单钟漏报 104，分离时钟漏报 0、拒绝 168、提交后报告 2，共源时钟漏报 36。拒绝可能包含保守停算。`breach` 的四个位依次对应开始、年龄、候选完成和最终提交。检测结果受限于脚本时钟及注入网格。

## 重启、状态对照及证据解释

[epoch11.cpp](epoch11.cpp)为离线重启试验提供 `e11_reserve`。两个 24 字节槽包含格式、所属方、场景、代次、反码和 CRC-32。先验证当前槽，再写另一槽、回读、请求外部模拟单调计数器原子推进并再次核对。只在成功时写入计划代次。计数器回退一代而下一槽已完整时，`E11_SKIPPED` 消耗有歧义代次，禁止本次运行。当前槽损坏时不退回旧版本。应用本身没有持久存储驱动，`p11_install` 不自动分配代次。

[528 个独立进程试验](../../docs/v011/data/restarts.csv)包含每套接口 24 个写入中断点及当前记录全部 192 个单比特翻转。`shared-rollback` 同时回退两种存储和时间原点后仍会接受旧报文。`same-domain` 说明另一生产者能构造同一逻辑身份。需要独立可信的安装身份、单调存储、断电测试和重新授权策略。

[诊断记录](../../docs/v011/data/partitions.csv)中每套接口累计提交 333,279 帧。91 组可比较记录在规范化后相同。`overflow_ticks` 在 1 ns 下是合法但迟到的时间，在 1,000 ns 下转换溢出，分别检查状态。`last_prepare` 因末个可用刻度不同而单独验证。`inexact` 只针对微秒刻度。FNV-1a 摘要仅覆盖已提交的诊断字节。

[逐帧对照](paired11.py)把 19 个分区场景与 12 次直接运行对照，每套覆盖 332,429 个已提交的倾转帧。`--states` 仅供测试程序捕获二进制标准输出，不能直接显示到控制台。每帧 392 字节，8 个大端 32 位整数记录帧号、阶段、投票、选中通道、空速标志、失电区、受限标志和失效站。另有 45 个大端 binary64 值，依次是位置、速度、四元数、角速度、16 个实际作动器量和 16 个请求量。检查每帧后仅封存 [SHA-256](../../docs/v011/data/paired.csv)。三条路径复用动力学与控制代码，无法发现所有共同算法错误。

主机[耗时](../../docs/v011/data/elapsed.csv)通过操作系统单调计时，在每帧首个 `GET_TIME` 至 `PERIODIC_WAIT` 或 `STOP_SELF` 入口观测，含部分测试插桩，不含真实分区抢占。`--timing` 与 `--states` 分开运行。绝对结果受主机负载影响，无法推算目标 WCET、栈上界或实时裕度。

首批记录与[复测](../../docs/v011/portability/repeat.csv)各含 60 次计时任务。复测中 722 帧达到或超过 3.5 ms，最大 48.2413 ms。[时序复核](../../docs/v011/Portability.zh-CN.md)记录了单钟量化误差、提交中延迟和双钟同停的反例。7,720 组额外时序试验通过独立的两帧悬停程序注入假设暂停。主机持续时间没有驱动实际 APEX 时钟。

## 取得商业资料之后

扩展台架应用需要在下述第 7 步的外部对象构建命令上加 `--bench12`。此选项要求指定 `--target`、`--project` 和 `--objects`，包含五个额外源文件并核查应用状态容量。`object-receipt.json` 的 `bench12` 字段记录选择。未使用真实厂商工具链，主机替身测试及对象清单均不能证明目标平台可用。

1. 在私有受控环境生成两套禁用模板。`python3 -B runtime/avionics/intake11.py --out ../private-p11` 要求新的仓库外目录。`contracts11.py --examples` 另生成合成示例，两者不能互换。
2. 每个家族分别维护 `P11-1` 清单，填写 SDK、BSP、板号、处理器、编译器版本、评审号及独立输入的 SHA-256。七项为 `compiler`、`mapping`、`sdk_record`、`bsp_record`、`module_schedule`、`hm_table` 和 `memory_map`。哈希能识别字节变化，不能证明来源或供应商授权。
3. 把本地 `p11_project.h` 中的禁用占位替换为经评审的映射。声明 APEX 类型、服务、家族、时间单位、栈单位、优先级、HM 代码、明确无效的进程和端口 ID，以及 `P11_MAPPING_REVIEWED`。如声明不兼容，先在私有接口层明确转换语义及错误映射。不要把主机替身改名用作厂商映射。
4. [P11-I1](intake11.py) 记录服务对应的受控文档位置、APEX 修订和字段布局。成员用字节单位的 `[offset, size]`，应由独立评审依据实际编译选项确定。BSP 记录覆盖 CPU、启动、调度、缓存及 DMA、授时、热启动代次、HM 和隔离。
5. [P11-C1](contracts11.py) 核对同核调度表的窗口覆盖和重叠、端口和到达年龄、代码 RX、常量 R、状态与栈 RW、关键区不可由 DMA 写入、分配栈与声明峰值。HM 必须覆盖应用、截止期、内存、栈、硬件和初始化事件。这些是项目审查表，尚须与厂商实际生成表和链接映射一致。
6. 先用下列两条命令做离线记录核对。没有清单或仍含占位符时预期退出码为 2。单独核对不会运行编译器。

```sh
python3 -B runtime/avionics/run.py --target vxworks653 --project ../private-p11/vxworks653/p11-private.json
python3 -B runtime/avionics/run.py --target integrity178 --project ../private-p11/integrity178/p11-private.json
```

7. 经本地评审后，可在对应命令后显式添加 `--objects ../vx-objects` 或 `--objects ../gh-objects`。这将实际执行清单指定的本地编译器，输入必须可信。当前驱动要求 C++20 及 `-I -D -c -o` 兼容参数。先编译生成的布局检查，再按文件编译项目源并记录对象摘要。成功回执为 `OBJECTS_ONLY`。未核实传递包含的 SDK 头文件及工具链内部组件。失败目录可能有中间文件，重试需换新目录。
8. 留在私有工程完成依赖封存、链接与装载、调度和隔离实测、各类复位、最大负载总线干扰、热压力、堆栈边界和 HM 策略验证。将证据对应到 [H03、H08、H09、H11、H13](../../assurance/hil_cases.zh-CN.csv)。首帧释放和预选的 `p11_install_checked` 时间域必须实证。任何公开分发前均须核对 [GPL 条款](../../LICENSE) 与专有组件权利。禁止将供应商包、密钥、客户数据或内部项目回执提交至公开仓库。
