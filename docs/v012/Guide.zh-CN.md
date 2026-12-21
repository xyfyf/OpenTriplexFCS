# 一帧飞控指令是怎样产生的

[English](Guide.md) · [首页](../../README.zh-CN.md) · [故障回放](Replay.html) · [试验结果](Results.zh-CN.md) · [硬件](../../hardware/README.zh-CN.md) · [适航工作](Assurance.zh-CN.md)

**运行环境。** 本页介绍历史 15-P 配置。当前默认 24-PID 的[独立飞控入口](../Flight-Control.zh-CN.md)另有说明。这里运行的是 Windows 或 Linux 上的 C++20 软件在环（SIL）系统。每次调用推进 5 ms 仿真时间，主循环频率 200 Hz。无需实时操作系统。VxWorks 653 和 INTEGRITY-178 是候选平台，均通过自建的 ARINC 653 APEX 接口替身运行相同的仿真应用。没有取得厂商 SDK、BSP 或目标硬件的运行证据。

![从传感器到控制分配和六自由度闭环](Flow.zh-CN.svg)

## 先看第 200 帧

下载项目，用浏览器打开 [Replay.html](Replay.html)。页面离线运行。选 `spi`，将游标移到故障前一帧、第 200 帧及第 220 帧。五组传感器、P1 至 P3、十个接收端和作动器曲线都使用同一个帧号。要核查未显示的中间帧，按下文运行 `--details`，省略 `--stride`。网页展示记录，修改控制代码后需要重新编译和运行。

| 帧号 | 观察 | 原因 |
|---|---|---|
| 199 | `vote_mask=7` | P1、P2、P3 都可参与。 |
| 200 | `imu_io=2`，`vote_mask=5` | P2 的 SPI 读取失败。P1 和 P3 的相容指令仍可使用。 |
| 201 至 219 | P2 已恢复读取，表决仍为 5 | 恢复中的通道先在后台运行，逐帧与健康通道比较。 |
| 220 | `vote_mask=7` | P2 已连续 20 帧与健康对相容，恢复表决资格。 |

再选 `split`。接收端 9 只看到 P2 和 P3，其余端看到三路。每个端各自都能选出指令，整帧仍被拒绝。`committed=200` 表示成功提交 0 至 199 帧，第 200 帧是失败的尝试。仿真停算不能直接用作空中失效处置。

## 从源码运行

在仓库根目录执行，使用仓库外的新构建目录。CMake 3.20+、Ninja、64 位 C++20 编译器即可。下列命令启用严格回放运算，以便核对发布的状态摘要。普通开发可使用[默认构建](../../runtime/CMAKE.md)。测试及数据分析脚本另用 Python 3.12 标准库。

### Windows PowerShell

```powershell
$zig = (Get-Command zig.exe).Source
$b = "../ot12-win"
cmake -S . -B $b -G Ninja "-DOPENTRIPLEX_ZIG:FILEPATH=$zig" -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_REPLAY_MATH=ON -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build $b --parallel 4
ctest --test-dir $b --output-on-failure -j 2
& "$b/triplex_bench.exe" --list
& "$b/triplex_tilt.exe" nominal --summary
& "$b/triplex_bench.exe" spi --frames 225 --details | Set-Content -Encoding ASCII "$b/spi.csv"
Import-Csv "$b/spi.csv" | Where-Object { $_.frame -in 199,200,201,219,220 } | Format-Table frame,imu_io,offer_mask,vote_mask,selected
& "$b/bench_vxworks653.exe" nominal --frames 512
& "$b/bench_integrity178.exe" nominal --frames 512 --warm
```

测试使用 Zig 0.13.0。检查每步的 `$LASTEXITCODE`。`--states` 是二进制流，请通过下文的 Python 脚本捕获，避免用文本管道重编码。

### Linux

```sh
b=../ot12-linux
cmake -S . -B "$b" -G Ninja -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_REPLAY_MATH=ON -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build "$b" --parallel 4
ctest --test-dir "$b" --output-on-failure -j 2
"$b/triplex_bench" --list
"$b/triplex_tilt" nominal --summary
"$b/triplex_bench" spi --frames 225 --details > "$b/spi.csv"
awk -F, 'NR==1 || $1==199 || $1==200 || $1==201 || $1==219 || $1==220' "$b/spi.csv"
"$b/bench_vxworks653" nominal --frames 512
"$b/bench_integrity178" nominal --frames 512 --warm
```

`triplex_bench split --summary` 预期返回 3。正常完成返回 0，参数错误返回 2。`--frames` 必须覆盖该场景的注入起点，最大 27,600。`--stride` 在常规抽样以外额外保留事件附近的记录。可调参数见[命令入口](../../hardware/sil/main12.cpp)，默认注入见[场景库](../../hardware/sil/cases12.cpp)。

## 沿代码逐级读

1. **任务和运动。** [m11_reference](../../runtime/src/reference11.cpp) 生成 138 秒的计划。前 2 秒悬停，14 秒到达 12 m，18 至 56 秒加速倾转，巡航到 65 秒，113 秒完成减速，119 秒开始下降，132 至 138 秒目标为 2 m 悬停。台架巡航目标 62 m/s。没有接地或完整备降模型。
2. **设备和时间。** [observe10.cpp](../../runtime/src/observe10.cpp) 根据上一帧的飞机状态生成带量化、偏差和噪声的寄存器与字节流，交给下表的 C 驱动。每路保有独立的传感器记录和滤波器状态。压力触发时保存状态，3 帧后读回，按原时间戳重放最多 4 份输入。读取失败就放弃本次转换。差压用于空速与一致性检查，未当作第五种导航更新。
3. **状态估计。** [nav15_step](../../engineering/sensors/frontend/nav15.cpp) 用机体前右下系（FRD）的比力与角速度传播姿态四元数、当地北东地系（NED）位置及速度。15 个误差量是位置、速度、小姿态角、加计偏置和陀螺偏置各三轴。[观测更新](../../engineering/sensors/frontend/nav_update.inc)按时间戳和新息处理气压、磁场及 GNSS。这里假设初始近水平、已知磁场、传感器共点且同步。
4. **交叉检查。** [evaluate](../../runtime/src/mission11.cpp) 顺序调用 `acquire`、`monitor_air`、`actuators`、`exit_check` 和 `route`。检查局部高度与垂向速度、差压与地速减风、机翼承载估计、推力与角度回读、供电和退出可行性。部分偏差会中止倾转，另一些会停算。三路共用若干参考和监控逻辑。
5. **控制和分配。** [f11_control](../../runtime/src/tilt_law11.cpp) 按高度、升降率、速度误差和机翼承载求总推力、俯仰及六个倾角指令。航迹、侧风和姿态回路计算滚转、俯仰、偏航力矩。[f11_allocate](../../runtime/src/tilt_alloc11.cpp) 依据当前倾角、力臂、动压和作动限制，用有界阻尼最小二乘与 Givens QR 求六路推力和四路舵偏。倾角由纵向律单独调度。[f11_recheck](../../runtime/src/tilt_recheck11.cpp) 再核查候选指令。
6. **表决和传送。** `select_lane` 检查至少两条通道相容。一对相容时用该对，两对相容时选共同通道，三对相容时选总距离最小的通道。选择整套指令，避免把不同来源的作动量拼起来。`triplex_tilt` 直接调用 `m11_pick`。`triplex_bench` 增加[许可、双链路及十端表决](../../hardware/sil/bench12.cpp)，还核对原始候选。A/B 同源副本只有一票。所有接收端一致是集中式仿真条件。
7. **闭环。** `enforce` 检查动作方向、分区功率及能量。[f11_integrate](../../runtime/src/tilt_plant11.cpp) 对有动态滞后的作动器和六自由度机体积分。台架每帧用两步 RK4。模拟器再用真值核查包线。成功后新状态驱动下一帧，失败时保留上次提交的状态。

| 驱动 | 仿真接口与读取频率 | 用途 |
|---|---|---|
| [ICM-42688-P](../../engineering/sensors/drivers/icm42688p.cpp) | SPI，200 Hz | 惯性传播、角速率及比力 |
| [BMP280](../../engineering/sensors/drivers/bmp280.cpp) | I²C，50 Hz，延迟 15 ms | 气压高度更新 |
| [MS4525DO](../../engineering/sensors/drivers/ms4525do.cpp) | I²C，50 Hz | 差压、空速与交叉检查 |
| [LIS3MDL](../../engineering/sensors/drivers/lis3mdl.cpp) | I²C，40 Hz | 磁场方向更新 |
| [UBX-NAV-PVT](../../engineering/sensors/drivers/ubx_nav.cpp) | 模拟串口字节流，10 Hz | GNSS 位置、速度与报文检查 |

## 怎样读输出

- 时间从帧 0 开始。`time_s` 在提交后为 `(frame+1)×0.005`，失败时为 `frame×0.005`。传感器与估计位于本次积分前，机体响应在积分后。`nav_height_m` 是所选滤波器的高度，先于可选的垂向参照替换。`speed_mps` 是 NED 北向速度分量，不能当作空速。
- `imu_ok` 等是本帧成功读取的三位掩码。非采样帧的 0 可表示等待。`*_io` 记录事务失败，`*_age_us` 表示所选通道最近接受的观测年龄，4294967295 表示无有效记录或已饱和。`nav_mask` 记录可用的导航解，`offer_mask` 表示有资格提交候选指令的通道。
- P1、P2、P3 分别对应位值 1、2、4。`selected` 使用零起始编号，3 表示未选。`ready_ends=1023` 表示十端均可表决，`end0` 至 `end9` 是各端票掩码。`split_ends` 标出与首个可表决接收端不同的端，不能用于定位故障源。
- `--details` 给出所选通道的姿态、总推力和三轴力矩。失败帧不填新的导航、指令或作动结果。`--states` 每个成功帧记录 392 字节，包括 16 个实际值和 16 个请求值。[格式与逐帧校验](../../hardware/test/campaign.py)。

## RTOS 和代码规模

[分区应用](../../hardware/partition/app12.cpp)在备用缓冲区准备下一帧。外部 48 字节采样报文只允许执行预定义的仿真帧。先发送 `PREPARED` 诊断，经时钟检查再切换活动缓冲区。提交后超时已无法撤回。[分区时序与对象构建](../../runtime/avionics/README.zh-CN.md)记录了两套接口的差异。`triplex_schedule` 是[另一个悬停试验](../../runtime/CYCLIC.md)中的静态循环执行器。

用 [T10 悬停仿真的三路重启试验](../../assurance/simulation/Interfaces.zh-CN.md)检查第一帧之前选中了哪个参数修订。命令 `triplex_sil track --restart 2 confirmed confirmed tried` 应返回 3，第三路回退到修订 1，不产生 CSV。

运行 `python3 -B tools/source_count.py --files` 可按文件复核。运行 `python3 -B tools/records12.py --update-sizes` 可同步刷新中英文指南。当前工程含 363 个 `.cpp` 文件，其中 **64,469 行包含代码**。两套[可独立链接的飞控软件库](../../engineering/control/FlightSources.cmake)共使用其中 129 个实现文件、**22,867 行**。这个子集不计头文件、测试、演示程序、机体和 Python 脚本。

加入 61 个 `.h`、101 个 `.hpp` 和 1 个 `.inc` 后，共 80,215 个物理行，71,422 个非空非纯注释行。扣除测试与主机程序还有 37,150 行，仍包含[分布式仿真](../../simulation/distributed/README.zh-CN.md)、模型和接口定义。另有 2 个 Verilog 文件共 172 个物理行。[统计规则](../../tools/source_count.py)会计算预处理指令和单独占行的括号。行数不能用于推算装机大小、覆盖率或安全等级。

| C++ 源码和头文件分组 | 含代码的行 | 包含内容 |
|---|---:|---|
| 飞控算法 | 21,753 | C++ 接口、状态估计、制导、姿态与能量 |
| 运行库 | 9,662 | 任务管理、控制律、分配、表决和模型 |
| 仿真 | 2,522 | 场景入口、独立进程、失站下降与虚拟外设 |
| 传感器 | 1,037 | 设备驱动、标定、基线导航及接口 |
| 分区接入 | 838 | APEX 绑定、启动和代次检查 |
| 台架 | 868 | 许可、传输、十端接收和分区应用 |
| 早期控制及平台 | 470 | 早期控制、执行与监控接口 |
| 主机程序与工具 | 5,730 | 各程序入口、探针和主机 APEX 服务 |
| 测试 | 28,542 | 单元和集成检查 |

使用 `python3 -B tools/source_count.py --all` 另列 Python、Verilog 与合计。构建清单、文档、页面、图纸和数据不计入。运行 `python3 -B tools/check_api.py --cxx g++`，用临时 C11 调用端链接默认 24-PID 配置的 172 个外部 C 接口，涉及 42 份公开头文件、170 份 C++ 实现。C++ 类通过独立安装示例验证。

下一步可[复现 42 个工况和全量倾转试验](Results.zh-CN.md)，或[核对处理器、传感器和台架硬件的未决事项](Assurance.zh-CN.md)。
