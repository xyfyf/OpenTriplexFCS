# OpenTriplexFCS · Runtime / 运行手册

[C++20 software entry points](../docs/Flight-Control.md) · [从驱动、估计到投票](../docs/Flight-Control.zh-CN.md)

[v0.12 walkthrough](../docs/v012/Guide.md) · [v0.12 逐帧指南](../docs/v012/Guide.zh-CN.md) · [Host replay](../docs/v012/Replay.html)

[Engineering review](../docs/v011/Review.md) · [工程评审](../docs/v011/Review.zh-CN.md) · [Reproduce](../docs/v011/Reproduce.md) · [复现](../docs/v011/Reproduce.zh-CN.md)

| Program / 程序 | Scope / 范围 |
|---|---|
| [triplex_bench](../hardware/sil/main12.cpp) | Three sources, two paths and ten voting receivers. / 三个来源、双链路与十端表决。 |
| [triplex_wire](../hardware/analysis/wire12.cpp) | 480 queue and delivery schedules. / 480 组排队与到达时间试验。 |
| [bench_vxworks653, bench_integrity178](../hardware/partition/host12.cpp) | Checked bench launch under two host APEX bindings. / 两套 APEX 主机接口启动台架应用。 |
| [triplex_tilt](tilt.cpp) | Six moving axes, four surfaces, three primary contexts and a 138 s target. / 六倾转轴、四舵面、三主通道、138 秒目标任务。 |
| [triplex_common](common.cpp), [triplex_pad](pad.cpp) | Shared vertical errors and paired local measurements. / 垂向共因偏差和双局部测量。 |
| [triplex_outages](outages.cpp) | Explicit source outages at seven starting points. / 七个起始条件下的明确失联。 |
| [Two partition fixtures](avionics/README.md) · [双分区接口试验](avionics/README.zh-CN.md) | Alternative host layouts, staged state and fault injection. / 两套替代布局、状态暂存和故障注入。 |
| [triplex_schedule](CYCLIC.md) | Synchronous executive with a staged hover application. / 同步执行器与双缓冲悬停应用。 |

## T10 hover interface / T10 悬停接口

The rest of this page describes `triplex_sil` unless another binary is named. Its 10 kN model is separate from the 7 kN tilt study. / 下文未另指明程序时均为 `triplex_sil`。该模型的 10 kN 设定与倾转研究的 7 kN 设定分开。

[Project](../README.md) · [中文首页](../README.zh-CN.md) · [Build / 编译](CMAKE.md) · [Results / 实测记录](RESULTS.md) · [Traceability / 需求追溯](TRACE.md)

**Offline research only.** P1, P2, P3, B1 and B2 are local state instances sharing a host. Six virtual endpoints stage one vector and feed a closed-loop plant. No control message leaves the process.<br>
**仅供离线研究。** 三主两备均为同一主机上的软件状态实例。六个虚拟端点共同提交一个完整向量，只作用于进程内模型。

## Quick checks / 复算步骤

After the [CMake build](CMAKE.md), run from the repository root. The Python commands require Python 3.12 with the standard library. On Windows use `.exe` paths and replace `--cc clang++` or `--cxx clang++` with `--zig` followed by the path to Zig 0.13.0. Use a fresh external directory for each batch.<br>
按构建指南完成编译后，在仓库根目录运行。Windows 使用带 `.exe` 的路径，并把编译器选项替换为 `--zig` 加 Zig 0.13.0 路径。每次输出到仓库外新目录。

```sh
../triplex-build/triplex_schedule
../triplex-build/triplex_schedule --profile
../triplex-build/triplex_sil track 1 -0.65 -0.8 0.16 > ../track.csv
python3 -B tools/check_api.py --cxx clang++
python3 -B tools/scenarios.py ../triplex-build/triplex_sil --out ../trials
python3 -B tools/plot.py ../trials ../height.svg
python3 -B runtime/avionics/run.py --cc clang++
```

`triplex_schedule` uses a virtual clock with assigned callback costs. `--profile` measures host elapsed time within each slot without pacing the releases. It can fail on a busy machine. The staged example discards the pending hover image when the executive reports an error. Its final state switch is outside that measurement. Neither mode measures board deadlines.<br>
默认用虚拟时钟及人为指定的任务耗时检查调用顺序。`--profile` 测量主机槽内耗时，帧间不等待，主机繁忙时可能失败。执行器报告错误时示例会丢弃悬停候选映像，最后的状态切换不在该计时范围内。两种方式均不能验证实板时限。

## Scenario index / 场景索引

Every normal CLI run contains 3,000 steps of 5 ms. The first injection index is 200, exactly 1 s from the start. An output row is written **after** a successful integration, so frame 200 ends at 1.005 s. The `endpoint` test deliberately exits with code 3 before integration at that frame.<br>
每次正常运行输出 3,000 个 5 毫秒步长。第 200 帧起点为 1 秒，行时间为积分后时刻。端点拒绝用例在该帧积分前以退出码 3 终止，已有 200 行保留。

| CLI case | Experiment / 试验 |
|---|---|
| `track [north east down yaw]` | Absolute NED position in m and yaw in rad. All four arguments or none. Default (1, −0.65, −0.8, 0.16). Position limited to ±5 m per axis. / 绝对北东地位置及航向，四个参数同时提供或省略。 |
| `spi` | P2 misses one IMU transaction. Its shadow controller must agree with the healthy pair for 20 consecutive samples before re-entry. / 单帧失读，连续 20 帧一致才允许重入。 |
| `gnss` | All primary lanes lose GNSS updates for three seconds. / 三路卫星定位同时停更三秒。 |
| `pair` | Two proposal corruptions for 60 frames. Backup selection latches for the remainder of the run. / 两路指令篡改，接管后不自动切回。 |
| `bias`, `common` | Same +1 m bias in two estimates and a height check. Both backup instruments available or both failed. / 同一偏差，两路备份可用或同时失效。 |
| `endpoint` | One endpoint disagrees after five have staged. No partial publication. / 第六站不同意，前五站不会单独提交。 |
| `loss0` … `loss5` | Loss at one station. Readback uses ideal simulated thrust. Detection uses eight consecutive samples below 35% of the previous demand when demand exceeds 1,500 N. / 单站失效，按模拟推力回读和连续短缺判定，阈值仅用于本研究。 |

## Frame architecture / 主链

1. [SWL](LOAD.md) uses a RAM-only two-slot configuration model. The start test checks profile 810, 2,400 kg, 5,000 µs and 10 kN. It cannot authenticate executable images. / 参数采用内存双槽，尚无真实安全启动或受控装载。
2. [Sensors](OBSERVE.md) synthesize register bytes and frames for three contexts. Each runs drivers, calibration and the configured error-state filter (24 by default, 15 in the historical replay). [Control](CONTROL.md) maps the selected target and each lane’s own estimate to thrust and body moments. / 三路传感器经过驱动、标定、姿态与导航估计，各自运行控制律。
3. [Supervisor](src/triplex10.cpp) checks height, commands, pairwise state proximity and full-vector compatibility. A complete three-way match uses the candidate with the smallest summed squared output difference. Otherwise the nearest compatible pair provides one whole proposal. [Two backup instances](BACKUP.md) maintain a separate lower-order hover calculation. Both reuse the same backup implementation and the primary allocation solver. / 三路两两检查后选取一组完整指令。备份有独立状态，仍共享备份代码、分配器和主机。接管后只尝试回到局部原点悬停。
4. [Power, ground and tilt guards](GUARDS.md) inspect predicted loads and synthetic installation signals. The J24 feed map is fixed. Six units at 4 kN give 300 kW per zone under the illustrative power model. [Transition screening](TRANSITION.md) rejects the example with missing aerodynamic evidence. Even a valid discrete graph cannot enable transition in this plant. / 检查四区功率、空地信号和倾角。离散过渡计划检查不能启用真实倾转。
5. [Endpoints](ENDPOINT.md) check synthetic authorization, age, epoch and consistency. They receive copies of the selected proposal. No distributed agreement, network clock, independent monitor or actuator bus is modeled. [Plant](src/plant10.cpp) uses two RK4 substeps, a 45 ms thrust lag and fixed vertical axes. There is no wind, ground, battery dynamics or aerodynamic surface model. / 端点共用选定向量，仅模拟提交与拒绝。动力学采用四阶积分与推力滞后，不包含接地、气动面或真实电池耦合。
6. [Cyclic execution](CYCLIC.md) and [APEX contract checks](avionics/README.md) are separate harnesses. Neither embeds a commercial kernel. / 静态调度与 APEX 调用契约分别测试，不含商业内核。

## Reading the CSV / 数据判读

- `n_m,e_m,down_m,vdown_mps` are simulated position and vertical velocity, positive down. `qw,qx,qy,qz` rotate body FRD into NED. / 北东地坐标，向下为正，四元数从机体系转至导航系。
- `eligible` is the primary candidate mask. `votes` is the permitted set, P1…P3 in bits 0…2 and B1/B2 in bits 3…4. `selected` is a zero-based source. `backup_available` is the local B1/B2 validity mask. / 候选掩码、许可掩码、实际选中来源、两路备份有效掩码。
- `epoch` changes with the source set or isolation state. `isolated` follows the order LO, LI, LT, RO, RI, RT. The six `*_N` columns contain commanded thrust. `unmet` bits 0…3 indicate force, roll, pitch and yaw residuals. / 代次与许可或隔离变化对应，六个通道值为推力指令，未满足位依次表示总力及滚俯偏力矩。
- `source` and `action` are [console diagnostics](src/annunciate10.cpp) only. They supply no cockpit procedure. / 控制台诊断仅供开发，不可当作驾驶舱处置程序。
