# 推力恢复后，为什么指令还会保持为零？

[English](Recovery.md) · [失站下降](README.zh-CN.md) · [安全复核](../../assurance/simulation/Recovery.zh-CN.md) · [固定输入](recovery_cases.py) · [回归预期](recovery_expected.csv)

**一次 5 ms 的失推，可能触发持续数百帧的隔离。** 在 `one-slow-base` 中，0 号站只在第 507 帧失去目标推力。机体从第 508 帧起恢复响应，三条通道却在第 513 帧确认失站。受每帧 800 N 的请求变化限制，接收端直到第 518 帧才把请求降至零。此后 247 帧一直为零。

这个例子揭示了三个不同的时刻。物理故障解除、诊断锁存和接收端执行可以先后发生。**故障解除不保证重新启用推进站。** 下面的实验比较不同判断方法，也保留会让结果恶化的场景。所有数据来自假设的六倾转模型，帧、通道和站号均从 0 开始。

## 复现与回放

在仓库根目录执行。需要 Python 3.10 以上、CMake 3.20 以上、Ninja 和 C++20 编译器。Windows 可按[构建指南](../../docs/v012/Guide.zh-CN.md)配置 Zig，并将 `python3` 换成 `py -3`。为每次运行选择仓库外的新目录。D307 私有协议需要同一版本的工具与引擎。

```sh
cmake -S . -B ../ot-host -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-host --target triplex_node
python3 -B simulation/descent/recovery.py --build ../ot-host --out ../recovery
python3 -B simulation/descent/recovery.py --build ../ot-host --verify ../recovery --replay --view ../recovery.html
python3 -I -B -S assurance/simulation/recovery.py --study ../recovery
python3 -I -B -S assurance/simulation/prefix.py --study ../recovery
```

用浏览器打开 `../recovery.html`。选一组对照，跳转到首次确认、保持或恢复时刻。切换推进站，查看三条通道的判定、接收端选源和推力。两条轨迹共用帧号，较短的一条结束后不再补点。完整模式的结果表包括全部 290 个场景，可筛选数值中止。逐帧曲线覆盖其中 62 个标准场景。

| 选择 | 场景数 | 尝试帧 | 完成步 | 穿越参考平面 | 到达时限 | 数值中止 |
|---|---:|---:|---:|---:|---:|---:|
| 默认 | 62 | 119,083 | 119,081 | 45 | 15 | 2 |
| `--full` | 290 | 679,565 | 679,559 | 222 | 62 | 6 |

完整运行在生成和复核命令上都加 `--full`，安全复核按完整目录识别。`--family` 可选 `pulse`、`restart`、`derate`、`timeout`、`rates`、`continuity`、`response` 或 `nominal`。只想复现接收端无法区分的两例，可运行下面的命令。整套报告复核和页面生成需要默认或完整选择。

```sh
python3 -B simulation/descent/recovery.py --build ../ot-host --id split-sources-rate --id paired-sources-rate --out ../two-sources
python3 -I -B -S assurance/simulation/prefix.py --study ../two-sources
```

## 先看哪些对照

| 场景前缀 | 改变的条件 | 应当检查的现象 |
|---|---|---|
| `joint-restart` | 第 917 帧开始失推 5 帧，第 924 帧仅通道 1 重启 | 原判据只有通道 0 锁存。十端失去多数，连续保持 1,320 帧，穿越下沉速度 12.765 m/s。两个加强判据在时限内都未锁存 |
| `cap-release` | 第 507 至 526 帧将 0 号站限至 3,500 N | 原判据在限推解除后仍有 133 帧零请求。末段判据未触发隔离 |
| `cap-asymmetric` | 0 号站持续限至 1,000 N，时间常数 250 ms，附加读数误差幅值 50 N | 原判据出现 211 个通道帧对侧误锁。末段判据有 7 帧保持，补偿判据有 253 帧保持、113 帧越界 |
| `anchor-94` 与 `anchor-95` | 在失站前 94 或 95 帧给主高度加 6 m 下向偏差并断开位置参考 | 仅相差 5 ms。末段判据从三路同步确认变为一条漏判。补偿判据在后一例第 925 帧三路确认 |
| `common` | 第 917 帧失站，主垂速和多普勒垂速同时增加 0.9 m/s | 原判据保持 690 帧。启用垂速备份的 `common-rate` 无保持，但仍有 391 帧控制分配残差超限 |
| `delay-4` | 同样的垂速阶跃延后 4 帧 | `both` 有 1,482 个通道帧就绪，因漏判而始终未用。`combined` 在第 924 帧确认并开始采用 |
| `split-sources` 与 `paired-sources` | 只改变通道 1 的多普勒输入 | 两个 `rate` 场景前 936 帧收到的 OT12 完全相同。第 936 帧起，前者保持 357 帧，后者没有保持 |
| `triple` 与 `tracker-gap` | 位置参考也漂移，或在第 1,000 帧中断 | 备份分别被拒绝或退出，仍有 690 和 662 帧保持 |
| `imu-onset` | 失站时三路同时失去一帧惯性测量 | 两例均在第 1,161 次尝试中止，只完成 1,160 步 |

保持帧按任一接收端未获有效多数计数。通道帧按三条通道分别计数。`GROUND` 仅表示从上方穿过原点下方 0.75 m 的合成平面，速度由前后完成步插值。`HORIZON` 表示到达设定时限。`NUMERIC` 表示运动步无法提交，表中不填穿越值。这里没有接地、起落架或乘员载荷模型。不同终止时刻的帧数不能直接解释为故障概率。

## 每个后缀启用了什么

| 后缀 | `evidence_policy` | `rate_backup` |
|---|---|---|
| `base` | `integrated` | 关 |
| `tail` | `sustained` | 关 |
| `rate` | `integrated` | 开 |
| `both` | `sustained` | 开 |
| `comp` | `compensated` | 关 |
| `combined` | `compensated` | 开 |

同组使用一致的机体、输入事件、反馈扰动和接收规则。全部选用 `endpoint`、六区间、双时间窗高度检查、500 ms 外推和局部高度限制。普通航线跟踪仍为分布式仿真的默认行为。各通道只读本地观测和本次启动后已成功发布的历史。故障注入表、实际时间常数、机体真值、接收端选源结果都不进入诊断。

### 失推和降额如何进入机体

`station-loss` 将指定站目标置零。`station-cap` 用 `stations` 位掩码选择站，`thrust_n` 取 1–6,999 N 整数。区间含起点、不含终点。同站事件不能重叠。若设置物理锁存时刻，新上限同时作用于本帧前段的旧请求和后段的新请求，下一帧仍保存未限幅的原请求。[机体](../distributed/worker.cpp)按一阶滞后推进实际推力，[独立运动模型](../reference/README.zh-CN.md)按相同输入复算。

### 失站如何确认

[本地判据](../distributed/descent.cpp)只覆盖低速、小倾角下的外侧 0 和 3 号站。基础方法用连续发布、推力反馈、垂向加速度和滚转角速度变化判断是否锁存。没有足够观测时，通道无法由自己的请求判断接收端实际执行了什么。

- `sustained` 要求最后两个区间的下向加速度增量都大于 0.015 m/s²。另以对侧初始反馈减 50.25 N 为起点，用连续两份请求较小值和 0.019 或 0.222 响应比例推进下界。对侧末次测量加 50.25 N 仍低于该下界时，拒绝确认。
- `compensated` 同时检查七个读数的 21 对区间能否对应同一衰减比例。比例范围为 0.775–0.982，测量半宽 50.25 N。C++ 使用整数次幂比较和固定次数二分，[Python](../distributed/descent_check.py)用分数幂独立核对。首个区间以另外五站相邻两次已发合力的均值估计补偿量，末两个区间取较小值。计算假设质量 2,400 kg，并用可疑站的响应估计其他站。因此接收延迟、不同响应速度和气动力可能破坏该估计。
- 失去一次发布会清除未完成的证据窗口。已确认的隔离继续保留，重启会清除本通道历史。五帧脉冲被拒绝的结果不能外推至六帧。六帧脉冲和永久失站在首次确认时可以有完全一样的本地输入。

### 垂速何时可用

[备份估计器](../distributed/rate_backup.cpp)从假设的静止起点积分本通道垂向加速度。它要求 40 帧连续可信历史。主垂速和多普勒垂速扣除惯性增量后同时发生绝对值大于 0.205 m/s 的阶跃，且二者差不超过 0.045 m/s，才开始检验。单步位移残差、累积误差和 200 ms 窗口必须同时满足界限。第 3 个连续区间起可以就绪，最多持续 1,600 个区间。

只有在原高度来源仍标为不可用、失站已确认且本路实际发布时，才把本地替代计入报告。用途限于确认时计算下降参考和之后计算总推力。原始导航报文、告警和接收端资格保持原义。惯性历史中断或通道重启后不在飞行中重新定锚。两速率一起恢复时，系统仍需排除位置参考继续漂移的可能。详见[独立速率复算](../distributed/rate_check.py)、[虚拟 ARM 失站试验](../peripheral/Loss.zh-CN.md)和[虚拟 ARM 垂速试验](../peripheral/Rate.zh-CN.md)。

这些阈值都是合成试验假设。回归通过只说明指定实现能够复现已知结果。不得将其用于实机控制或载人飞行。
