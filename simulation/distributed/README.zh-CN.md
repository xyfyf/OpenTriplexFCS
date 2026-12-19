# 三通道、十个接收端和一架模拟飞机

[English](README.md) · [仿真入口](../README.zh-CN.md) · [交互回放](../viewer/README.zh-CN.md) · [安全评审](../../assurance/simulation/README.zh-CN.md)

## 可选低速下降试验

[失站下降对照](../descent/README.zh-CN.md)单独生成场景，默认控制仍按原航线跟踪。将 `descent` 设为 `isolate`、`direct`、`local` 或 `endpoint`，可对 0、3 号站启用[通道本地判据](descent.cpp)。`confirm_frames` 取 3 或 6。`sample` 和 `windowed` 支持两种长度，`integrated` 需要 6。`feedback_noise_n` 取 5、25 或 50 N。`thrust_tau_ms` 在 45 至 250 间取整数，只传给机体。省略时沿用原始量化和 45 ms 的时间常数。

四项高度检查均启用后，主动下降可将 `coast_ms` 设为 500。`coast_control: true` 还会在确认前约束用于控制的本地高度副本。辅助源不可用的告警保留。私有轨迹可增加 `descent`、`coast` 和 `coast_control`，OT12 格式及 104 列摘要保持不变。[独立复算](descent_check.py)从历史观测和已发提案重建证据。事件不能在运行中切换策略。

[恢复试验](../descent/Recovery.zh-CN.md)增加两种六区间证据。`sustained` 检查末段加速度与对侧推力，`compensated` 另估计其他五站的响应。`rate_backup: true` 需要启用 `coast_control`。三路分别维护从静止开始的惯性历史，只有失站确认后才能采用备份垂速。该试验在私有轨迹中增加 `rate_backup`，每路依次为起始积分有效、连续可信数、持续区间数、就绪、已用、拒绝、恢复、惯性积分垂速、备份垂速。拒绝与恢复只在退出当帧置位。详见[实现](rate_backup.cpp)和[逐帧复核](rate_check.py)。

**第 200 帧，十个接收端都有多数票，飞机收到的整组指令却可能没有任何一条通道提出过。** 这是 [station-split](cases/station-split.json) 的可复现结果。在本实验中，各接收端只更新自己的执行器。即使选源不一致，飞机也会按实际拼出的指令继续运动。

## 先看第 200 帧

从仓库根目录运行。需要 Python 3.10 以上版本、CMake 3.20 以上版本、Ninja 和 C++20 编译器。Windows 可按 [PowerShell 构建指南](../../docs/v012/Guide.zh-CN.md)配置 Zig。请使用新的输出目录，在本机用浏览器打开 `station-split.html`。

```sh
cmake -S . -B ../ot-host -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-host --target triplex_node
python -B simulation/distributed/run.py --build ../ot-host --case simulation/distributed/cases/station-split.json --out ../ot-one
python -B simulation/viewer/build.py ../ot-one/station-split --out ../station-split.html
```

选择 4 号推进站。它只收到 P2、P3，选 P2。其他九端选 P1。向前移一帧，再跳到第 220 帧，观察可参投来源的变化。对照 [isolated-view](cases/isolated-view.json) 的 9 号舵面端。该端也有不同选源，但对应的舵偏值相同。

## 完整回归

```sh
python -B simulation/distributed/test_distributed.py --build ../ot-host
python -B simulation/distributed/run.py --build ../ot-host --out ../ot-all --full
python -B simulation/distributed/run.py --build ../ot-host --verify ../ot-all --full
python -B simulation/distributed/test_replay_lanes.py --build ../ot-host
python -B simulation/distributed/replay_lanes.py --build ../ot-host --run ../ot-all --full
python -B assurance/simulation/distributed.py --run ../ot-all --full
python -B assurance/simulation/test_distributed.py --run ../ot-all --full
```

省略上面所有 `--full` 可仅跑 38 个短场景，共 30,778 帧。完整回归增加四条 138 s 任务，共 **42 例、141,178 帧**，输出约 687 MiB。可重复指定 `--case` 选择自定义文件。复核时使用相同输入集合、工具和可执行文件。

每例写出原始 `scenario.json`、逐帧 `trace.jsonl`、104 列 `summary.csv`、`receipt.json` 和本机诊断 `stderr.txt`。`--verify` 只读复核已有记录，不重启 C++ 仿真。它解析报文、重建选源和指令、复算运动，并核对程序、脚本和记录的摘要。[通道重放](replay_lanes.py)另外执行可信本地构建的三条通道和机体，精确比较报文字节、未发送通道的输出、原始与替代估计、惯性证据、控制分配和机体状态。它用记录的请求驱动机体，仍需独立核对表决。D307 私有进程协议需配套构建并重新生成记录。回执无签名。请将运行目录、生成的 HTML 和日志放在仓库外。

## 每 5 ms 发生什么

```mermaid
flowchart LR
    P["六自由度机体 · 1 个进程"] --> S["虚拟传感器和作动器反馈"]
    S --> L["P1 / P2 / P3 各 1 个进程<br/>估计 → 控制 → 分配 → 监控"]
    L --> A["路径 A"]
    L --> B["路径 B"]
    A --> V["10 个接收进程<br/>校时、去重、表决、保持"]
    B --> V
    V --> M["6 组推力和倾角 + 4 路舵偏"]
    M --> P
    M -.-> R["离线数值复算和安全评审"]
```

1. [调度器](execute.py)推进统一的合成时间。每条[通道](lane.cpp)拥有单独的设备、导航滤波、控制律、分配器和许可状态。虚拟器件接收同一帧的机体真值、作动器反馈和动压。控制器只从测量、估计与预装直线航迹构造请求。该构型假定质量 2,400 kg、零重心偏移、静风和固定几何。
2. 每个允许发送的通道在本地第 3,200 µs 释放两份 [OT12](../../hardware/sil/transport12.cpp) 报文。每份 272 字节，含代次、帧号、时间戳、状态、指令和 CRC32C。A、B 默认延迟分别为 100、200 µs。发送时钟偏差改变物理发送时刻，接收时钟偏差改变本地到达时间戳。帧号必须匹配，年龄须在 0–200 µs 内，含边界。跨帧滞留的报文在重启后仍可到达。
3. [接收端](receiver.cpp)按通道去重。三路均相容时选择与另外两路总距离最小的提案。只剩两路相容时选用相容组的一个成员。端点 0–5 分别更新一站推力与倾角，6–9 各更新一个舵面。缺少相容对则保持上次输出，首次收件前使用初始悬停配平。未设保持时限，这可能导致持续使用过时指令。
4. 调度器直接拼接 16 项请求，无全局否决或回滚。[机体进程](worker.cpp)用两次 RK4 子步推进 5 ms。基线将本帧所选指令用于整个区间。报文延迟会影响接收资格，基线积分未计入帧内的传输与计算等待时间。可选 [`latch_us`](Timing.zh-CN.md) 在假设物理时刻关闭本帧收件，在此之前使用上次请求。`station-loss` 只改变机体推力响应，控制器没有直接读取故障表。离线[表决复核](ballot.py)、[逐帧审计](audit.py)和[独立积分](../reference/README.zh-CN.md)只观察结果。
5. 三个通道、十个接收端、一个机体共 14 个 C++ 子进程，另有 Python 调度器。进程分离可隔离各自内存状态。它们共享主机、代码、模型、场景时基和帧边界。时钟漂移只影响报文时序。进程卡死会中止宿主试验。`lane-pause` 是显式注入，不能证明异步调度、真实最坏执行时间或物理独立性。

[原集中式台架](../README.zh-CN.md)在提交前比较十端决定，本实验保留每端实际输出。两者的重入、供电、能源、退出管理和故障识别逻辑不同。不得把两条轨迹当作只有“全局投票”一个变量的等价试验。

## 可复现的反例

| 对照 | 观测和边界 |
|---|---|
| `station-split` / `isolated-view` | 225 帧中分别有 17 / 16 帧选源不同。实际整组指令偏离全部已发提案分别为 17 / 0 帧。逐值不等不代表力矩差超限。 |
| `gap-strict` / `gap-revalidate` | 第 200 帧仅端点 4 缺两票。默认策略保持到第 799 帧，共 600 帧。可选策略保持 1 帧，第 201 帧恢复。 |
| `gap-reboot` / `gap-small-common-error` | 缺票后有新的发送代次，禁止快速恢复。共同下向偏差 100 mm 仍可能通过恢复检查。三个惯导同时漏读一帧也可能恢复，详见[负例](test_distributed.py)。 |
| `pause-reboot` / `late-task` / `in-flight-copy` | 冷启动清除原通道状态。超时锁存至重启，跨帧旧包被拒绝，重入复核期间再次漏读将重新计数。 |
| `sender-drift` / `receiver-drift` | 单发端漂移可只损失一路副本。接收端 9 在第 211 帧失去全部有效来源，时钟复原后仍保持至试验末。 |
| `single-bias` / `common-bias` | 从第 200 帧开始，向一个或全部通道的估计下向位置叠加 0.5 m。单通道被隔离。三路偏差一致时仍获三票，末帧相对高度约 +0.191 m。 |
| `common-bias-reference` / `common-bias-tracker-lost` | 启用量化高度参考和垂速积分核查时，末帧高度约 −0.00025 m。若跟踪参考先丢失，失效锁存，回退到主估计，错误上升重现。两个辅助来源同样依赖合成真值。 |
| `reference-drift` / `primary-drift` | 单凭垂速差无法定位错误来源，否决规则可能误弃健康参考。 |
| `gradual-inertial` / `gradual-dual` | 共同渐变漏过 100 ms 窗口。增加长窗口后，第 282 帧三路均标记辅助垂速异常。两组最终执行请求逐帧相同。[复现各组导航对照](Height.zh-CN.md)。 |
| `stepped-reference` / `successive-faults` | 后一组主故障恢复后，第 289 帧结束成对替代。两组都于第 629 帧否决随后发生故障的辅助源。先前的恢复期相差一帧，可能改变对后续故障的处置。 |
| `loss-during-climb` / `loss-feedforward` | 第 1,000 帧失去 0 号站。两例于第 1,039 帧出现推力请求接近边界，首次分配残差超阈为第 1,043 / 1,044 帧。两例分别在第 1,527 / 1,529 帧穿越假设平面。五项机体越界标志均未触发。 |

第 5 秒失站时，基线和前馈分别有 433 和 436 帧至少一个已发送提案的分配残差超阈。最大单站推力请求步变约 1,777 和 2,219 N。穿越平面所在区间的**末样本**向下速度约 2.537 和 2.613 m/s。穿越插值和其他失效起点见[敏感性分析](../sensitivity/README.zh-CN.md)。该平面位于悬停原点下方 0.75 m。模型未包括地效、起落架或接触冲击。[原台架拒绝后的开环续算](../continuation/README.zh-CN.md)采用另一组假设。

## 爬升前馈的代价

可选 `climb_feedforward` 对预装航迹相邻两个爬升率设定值求差，除以 5 ms，限幅 ±0.5 m/s²，一阶滤波系数 0.10。只在请求归零且尾项低于 1e−14 m/s² 时将其清零。合成加速度继续限制在 ±2 m/s²。没有使用未来测量。

| 同一条标称直线任务 | [基线](missions/conversion.json) | [启用前馈](missions/conversion-feedforward.json) |
|---|---:|---:|
| 初段及爬升调平，帧 0–3599，最大绝对高度误差 | 0.24673 m | 0.02046 m |
| 加速、倾转、巡航及回转，帧 3600–23799 | 0.19555 m | 0.19568 m |
| 下降与末端悬停，帧 23800–27599 | 0.16400 m | 0.01485 m |
| 高度误差绝对值超过 0.2 m 的帧数 | 1,014 | 0 |
| 单站推力请求最大相邻帧变化 | 54.75 N | 56.55 N |
| 至少一站请求接近边界的帧数 | 428 | 428 |

前馈在两个高度变化段改善了跟踪，转换段峰值略增，失站时的下沉速度取决于故障起点。保留默认关闭。0.2 m 只用于本次诊断。未观测的阶段在回执里为 `null`。

[第三条完整任务](missions/conversion-monitor.json)启用两个惯性时间窗口，未注入故障。同一构建下，27,600 帧的请求与运动和基线完全相同。单条任务不足以评估误警率。

## 写一个场景

复制[示例](cases/gap-revalidate.json)，保留 `schema` 为 `opentriplex-distributed-1`。文件上限 128 KiB，`id` 为 1–48 个小写字母、数字和连字符，以字母或数字开头，避免保留设备名。`frames` 为 1–27,600。事件上限 128 个，区间取从零开始的 `[start,end)`。`lanes` 是 1–7 的位掩码，P1 对应最低位。`stations` 是 1–63，最低位为站 0。`receiver` 为 0–9，`path` 取 `a` 或 `b`。

| `kind` | 额外字段 | 效果 |
|---|---|---|
| `imu-drop` / `monitor-veto` / `task-late` | `lanes` | 惯导读取失败、监控否决或任务迟到 |
| `lane-pause` / `restart` | `lanes` | 暂停结束后冷启动，或显式重启一帧。相同通道的暂停与重启不能重叠 |
| `down-bias` / `tracker-drop` | `lanes`，前者加 `mm` | 下向估计偏差合计不超过 ±10,000 mm。丢参考需 `height_check: true` |
| `primary-drift` | `lanes`、`mmps` | 在滤波输出叠加下向位置线性漂移和对应的恒定垂速偏差 |
| `tracker-bias` / `tracker-drift` / `doppler-bias` | `lanes`，位置阶跃加 `mm`，其余加 `mmps` | 在量化前叠加辅助位置阶跃、位置斜坡或垂速偏差。需要启用 `height_check` |
| `path-drop` / `receiver-cut` | `lanes`、`path`，后者加 `receiver` | 路径或单个接收端丢副本 |
| `delay` | `lanes`、`path`、`receiver`、`extra_us` | 增加 1–10,000 µs，总延迟上限 10,200 µs |
| `lane-drift` / `receiver-drift` | `lanes` 或 `receiver`，加 `ppm` | 速率 ±10,000 ppm，下一帧生效，累积时差限制 ±1 ms |
| `station-loss` | `stations` | 失效站目标推力归零，实际作动器有滞后 |
| `station-cap` | `stations`、`thrust_n` | 指定站限推至 1–6999 N 的整数上限，锁存前后均适用。原始请求保留，同站同帧的失效和降额互斥 |

`height_check` → `rate_guard` → `inertial_guard` → `dual_window` 默认关闭。按顺序启用，可比较位置、垂速分歧、惯性增量和增加 1 秒窗口后的效果。每条通道的位置与垂速合计偏差限制为 ±10 m 与 ±1 m/s。斜坡从零开始，`end` 时移除整个误差项。

可选 `gap_policy` 默认 `strict`。隔离一路后，另外两路须有参投资格且三路连续相容 20 帧，才能重新加入。两路都被隔离时无法用这条规则互相恢复。`one-frame` 允许连续 20 个完整决定后仅一次缺票，在下一帧检查三路全到、彼此相容、均与本端上次批准的完整提案相容，缺票帧和复核帧均不能有拒包或代次变化。此项无法识别共同原因。

`expect` 包括 `status`、`attempts` 和 1–128 个不同帧的 `checkpoints`。各检查点写 `frame` 和 `check`，整数精确相等，实数用闭区间。`HORIZON` 表示时域结束，`GROUND` 表示参考点达到假设平面，`NUMERIC` 为下一步积分不可用，保留上次有效状态。通过测试只说明观测符合预期。

可选 `latch_us` 在 3,200–4,999 微秒之间取整数，指定统一物理截止时间。`gap_policy: "two-clean"` 需要该字段，要求缺票时保留一个来源，下一帧检查一致性，再连续复核两帧。对照前请先看[时序假设与负例](Timing.zh-CN.md)。

## 读摘要时注意

- 每帧 5 ms。第 k 帧的提案来自区间起点，运动状态和高度误差按区间终点与同刻目标比较。`measured` 标记有效测量，`sent` 标记已发提案。`raw_error_m` 和 `peak_down_error_m` 分别统计这两组的最大下向误差。空集合记录 0，须先读对应掩码。
- `primary_step`、`doppler_step` 分别表示本帧主、辅垂速与惯性增量不符的通道。`reference` 标记替代位置的通道，`pair_used` 标记同时替代垂速的通道。`unavailable` 表示辅助参考不可用。
- `seen4`、`eligible4`、`votes4` 和 `winner4` 分别表示 4 号端点看到的来源、获准来源、票组和选源编号。0、1、2 对应 P1、P2、P3，3 表示保持。`held`、`revalidated` 用端点掩码。`off_vector` 要求至少存在一份已发送提案。
- `allocation_limited` 给出已发送且绝对残差超阈的通道。总推力阈值 150 N，滚转、俯仰、偏航力矩阈值依次为 150、150、50 N·m。`peak_force_residual_n` 和 `peak_moment_residual_nm` 为这些提案中的全体绝对峰值，`sent=0` 时无样本。`thrust_bound` 标记拼接请求 ≤1 N 或 ≥6,999 N 的推进站。`limits` 仅检查机体滚转、俯仰、偏航、迎角和垂速。
- `allocation` 是仅供审计的旁路记录。每条已发提案记录残差掩码、四个需求量和四个残差。审计用报文、几何与反馈核对需求减可实现量的算术，未独立推导飞行目标或证明剩余控制权。分配告警本身不触发本实验的退出策略。

[场景校验代码](profile13.py) · [接收端排列和边界测试](test_receiver.cpp) · [独立数值复算](../reference/README.zh-CN.md) · [持续集成](../../.github/workflows/verify.yml)
