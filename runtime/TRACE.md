# RTM-020 → T10 · 需求追溯技术评审 / Requirements traceability review

**53 条均为开放项，合规关闭 0 条。** [逐条追溯表](trace.csv)将原始 V0.2 提案与当前主机研究代码及测试入口对照。本次为源码和测试设计评审，不授予独立验证、目标机、适航或放行信用。未见经批准的整机需求、物理隔离、实机最坏执行时间或装机试验证据。

**All 53 items remain open. Zero compliance closures.** The [row-level register](trace.csv) maps the V0.2 proposals to the current host research implementation and test entry points. This review covers code and test design. It grants no independent verification, target hardware, certification or release credit. Approved aircraft requirements, physical independence, target worst-case execution time and installation evidence are absent.

| 类别 / Area | 局部仿真 / PARTIAL_SIL | 仅相关 / RELATED_ONLY | 尚无实现 / NO_IMPLEMENTATION | 开放 / OPEN |
|---|---:|---:|---:|---:|
| 硬件 / Hardware HW | 2 | 7 | 7 | 16 |
| 软件 / Software SW | 20 | 8 | 0 | 28 |
| 整机 / Aircraft SYS | 2 | 3 | 4 | 9 |
| 合计 / Total | 24 | 18 | 11 | 53 |

## 如何核对 / Reading the register

- 表中前八列保留 RTM-020 的原需求、危害、父项、责任模块、测试族、验收准则和历史判断。原始文档为 V0.2 的 `02-Software.md`、`06-Trace.md` 及其英文登记表。历史判断仅表明旧基线状态。当前判断看 `status` 和 `evidence_class`。单条测试成功不会改变 OPEN。
- The first eight columns retain the RTM-020 identifiers, allocation, requirement text, test family, acceptance criterion and historical disposition from the V0.2 register accompanying `02-Software.md` and `06-Trace.md`. Read `status` and `evidence_class` for this review. A passing test cannot close a requirement.
- `PARTIAL_SIL` 表示至少一项要求行为有直接主机检查，硬件项限于软件替身。 `RELATED_ONLY` 仅指相邻机制、试验条件或反例，不能声称验收准则已经执行。 `NO_IMPLEMENTATION` 保留空路径，避免把无关测试列为证据。这些数字不能解释为完成比例或安全概率。
- `PARTIAL_SIL` indicates a direct host check of at least one requested behavior. Hardware rows cover software surrogates only. `RELATED_ONLY` points to adjacent logic, assumptions or counterexamples without exercising the acceptance criterion. `NO_IMPLEMENTATION` deliberately leaves path fields empty. Counts carry no completion percentage or safety probability.
- `source` 和 `test` 从此目录解析，`source_symbol` 和 `test_case` 定位代表性函数。测试入口用于复核代码，未附独立签署的执行记录。按 [Q01–Q05 原始定义](../docs/references/Architecture.zh-CN.md#test)分别建立时限、飞行响应、动力、端点一致性和机组处置判据。
- Resolve `source` and `test` from this directory. `source_symbol` and `test_case` identify representative functions. Test locators are provided for inspection and carry no signed run record. Establish timing, flight response, power, endpoint agreement and crew criteria separately under the [Q01–Q05 definitions](../docs/references/Architecture.md#test).

## 关键发现 / Findings that affect the next design decision

### 1. 时间和独立性 / Timing and independence

SDS-020 计划以 400 Hz 采集惯性数据，200 Hz 估计每次消费两个样本或等效积分量。[O10](OBSERVE.md) 每 5 ms 读取一次合成 IMU。寄存器设置的输出速率不等于完成了双样本采集。气压转换在 15 ms 后读出，更新帧需要重新传播最多四条记录。应在最重相位实测启动、采集、回放、三主两备、分配和监控的联合时限。当前按帧运行静态周期回调。[ARINC 653 APEX 主机契约](avionics/README.md)通过脚本时钟检查调用顺序和时间窗。尚未使用供应商内核，无法证明分区隔离、ECC、DMA 保护或目标板的 5 ms 截止期。关联 HW-01、HW-10、HW-13、SW-10、SW-24。

SDS-020 calls for 400 Hz inertial acquisition and a 200 Hz estimate using both subsamples or equivalent integrated increments. [O10](OBSERVE.md) reads one synthetic IMU sample every 5 ms. The device rate setting cannot establish dual sampling. A pressure result arrives 15 ms after triggering and can require replay of up to four records. Measure startup, acquisition, replay, all primary and backup lanes, allocation and monitoring at worst-case task coincidence. The static cyclic callback runs once per frame. The [ARINC 653 APEX host contract](avionics/README.md) checks sequencing and timing windows against scripted time. No vendor kernel was used. Partition isolation, ECC, DMA protection and the 5 ms target deadline remain unverified. See HW-01, HW-10, HW-13, SW-10 and SW-24.

### 2. 多数一致与共同错误 / Agreement and common errors

[综合试验](tests/test_triplex10.cpp)的 `shared_error` 应成对查看。两路主高度估计与高度参考共同偏移时，健康双备可提供替代参考。两路备份同时丢失时，错误多数可继续控制，试验专门保留 NED 向下坐标为负的非预期爬升反例。程序成功复现反例仍是未解决的危险。应对共享真值、参考来源、代码、算力、电源与安装区分别建立依赖和失效组合分析。关联 SYS-03、SW-12、SW-18、SW-19。

Read both branches of `shared_error` in the [integration test](tests/test_triplex10.cpp). When two primary altitude estimates and the height reference share a bias, the healthy backup pair can supply a substitute reference. Losing both backups allows the biased majority to retain control. The test deliberately preserves an erroneous negative down displacement. Reproducing that outcome leaves the hazard unresolved. Analyze dependencies and fault combinations across shared truth, references, code, computing resources, power and installation zones. See SYS-03, SW-12, SW-18 and SW-19.

### 3. 控制权限和端点 / Authority and endpoints

[集中选择器](src/triplex10.cpp)选择完整向量，[虚拟端点](src/endpoint10.cpp)将同一个已选向量编码为多个来源的记录。许可掩码不能证明独立发送方分别批准了相同内容。事务拒绝时仿真停止推进，因此没有展示缺票、部分执行或保持上一帧后飞机如何运动。应把命令来源、许可代次和隔离代次与六处实际动作读回绑定，在至少两个独立时钟域下测量混合输出与持续时间。关联 SYS-05、SW-07 至 SW-09、SW-27。

The [central selector](src/triplex10.cpp) chooses a complete vector. The [virtual endpoints](src/endpoint10.cpp) encode that selected vector for multiple source identities. A permit mask cannot establish separate approval by autonomous senders. Transaction rejection stops the simulated plant, leaving the aircraft response to missing votes, partial execution or retained commands unknown. Bind command source, permit epoch and isolation epoch to actual readback at all six stations. Measure mixed outputs and their duration across independent clock domains. See SYS-05, SW-07 through SW-09 and SW-27.

### 4. 物理边界和机组 / Physical limits and crew

[合成机体](src/plant10.cpp)只覆盖固定几何的近悬停。推力衰减不等于倾转卡滞。[分配结果复核](../engineering/flight/monitor.cpp)可以核对边界及残差，但数值最优仍可能存在未满足的需求。应先取得可持续功率、热限制、气动力和执行机构实测数据，再分别研究持续安全飞行与着陆、受控应急着陆、接地载荷和机组处置时间。关联 SYS-01、SYS-02、SYS-04、SYS-08、SW-13 至 SW-17、SW-21、SW-25、SW-26、SW-28。

The [synthetic plant](src/plant10.cpp) covers near hover with fixed geometry. Thrust decay cannot represent a tilt jam. The [allocation check](../engineering/flight/monitor.cpp) tests bounds and residuals. A numerically optimal result can still leave unmet demand. Obtain measured sustained power, thermal limits, aerodynamics and actuator behavior. Evaluate continued safe flight and landing, controlled emergency landing, touchdown loads and crew response times separately. See SYS-01, SYS-02, SYS-04, SYS-08, SW-13 through SW-17, SW-21, SW-25, SW-26 and SW-28.

### 5. 保护逻辑、过渡与提示 / Guards, transition and indications

- SW-14、SW-26、SW-28 的[保护逻辑](src/guards10.cpp)和[边界测试](tests/test_guards10.cpp)覆盖四个合成供电区、六个倾转轴及接地信号与慢车条件。功率检查发生在分配之后，无法保证分配器在功率不足时重新求出可行解。没有物理倾转反馈或接地动力学。
- The [guards](src/guards10.cpp) and [boundary tests](tests/test_guards10.cpp) for SW-14, SW-26 and SW-28 cover four synthetic power zones, six tilt axes and ground signals combined with idle intent. A power check after allocation cannot guarantee feasible reallocation during a shortage. Physical tilt feedback and contact dynamics are absent.
- SW-17 的[退出图检查](TRANSITION.md)只审查表内离散路径。示例因未知气动条件拒绝过渡。SW-21 的[控制台提示](src/annunciate10.cpp)提供来源、受限轴位图和诊断标签。位图没有正负方向，标签也未经过驾驶舱任务和机组处置时间验证。
- The [exit graph check](TRANSITION.md) for SW-17 covers discrete paths inside the table only. The demo rejects transition because aerodynamic conditions are unknown. The [console indication](src/annunciate10.cpp) for SW-21 gives the selected source, limited-axis mask and a diagnostic label. The mask lacks direction signs, and the labels have no cockpit task or crew response time validation.

### 6. 装载和放行 / Loading and release

[双槽仿真](LOAD.md)对 RAM 记录做撕裂写入和回退检查。量产装载需要在真实启动链和存储介质上证明映像真实性、机型兼容性、掉电恢复及空中维护写入隔离。后续每条记录应补充受控构型、验证程序、通过准则、原始数据散列、异常报告、独立审查和责任人。关联 HW-12、HW-15、SW-04、SW-22、SW-23、SYS-06。

The [dual-slot simulation](LOAD.md) checks interrupted writes and rollback of RAM records. Demonstrate image authenticity, aircraft compatibility, power-loss recovery and isolation from in-flight maintenance writes on the actual boot chain and storage. Add controlled configurations, verification procedures, pass criteria, raw data hashes, problem reports, independent review and ownership to each row. See HW-12, HW-15, SW-04, SW-22, SW-23 and SYS-06.

## 复核索引 / Review index

[控制律 / Control laws](CONTROL.md) · [双备 / Backup](BACKUP.md) · [端点 / Endpoints](ENDPOINT.md) · [综合入口 / Integrated test](tests/test_triplex10.cpp) · [地面试验计划 / Ground test plan](../assurance/Bench.md)

本表可核查需求到测试的关联。可重复的主机试验和符合性记录需分别管理。升版时重新核对标识、函数、构型和反例，避免沿用旧版本判断。

Use this register to inspect requirement-to-test links. Manage reproducible host experiments and compliance records separately. Recheck identifiers, functions, configurations and counterexamples at every revision before carrying any assessment forward.

## v0.11 supplement / v0.11 补充记录

The original mapping above is the v0.10 review. [50 new links](../docs/v011/trace.csv) join source symbols, executable tests, exact data predicates and remaining gaps. [trace11.py](../tools/trace11.py) checks all 53 parent IDs and 13 hardware test IDs. Multiple links can refer to one requirement. None changes the historical evidence class or closes a requirement.

以上保留 v0.10 评审。[50 条补充记录](../docs/v011/trace.csv)给出函数、试验入口、筛选条件与证据缺口。`predicate` 采用竖线分隔的等值条件，所有条件须同时成立。每条记录的 `expected_count` 为封存表中符合条件的行数。`UNTESTED` 使用短横线和零行。[校验工具](../tools/trace11.py)核对 53 项上游标识与 13 项实物试验标识，原证据等级与开放状态不变。
