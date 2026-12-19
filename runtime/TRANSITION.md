# TR10 · 离散过渡退出路径检查 / Discrete transition exit screening

This page covers the legacy T10 screen. The separate [v0.11 dynamic study](../docs/v011/Review.md) cannot grant a TR10 permit. / 本页仅针对原 T10 路径。[v0.11 动态倾转试验](../docs/v011/Review.zh-CN.md)不授予 TR10 许可。

**SW-17 保持 OPEN。** 本模块只检查给定合成表的内部可达性。它不生成倾转指令，不求解飞行动力学，也不批准过渡。当前近悬停演示没有可信的气动表，`tr10_permit_demo_transition()` 对两节点候选图实际调用检查器，在首条边的气动数据完整性检查处触发 `TR10_UNKNOWN`，返回 false。前端保持悬停限制。

**SW-17 remains OPEN.** This module checks reachability within supplied synthetic tables only. It generates no tilt commands, solves no flight dynamics and grants no permission to transition. The near-hover demo lacks a substantiated aerodynamic table. Its `tr10_permit_demo_transition()` calls the evaluator on a two-node candidate graph. The first edge fails the aerodynamic completeness check with `TR10_UNKNOWN`, returning false. The front end retains the hover restriction.

[接口 / API](include/transition10.h) · [图检查器 / Evaluator](src/transition10.cpp) · [单元测试 / Tests](tests/test_transition10.cpp) · [综合调用 / Integration](src/triplex10.cpp) · [追溯 / Traceability](trace.csv)

## 模型约定 / Model contract

| 输入 / Input | 约束与单位 / Interpretation |
|---|---|
| `nodes`, `edges` | 最多 12 个节点和 36 条有向边。每个非终点都要检查，独立于从何处开始。 / Up to 12 nodes and 36 directed edges. Check every nonterminal node, even one disconnected from other start points. |
| `known_mask`, `aero_known_mask` | 六位分别表示六个推进器的单独持续失效。所有节点和边都须明确六种情形。 / Six bits describe six separate persistent single-propulsor failures. Every node and edge must have a known disposition for all six. |
| `allowed_mask`, `exit_mask` | 前者表示当前失效可使用的边，后者表示终点在哪些失效下可用。禁止通行与条件未知分开表示。 / Edge permission and terminal availability depend on the fault. A known prohibition differs from missing information. |
| `after_loss[f]` | 非终点在失效 f 下可支持本段的功率 kW、后续可用能量 kJ 和净空 cm。 / At a nonterminal node under failure f, available power for the next leg in kW, remaining energy in kJ and clearance in cm. |
| `peak_kw`, `energy_kj`, `loss_cm` | 每段的峰值功率、能耗和保守净空损失估计。允许的边必须有正功率和正能耗，净空损失可为零。 / Leg peak power, energy expenditure and conservative clearance loss. Permitted legs need positive power and energy costs. Zero clearance loss is allowed. |
| `reserve_kj`, `reserve_cm` | 两项均为正值，覆盖到出口后仍须保留的余量。 / Both margins must be positive and remain available upon reaching the exit. |

表项使用无符号整数。调用方必须在生成表时保守取整，资源下界向下，需求上界向上。已知位仅描述输入是否完整，不能证明数据正确。终点是外部声明的边界条件，必须没有出边。终点后的飞行动作和所需资源由另一个验证任务处理。

Inputs use unsigned integers. Table generation must round available resources down and demand bounds up. A known bit indicates completeness only. Data validity requires separate evidence. Terminal nodes are externally declared boundary conditions with no outgoing edges. Flight actions and resource needs beyond those boundaries require separate verification.

## 计算与拒绝 / Evaluation and rejection

逐一固定失效编号，在允许边上反向拓扑排序。存在任何有向环时都拒绝该情形，包括另有旁路的环。终点可用时，初始后续代价为 (0, 0)。从终点向前推算。对于一条候选边和从其目标节点开始的一个可行后续方案，必须同时满足下列条件。

Fix one failure index at a time and build a reverse topological order over permitted edges. Reject any directed cycle for that failure, even one with a bypass. An available terminal starts with suffix cost (0, 0). Work backward. For each candidate edge and each feasible continuation from its destination, all three conditions must hold together.

```text
edge_peak_kw                          <= available_kw
edge_energy_kj + later_kj + reserve_kj <= available_kj
edge_loss_cm   + later_cm + reserve_cm <= available_cm
```

每个起点保留非支配的能量和净空损失组合。只有另一个真实组合在两项上都不更差时，才删除当前组合。不能混合两条不同路径的最优值。比较时将累加值提升到 64 位，确认不超出 32 位资源后才存回。每个节点最多保留 32 组代价，超出即拒绝。计算使用固定数组，不递归，不做堆分配。主机测试没有给出板级栈上界或最坏执行时间。

Keep nondominated energy and clearance-loss pairs at each origin. Discard a pair only if another actual continuation is at least as good on both resources. Never combine independent minima from different paths. Sums use 64-bit arithmetic and are stored only after comparison against 32-bit budgets. If more than 32 pairs must be retained at a node during evaluation, reject the plan. Storage is fixed, with no recursion or heap allocation. The host tests establish neither target stack bounds nor worst-case execution time.

| 结果 / Result | 含义 / Meaning |
|---|---|
| `TR10_PASS` | 所有非终点在每种单失效下至少有一条满足表内约束的有限路径。 / Every nonterminal node has a finite path meeting the supplied constraints for each separate failure. |
| `TR10_FORMAT` | 输入结构、限值、终点或边定义不合法。 / Invalid structure, limits, terminal definition or edge data. |
| `TR10_UNKNOWN` | 缺少至少一项节点或边的失效条件数据。 / Missing failure-specific node or edge information. |
| `TR10_CYCLE` | 排序无法完成，返回一个受阻节点，不保证它本身在环上。 / Ordering is blocked. The reported node may depend on a cycle without belonging to it. |
| `TR10_NO_EXIT` | 至少一个节点和失效组合没有满足联合资源条件的路径。 / A node and failure combination lacks a path meeting joint resource limits. |
| `TR10_FRONTIER_FULL` | 中间代价集合超出固定容量，无法给出肯定结论。 / The intermediate cost set exceeded fixed capacity. Feasibility remains undetermined. |

`Tr10Report` 在首次失败时记录原因、节点、失效列和可定位的边。无对应位置时使用 `TR10_NONE`。 `evaluated` 统计已经开始处理的非终点与失效组合。调用者必须提供非空报告。即使表内通过，也没有验证离散节点之间的轨迹、到达速度、过渡中瞬时故障、气动不确定性、推力响应、结构载荷、着陆点或机组任务。

`Tr10Report` records the first failure, the affected node, failure column and edge where identifiable. `TR10_NONE` denotes an inapplicable locator. `evaluated` counts nonterminal node and fault combinations whose evaluation began. A report pointer is mandatory. Even a passing table leaves inter-node trajectories, arrival velocities, failures between nodes, aerodynamic uncertainty, thrust response, structural loads, landing sites and crew tasks unverified.

## 复核 / Reproduction

在仓库根目录使用 Zig 0.13.0。Run these PowerShell commands at the repository root with Zig 0.13.0.

```powershell
$exe = Join-Path $env:TEMP 'test_transition10.exe'
zig c++ -std=c++20 -O2 -fno-exceptions -fno-rtti -Wno-missing-field-initializers -Wall -Wextra -Werror -Wconversion -Iruntime/include runtime/src/transition10.cpp runtime/tests/test_transition10.cpp -o $exe
if ($LASTEXITCODE -eq 0) { & $exe }
```

单元测试逐列覆盖六种单失效、边界恰好可行、资源差一个单位、局部功率不足、两个备选终点、缺数、成环、断开的起点、整数溢出防护和容量上限。正例有两个非终点和六种失效，共 12 项。反例中的后续代价分别为 (60 kJ, 10 cm) 和 (10 kJ, 60 cm)，首段耗用 (20 kJ, 20 cm)，余量 (10 kJ, 10 cm)。总预算 (40 kJ, 40 cm) 无解。[综合测试](tests/test_triplex10.cpp)的 `annunciation` 核查演示拒绝过渡和控制台提示。

Unit tests cover each of six failures, exact boundary acceptance, one-unit shortfalls, inadequate local power, alternate terminals, missing data, cycles, disconnected origins, overflow protection and frontier limits. The positive fixture checks two nonterminal nodes under six failures, giving 12 evaluations. A negative fixture has suffix costs of (60 kJ, 10 cm) and (10 kJ, 60 cm), first-leg costs of (20 kJ, 20 cm) and reserves of (10 kJ, 10 cm). Neither option fits a (40 kJ, 40 cm) total budget. The `annunciation` case in the [integration test](tests/test_triplex10.cpp) checks transition denial and the console indication.
