# APEX10 · v0.10 周期进程试验 / Historical process study

[Current v0.11 integration](README.md) · [现行 v0.11 接入](README.zh-CN.md)

本页仅描述历史 APEX10。单独运行时加 `--contract-only`。下文有关命令行的限制均以 v0.10 为准。当前命令行另支持 P11 外部资料审查。

This page describes the v0.10 APEX10 experiment. Use `--contract-only` to isolate the legacy contract. The target restrictions below refer to that version. The current driver also validates private P11 projects.

**主机试验，目标适配未完成。** VxWorks 653 和 INTEGRITY-178 是两个待评估的商业候选。当前没有供应商 SDK、BSP、分区配置或目标机证据。本目录不提供供应商代码、设备访问、签字或放行。

**Host experiment. Target integration remains open.** VxWorks 653 and INTEGRITY-178 are commercial candidates for evaluation. No vendor SDK, BSP, partition configuration or target evidence was supplied. This directory provides no vendor implementation, device access, sign-off or release authority.

[接入源文件 / Process](apex10.cpp) · [本地接口 / Local API](apex10.h) · [主机替身 / Host double](host/mock_apex.h) · [契约测试 / Tests](host/test_contract.cpp) · [运行脚本 / Runner](run.py) · [T10 回调 / Application](../src/triplex10.cpp)

## 使用方法 / Reproduction

从仓库根目录任选一条命令。默认先独立检查接口，再链接实际 T10 软件仿真。仅检查接口可加 `--contract-only`。用 `--temp-dir` 指定临时文件的现有父目录。无需联网或第三方内核。

Run either command from the repository root. By default the isolated contract test runs first, followed by a separate executable linking the actual T10 simulation. Add `--contract-only` for the isolated test or `--temp-dir` to specify an existing parent for temporary files. No network or third-party kernel is required.

```powershell
python -B runtime/avionics/run.py --zig zig
python -B runtime/avionics/run.py --cc clang++
```

主机回归使用严格 C++20 编译选项。23 个独立场景覆盖时窗边界、跳帧、时间倒退、等待超时、建进程、启动及分区模式错误，以及回调和报告失败。另一个进程在同一 APEX 替身上链接真实 T10 回调，运行 400 帧和 399 次周期等待。测试的时钟值来自脚本，打印的 `scripted_peak_end_ns` 不可用作算力或实时性指标。

The runner uses strict C++20 warnings. The 23 isolated cases cover timing boundaries, a skipped release, clock rollback, wait timeout, creation, start and partition mode failures, and callback and report errors. A separate executable links the actual T10 callbacks to the same APEX double for 400 frames and 399 periodic waits. The clock values are scripted. The printed `scripted_peak_end_ns` cannot establish CPU performance or real-time behavior.

## 标准接口和项目假设 / Standard services and local assumptions

标准名称核对依据为 ARINC Specification 653 Part 1, *Avionics Application Software Standard Interface, Required Services* 的 Partition Management、Process Management 和 Time Management 服务。依据项目选定的受控修订和供应商 C 绑定逐项核对。以下服务名遵循 APEX 术语。所有 `t10_*` 函数、`T10_*` 构建宏和 `A10_*` 诊断均由本项目定义。

The service names refer to Partition Management, Process Management and Time Management in ARINC Specification 653 Part 1, *Avionics Application Software Standard Interface, Required Services*. Check each declaration against the selected controlled revision and the supplier's C binding. Functions beginning with `t10_`, build macros beginning with `T10_` and `A10_` diagnostics are local project definitions.

| 服务 / Service | 接入行为 / Behavior |
|---|---|
| `CREATE_PROCESS`, `START` | 初始化阶段建立并启动一个周期进程，检查返回码。 / Create and start one periodic process during initialization. Check each return code. |
| `SET_PARTITION_MODE` | 在专用试验分区申请 NORMAL。成功后不依赖初始化函数继续执行。 / Request NORMAL for a dedicated test partition. Success requires no further work by the initialization routine. |
| `GET_TIME` | 取开始和结束时间，并与计划释放时刻比较。 / Compare start and finish times to the planned release. |
| `PERIODIC_WAIT` | 两次回调之间等待一个周期，任何非 NO_ERROR 返回值均结束试验。 / Wait between callbacks. Any return code other than NO_ERROR ends the trial. |
| `STOP_SELF` | 正常结束或出现运行期错误后停止本进程。真实平台异常管理和重启策略仍待定义。 / Stop this process after completion or runtime failure. Target health monitoring and restart policies remain open. |

本地入口 `t10_apex_install(first_release_ns, frames)` 仅允许在一个进程映像中初始化一次。初始化时调用 `t10_reset()`。周期进程依次调用 `t10_tick(k)`，最后一帧调用 `t10_report()`，并将报告耗时计入最后的结束检查。只在停止后读取 `t10_apex_review()`，没有实现并发读保护。主机替身让 STOP_SELF 返回以检查结果。实机上的进程退出、冷启动和热启动须按平台定义重新评估。

The project entry point `t10_apex_install(first_release_ns, frames)` permits one initialization per process image. Initialization calls `t10_reset()`. The periodic process calls `t10_tick(k)` in sequence and `t10_report()` on the last frame, including the report in the final completion check. Read `t10_apex_review()` only after the process has stopped. It has no concurrent reader synchronization. The host double returns from STOP_SELF for test inspection. Confirm process exit, cold start and warm start behavior separately on the selected platform.

| 项目试验条件 / Local test condition | 数值 / Value |
|---|---|
| 周期 / Period | 5,000,000 ns |
| 第 k 帧计划时刻 / Planned release of frame k | first_release_ns + k × 5,000,000 ns |
| 开始偏移 / Start offset | [0, 500,000) ns |
| 结束偏移 / Finish offset | [0, 3,500,000) ns |
| 每次运行 / Run length | 1–100,000 frames |

计划首帧必须从分区表取得，时基与 GET_TIME 一致。代码假设有符号 64 位纳秒。主机替身仅按脚本推进时间，没有上下文切换、抢占、跨分区竞争或预算强制。结束检查在回调后执行，无法撤销已经推进的仿真。超时后停止试验也不能代替飞机的安全响应。

The first release must be derived from the partition schedule on the GET_TIME time base. The source assumes signed 64-bit nanoseconds. The double advances scripted time without context switches, preemption, interpartition contention or budget enforcement. Completion checks occur after the callback and cannot undo a simulated step. Stopping a trial after an overrun establishes no safe aircraft response.

## 构建隔离 / Build isolation

- 只有主机入口定义 `T10_APEX_HOST_TEST`。主机头文件的类型布局、枚举和栈大小仅用于单元测试。负向编译检查覆盖无平台映射、同时启用两套绑定、将模拟头误作平台头三个情况。
- Only the host runner defines `T10_APEX_HOST_TEST`. Layouts, enumerations and stack size in the mock header are test fixtures. Negative compilation cases cover a missing platform mapping, mixed bindings and substitution of the mock header as a target binding.
- 可选目标源需要项目审查后的映射头 `T10_APEX_BINDING`，引入获许可的 APEX 声明并定义项目的 `T10_BINDING_REVIEWED`、`T10_TIME_IS_NS`、`T10_PRIORITY` 和 `T10_STACK_SIZE`。仓库未提供这个映射。宏只能阻止部分误构建，不能代替审查或授权。
- Target compilation would require a reviewed project header selected by `T10_APEX_BINDING`, bringing in the licensed APEX declarations and defining the local `T10_BINDING_REVIEWED`, `T10_TIME_IS_NS`, `T10_PRIORITY` and `T10_STACK_SIZE` settings. No such mapping is supplied. These checks prevent some build mistakes and grant no review or authorization.
- `--target vxworks653` 和 `--target integrity178` 都明确拒绝构建并返回 2。目标编译、链接、分区生成及安装由后续受控工程承担。主机脚本不回退到任何供应商内核。
- Both `--target vxworks653` and `--target integrity178` explicitly refuse the build with exit code 2. Target compilation, linking, partition generation and installation require a separate controlled integration project. The host runner has no fallback to a supplier kernel.

## 供应商证据请求 / Evidence to request from each supplier

| 候选 / Candidate | 必须索取并核实 / Obtain and verify |
|---|---|
| Wind River VxWorks 653 | 精确产品和 APEX 组件版本、选定处理器与板卡的受支持组合、BSP 及模块配置工具、APEX 声明和偏离清单、分区表生成与审查流程、该配置适用的审定支持资料及使用权。 / Exact product and APEX component versions, supported CPU and board combinations, BSP and module configuration tools, APEX declarations and deviations, partition schedule generation and review procedures, and rights to use configuration-specific assurance data. |
| Green Hills Software INTEGRITY-178 | 精确产品变型、目标处理器及核心激活方案、选配的 ARINC 653 接口包与版本、服务覆盖和限制、分区资源与内存映射配置、异常恢复机制、目标工具链和生命周期资料可获得范围。 / Exact product variant, target processor and enabled cores, selected ARINC 653 interface package and version, service coverage and limitations, partition resources and memory mapping, error recovery behavior, target toolchain and available life cycle data. |

两家均应提供受控版本标识、勘误和变更通知、时钟精度、释放偏差及执行上界、干扰和异常路径实测、栈和内存保护、DMA 权限、健康监控表、时间超限后处理、独立复核权限及长期支持期限。须在装机配置上另证 5 ms 截止期、时间与空间隔离。参见 [SW-10 追溯](../TRACE.md)。

For both candidates, request controlled configuration identifiers, errata and change notices, clock precision, release jitter and execution bounds, measurements under contention and exceptions, stack and memory protection, DMA permissions, health monitoring tables, overrun responses, independent review rights and support duration. Demonstrate the 5 ms deadline and temporal and spatial partitioning separately on the installed configuration. See the [SW-10 review](../TRACE.md).
