# Static cyclic executive · 静态周期执行器

**Offline experiment.** The executive runs a synchronous call sequence over simulated data. The caller owns the clock and frame release. This module has no timer, dynamic memory, threads, operating-system calls or hardware access. All callbacks share the same address space and execution context. The schedule provides no physical separation, independent clocks, memory protection or preemption.

**离线试验。** 执行器以同步函数调用处理模拟数据，由调用方提供时钟和帧释放。该模块不使用定时器、动态内存、线程、操作系统调用或硬件。全部回调共用地址空间和执行上下文。周期表不提供物理隔离、独立时钟、内存保护或抢占能力。

[Contract / 接口](include/cyclic10.h) · [Dispatcher / 执行器](src/cyclic10.cpp) · [Tests / 测试](tests/test_cyclic10.cpp) · [Host example / 主机示例](scheduled.cpp) · [Build / 构建](CMAKE.md)

## Schedule · 周期表

One major frame spans 100 ms and contains 20 consecutive 5 ms frames. Phase is the absolute frame number modulo 20. The table is fixed at compile time. On a shared phase the order is primary computation, 20 ms service, then 100 ms service.

一个主周期为 100 ms，包含连续 20 个 5 ms 帧。相位为绝对帧号对 20 取余，周期表在编译时固定。任务同时到期时，依次执行主链、20 ms 服务、100 ms 服务。

| Work / 任务 | Phase / 相位 | Nominal rate / 标称频率 | Inclusive budget / 预算上限 |
|---|---|---:|---:|
| Computation / 主链 | 0–19 | 200 Hz | 3500 µs |
| Optional 20 ms service / 可选服务 | 3, 7, 11, 15, 19 | 50 Hz | 450 µs |
| Optional 100 ms service / 可选服务 | 19 | 10 Hz | 450 µs |

A start may be 0–250 µs after its planned release. Early starts are rejected. On the busiest phase, the sum of the three budgets and the late-start allowance is 4650 µs. Final sampled completion must be **strictly before** the next release. The remaining 350 µs is an assumed allowance. It has no measured worst-case basis.

起点允许相对计划释放时刻迟到 0–250 µs，提前启动会被拒绝。最繁忙相位的三项预算与启动迟到上限合计 4650 µs。末次采样必须**严格早于**下一次计划释放。剩余 350 µs 是设计假设，尚无最坏时序实测依据。

## Calling sequence · 调用顺序

1. Initialize one `Cy10` with `cy10_reset` and separately reset the simulated application. Optionally call `cy10_bind` before the first frame. A null service pointer disables that service. Binding is refused after startup or while busy or latched.
2. Call `cy10_run` once per intended frame. Begin at frame 0 with an absolute `release_us` in the caller's time base. Increase the frame by one and planned release by exactly 5000 µs. A skipped or repeated frame latches a fault. There is no catch-up loop.
3. The clock callback returns nondecreasing unsigned 64-bit microseconds. Equal readings are allowed. A reading of `UINT64_MAX`, a regression or an unrepresentable next release is rejected. Widen any wrapping hardware-derived counter outside this module before supplying timestamps.
4. The executive samples at entry, after each executed callback, and at final completion. A frame takes three clock reads with no services and five when both run. Task durations are differences between adjacent readings, including dispatch overhead. `elapsed_us` and `peak_us` start at planned release, including lateness. The final sample excludes later counter updates and function return.
5. A nonzero return latches the first failure until explicit reset. Inspect `reason`, `failed_frame`, `failed_task` and `task_code`. Frame and service counters advance only on complete success. The executive cannot undo arbitrary callback side effects. The v0.11 example stages all simulated state until success. Discard the failed run and reset both application and executive before a new experiment.

1. 用 `cy10_reset` 初始化一个 `Cy10`，另行复位仿真应用。首帧前可以调用 `cy10_bind`，空指针对应的服务关闭。运行开始后、执行中或闭锁时拒绝修改绑定。
2. 每个计划帧调用一次 `cy10_run`。帧号从 0 开始，`release_us` 为调用方时基中的计划绝对释放时刻。下一帧序号加一，计划时刻严格加 5000 µs。漏帧或重复帧闭锁，不补跑。
3. 时钟回调返回单调不减的无符号 64 位微秒数，允许相邻时间相同。读数为 `UINT64_MAX`、时间倒退或下次释放时刻不可表示时拒绝。若时间源会回绕，调用方需先扩展计数。
4. 执行器在入口、每个已执行的任务回调结束和整帧结束时采样。无服务时每帧读取三次，两项服务均执行时读取五次。任务时长取相邻读数之差，包含调度开销。`elapsed_us` 和 `peak_us` 自计划释放时刻起算，包含迟到时间。最后一次采样之后的计数器更新和函数返回不在测量内。
5. 非零返回使首个故障保持闭锁，需显式复位。诊断字段为 `reason`、`failed_frame`、`failed_task`、`task_code`。帧计数和服务计数仅在整帧成功后递增。执行器不能撤回任意回调已经产生的副作用。v0.11 示例在帧成功前仅改动仿真候选映像。失败后丢弃该次运行，重新试验前同时复位应用和执行器。

Use a single owner. Callbacks must return, must not reset or mutate the executive, and must not call it concurrently. A nested `cy10_run` on the same object is detected, including from a clock callback. This is a synchronous guard. It cannot stop a hung callback, detect a permanently stopped caller without a subsequent release, guarantee clock accuracy or resolve a data race.

每个实例只允许一个调用方。回调必须返回，禁止在回调中复位、改写执行器或并发调用。相同实例嵌套进入 `cy10_run` 会被检出，包括从时钟回调重入。同步检查无法中断不返回的任务，无法在没有下一次释放时检出调用方永久停摆，也不保证时钟准确或解决数据竞争。

## Reproduction · 复现

After [configuring the build](CMAKE.md), use its output directory in place of `../opentriplex-zig`. Windows uses the same target names with .exe suffixes for direct execution.

按[构建说明](CMAKE.md)完成配置后，将 `../opentriplex-zig` 换为实际构建目录。Windows 直接运行时使用同名 .exe。

```sh
cmake --build ../opentriplex-zig --target triplex_schedule test_cyclic10
ctest --test-dir ../opentriplex-zig -R "^(triplex_schedule|test_cyclic10)$" --output-on-failure
../opentriplex-zig/triplex_schedule
../opentriplex-zig/triplex_schedule --profile
```

The default host example calls [s11_start and s11_prepare](src/stage11.cpp). Services inspect the pending image. `s11_commit` follows successful dispatch, outside the measured callback window. Errors invoke `s11_abort`. The virtual clock advances by 1200 µs per computation, 80 µs per 20 ms service and 100 µs per 100 ms service. Expected results are 1000 frames, 50 major frames, 250 and 50 service calls, and a 1380 µs virtual peak. The independent test also runs 1000 integrated frames with synthetic jitter and a 1400 µs maximum. It exercises late or early releases, repeated or skipped frames, clock faults, reentry, budget and deadline boundaries, and callback failures.

示例调用 `s11_start` 和 `s11_prepare`，服务检查暂存映像。成功返回后才调用 `s11_commit`，该切换不在回调计时窗口内。失败调用 `s11_abort`。虚拟时钟为主链、20 ms 服务、100 ms 服务分别增加 1200、80、100 µs。预期为 1000 帧、50 个主周期、两类服务分别 250 次和 50 次，虚拟峰值 1380 µs。独立测试另以合成抖动执行 1000 个集成帧，最大值 1400 µs，覆盖迟到、提前、重复、漏帧、时钟错误、重入、预算及截止期边界和回调失败。

`--profile` measures unpaced host execution against a synthetic release schedule. It can fail under host load. Neither virtual timestamps nor host timing establish target worst-case execution time (WCET), real-time scheduling, fault containment or airworthiness.

`--profile` 基于合成释放计划测量不按实时节拍等待的主机执行时间，主机繁忙时可能触发超时。虚拟时间和主机测量均不能证明目标板最坏执行时间（WCET）、实时调度、故障隔离或适航符合性。
