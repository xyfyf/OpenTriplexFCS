# V0.10 · Host verification / 主机验证

Historical measurements below cover the v0.10 experiment. See the [v0.11 review](../docs/v011/Review.md) and [partition comparison](avionics/README.md) for the current implementation. / 下列为历史记录。当前结果见 [v0.11 评审](../docs/v011/Review.zh-CN.md)与[分区对照](avionics/README.zh-CN.md)。

[Runtime](README.md) · [Scenario log](scenarios.log) · [Integrated C tests](tests/test_triplex10.cpp) · [Open requirements](TRACE.md)

**Recorded 15 December 2026 on Windows x64.** Zig 0.13.0, CMake 3.31.6, Ninja 1.11.1 and Python 3.12.16. Configuration T6, profile 810, centered CG, 2,400 kg, six nominal 10 kN limits. Figures below are deterministic software observations. No production tolerances or acceptance limits are implied.<br>
**环境与边界**　结果仅适用于上述版本、中心重心与合成输入。没有独立验证、实板时限、真实作动、载人飞行或适航验收结论。

| Check / 检查 | Observation / 实际结果 |
|---|---|
| Integrated command tracking with disturbances and injected faults / 带扰动与故障的跟踪 | 3,000 frames. Final 3D error 0.024774 m and absolute yaw error 0.000142 rad. This fixture includes faults beyond the CLI track example. |
| Three transfers / 三类备份接管 | Bias, two corrupted commands or loss of two IMU paths at frame 400. In each case 1,200 backup frames and final distance from origin 0.002119 m. |
| Reject and latch / 拒绝与闭锁 | 18 input, timing, authority or endpoint rejection cases retained the previous plant, allocator and committed endpoint state. The harness stops integration. |
| Shared height faults / 共同偏差 | At 15 s, final down is −0.000056 m with backup cross-checks and −1.012981 m with both backups lost. Peak unintended climb in the latter is 1.080026 m. |
| Six single-station failures / 六个单站失效 | Detected after 16 or 17 steps from injection. Each run has four frames with an unmet demand. Peak altitude loss across the six cases is 0.061713 m. This model has ideal readback. |
| Build, APIs and scenarios / 构建、链接、场景 | 10 CTest targets. The host API probe links 65 external functions declared across 16 headers with 28 implementation files. Separate CLI checks cover 13 scenarios and five invalid invocations. |
| Cyclic executive / 静态周期 | 1,000 primary callbacks, 250 at 20 ms and 50 at 100 ms. The virtual clock uses an assigned peak of 1,380 µs. Host profiling excludes idle time. No embedded timing claim follows. |
| APEX host contract / 分区接口契约 | Three build guards, 23 call-contract cases and 400 closed-loop frames with a scripted clock. No commercial operating system or target ran. |

The historical V0.9 controller used a prescribed isolation delay, different sensor plumbing and a different control law. Never use the difference in peak altitude loss between these releases as a measured improvement. A safety assessment needs aircraft-specific hardware, energy, aerodynamic and flight-phase assumptions and independent tests.<br>
V0.9 使用预设隔离延迟，观测链与控制律也不同。两版的最大掉高差不能用于宣传性能提升。两路备份和主通道仍共享故障域，备份自身不可用且其他来源共同出错时，系统可能持续提交错误指令。
