# T6-SW 0.9 | Flight control and navigation monitoring research

[简体中文](README.zh-CN.md)

[Overview](../README.md) · [Group summary](evidence/decisions_summary.csv) · [New closed-loop trials](evidence/decisions.csv) · [Build and test log](evidence/build.log)

**Finding.** Selecting one complete reference state per frame and comparing whole command vectors computed from that state restored agreement in the ordinary-noise trials. Two risks remain. A shared error can produce matching, incorrect commands. When agreement is lost, the simulation has no validated strategy for keeping the aircraft safe. No test sent commands to physical equipment.

## 1. Executable experiments

| Module | What the tests exercise | Limits |
|---|---|---|
| [State selection and proposal checks](flight/consensus.cpp) | Check timestamps, sequence, available thrust and configuration epoch on each lane. Choose a complete snapshot by support count and normalized distance. Each supporting lane runs the C++20 frame function on its own copy of the history. Recompute demand and check the six thrust values, residuals, optimality and isolation state. Update history only when at least two verified proposals agree. | The reference, algorithm, clock, plant and initial history are shared. Multiple executions provide no evidence of hardware independence. |
| [Height cross-check](flight/height.cpp) | Compare down-positive positions on a common local datum. Exercise an extra single reference and a selection from three pressure-derived heights. Account for observation time, age, outliers and missing readings. | This check is optional. Calling `t9_cycle` directly bypasses it. The three synthetic pressure observations can share errors with the navigation solution. |
| [Corruptions and rejections](tests/consensus.py) | Inject 161 mutations into commands, demand, residuals, epochs, masks, validity flags, timestamps and other fields. Check that rejected transactions leave history unchanged and repeated commits fail. | Assumes fixed port identities and one central committer. Network behavior, actuator readback and out-of-order reintegration remain untested. |
| [Faulted closed-loop runs](tests/sil9.py) | Run 810 trials in 15 groups. Record peak altitude loss, climb, final vertical offset, horizontal drift, reference position error, frames with unmet demand and the reason for stopping. | Near hover only. The harness prescribes the failed station and isolation time. It does not implement aircraft fault detection. |
| [Two processor architectures](tests/target9.py) | Run 301 comparisons per emulated Cortex-R5 and e500mc, including capability changes, one lost lane, a biased lane and eventual loss of quorum. Compare history, decision fields and three reports byte for byte. | Synthetic memory and instruction emulation only. No TMS570LC4357 or P3041 board was started. The replay excludes complete real-time scheduling of three filters. |

### Processing one frame

1. The research loop runs at 200 Hz with three synchronized input lanes. The single-path `Snapshot8` and `State8` interfaces remain available for regression. To match, samples must have the same acquisition time, isolation bits, epoch and per-station availability. Component limits are 0.20 m for position, 0.10 m/s for velocity, 0.02 rad for attitude and 0.05 rad/s for angular rate. These are experimental values. Asynchronous aircraft inputs remain untested.
2. A reference needs at least two supporters, including itself. The largest set wins. Ties favor the smallest summed squared normalized distance, then the lowest port index. Two supporters may each be close to the reference without being close to each other. The earlier V0.8 output comparison also used a 95 N per-propulsor limit. It stopped early in all 54 ordinary-noise trials. Sharing a reference removes discrepancies caused by different estimates and creates a common dependency.
3. A zero return from `t9_prepare` means the reports are ready. Only `t9_finish` can commit. It checks bounds, thrust rate on healthy units, unmet demand, force and moment residuals and numerical optimality. Two verified proposals must agree exactly on all six numerical values and the unmet flag. This equality rule assumes the same numerical environment. Applying it to dissimilar airborne processors would require separate analysis. Standard tests hold input snapshots fixed across both steps. Trusted identity and authentication across address spaces are outside the experiment.
4. In `Decision9`, `valid_inputs`, `supporters`, `verified` and `matching` are three-bit masks with lane 0 in the low bit. Both `reference` and `selected` use 3 for no selection. Final result codes are 0 for one committed frame, 1 for no state quorum, 2 for no command quorum and 3 for invalid arguments. Rejection preserves history and stops plant integration. It defines no airborne hold-last-command behavior.
5. The single height reference uses simulated truth with separately seeded noise. The three-reference experiment converts the filters’ pressure inputs to local height using a simplified formula. With three valid readings, use the median if at least one pair differs by at most 0.30 m. With two, average the agreeing pair. The age and discrepancy limits are 20 ms and 0.40 m. The pressure check changes validity only in test input copies. The harness then evaluates quorum.

## 2. Results and counterexamples

The trials assume 2,400 kg, a 10 kN available limit per propulsor, a 45 ms response time constant, a preset 140 ms isolation delay and one more frame of command queuing. Each group crosses nine center-of-gravity positions with six failed stations. Every trial includes complete failure of one propulsor. Reused seeds permit paired comparisons and preclude inferring independent failure probabilities. The observation window is five seconds after failure. A stop at frame 60 leaves just 0.30 s of observations.

| Event in the trial files | Reached 5 s | Observations |
|---|---:|---|
| `noise`, cold start | 54/54 | Maximum loss 0.417 m and drift 0.207 m |
| `noise`, 1 s warm-up and two new seed sets | 108/108 | Peak losses of 0.424 and 0.403 m. Both seed and warm-up changed, so their individual effects cannot be separated. |
| `clock1`, `gps_gap` | 54/54 each | Separate experiments. The first excluded one lane after a clock jump. The second removed GNSS updates on all three lanes for three seconds. |
| `cmd1` | 54/54 | The harness added 400 N to one command component on one lane for 50 frames. The final matching mask excluded that lane. |
| `clock2`, `cmd2` | 0/54 each | Two clock jumps removed state quorum. Two changed proposals removed command quorum. Both stopped at frame 60. |
| `common` | 54/54 | With no height check, a +1 m down bias on two position estimates passed. Peak uncommanded climb was about 1.027 m. |
| `bias_block`, `baro_bad` | 0/54 each | A single height reference caught the two biased estimates. A jump in that reference alone also stopped the simulation, exposing a shared failure point. |
| `bias_shared` | 54/54 | The single reference shared the bias of two estimates. The error went undetected. |
| `press_bad` | 54/54 | One of three pressure checks jumped. Injection occurred after the filter update. This does not characterize a physical sensor failure. |
| `press_block` | 0/54 | With two biased positions and unchanged pressure checks, only one lane remained. No commit followed. |
| `press_common` | 54/54 | Two positions and the corresponding pressure checks shifted together. The largest absolute final offset was 1.027 m. This is the priority common-cause counterexample. |

**540 runs reached the time limit and 270 stopped early.** Three groups of 54 reached five seconds with unintended climb. Completion alone says nothing about safety, ground contact, obstacle clearance or continued safe flight.

The [shared-error trace](evidence/demo_press_common.csv) places the center of gravity 0.12 m aft and 0.10 m left with the right tail unit failed. Final `down_m` is −1.003903 m, about 1.004 m above the reference plane. The [noise control](evidence/demo_noise.csv) and [loss of command quorum](evidence/demo_cmd2.csv) use the same station and seed. Charts sample every 20 ms. CSV traces retain 5 ms steps. Trace frame 1 is the end of the first integration step. Injection indices start at zero.

### Reading the result files

- In `decisions.csv`, `x` and `y` are center-of-gravity offsets in meters, positive forward and right. Station codes start with L or R for side and end with O, I or T for outboard, inboard or tail. `warmup_frames` precede failure. `stop_absolute` includes warm-up and uses −1 for no stop. `lane0` through `lane2` count selections, including warm-up.
- `peak_down_m` and `peak_up_m` are nonnegative excursions. `end_down_m` is signed. `drift_m` is peak horizontal distance, `peak_vspeed_mps` is peak absolute vertical speed and `max_selected_pos_error_m` is peak 3D error against simulated truth. An `unmet` flag indicates an unfulfilled demand in the model.
- The summary reports extrema over **completed trials only**. Empty extrema mean that no trial in the group completed. Use the detailed rows to inspect partial runs. Distinguish the three noise groups by warm-up and seed offset.

## 3. Audit trail

- Review [mutation cases](evidence/negative_tests.csv), [shared errors](evidence/common_error.csv) and [processor comparisons](evidence/target9.csv). Eight additional host assertions cover height timestamps and non-finite inputs.
- Earlier regressions are separate. See [432 truth-input trials](evidence/closed_loop.csv), [432 legacy selection trials](evidence/fusion.csv), [2,000 numerical cases](evidence/oracle.csv), [single-lane processor replay](evidence/replay.csv) and [navigation checks](evidence/navigation.json). The 54 driver checks use simulated buses. New closed-loop trials use a physical-quantity adapter. End-to-end verification from sensor registers to actuators remains open.
- Board execution time, segregation, dynamic tilt, landing after failure and compliance credit remain unresolved. Review the [board and HIL plan](../assurance/Bench.md) and [13 planned tests](../assurance/hil_cases.csv).

## 4. Rebuild from source

The archived results predate the C++20 migration and were recorded on Windows x64 with Python 3.12.16 and Zig 0.13.0. The current sources retain the C ABI used by the Python harness and the freestanding entry points.

From this directory, use the standard Python library and Zig 0.13.0 to compile and link without executing tests or rewriting evidence. Add `--host-only` to skip both freestanding images.

```powershell
python -B build.py --zig zig --out ..\t6-build --build-only
```

For a full experiment, **work in a disposable copy of this directory.** The harness overwrites evidence tables. Review [build.py](build.py), keep assertions enabled and put Zig on PATH or provide its absolute path.

```powershell
python -m pip install -r requirements.txt
python -B build.py --zig zig --out ..\t6-build
```

Add `--host-only` to skip instruction emulation. The corresponding replay CSVs will contain headers only. Rebuilding does not refresh the archived offline demo. A controlled airborne release would require independent verification, revision approval, tool assessment, timing and resource interference analysis and other project-specific evidence.
