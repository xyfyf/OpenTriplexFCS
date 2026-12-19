# Simulation development entry point

[简体中文](README.zh-CN.md) · [Architecture and community roadmap](../docs/references/Simulation-Ecosystem.md)

For the current [24-error estimator and rate control](../docs/Algorithms.md), use a fresh default CMake build. The [standalone controller](../docs/Flight-Control.md) accepts sensor inputs directly. The lab command below pins 15-P to reproduce the archived v0.12 cases.

Run the six-tilt aircraft model, three logical lanes and ten receivers from source. Combine faults, declare expected outcomes and review frame-level evidence. The quick regression uses a C++20 compiler, CMake and the Python 3.10+ standard library.

## Start the lab with one command

Use CMake 3.20+, Ninja, Python 3.10+ and a C++20 compiler. Launch the [lab](lab.py) from the repository root. Replace `python3` with `python` or `py -3` as needed.

```sh
python3 -B simulation/lab.py --out ../triplex-lab
```

Open `../triplex-lab/review/english.html` in a browser. Compare the divergent propulsion station and surface receiver at frame 200. Under “Loss during climb” click the diagnostic bands to compare the first near-bound request, allocation threshold and aircraft motion limits.

- The default builds `triplex_node` and runs 38 short cases. Add `--full` for 42 cases including four 138 s conversions. Choose a fresh output directory outside the checkout. Windows users can add `--zig zig` or specify the full path to `zig.exe`.
- Reuse a build with `--build ../ot-host`. Add `--from-run ../triplex-lab/records` to verify existing records and regenerate reports. Use the original build, the same `--full` selection and a new `--out` directory.
- The lab audits the records, checks hazard cases and compares moments for four scenarios. New runs also [replay all three lanes](distributed/replay_lanes.py) with the selected engine. `--from-run` checks records without launching that engine. It rejects linked inputs and checks for file changes before publishing the local index. Full run data under `records` takes about 687 MiB. Keep builds, records and replays local.

Open `review/compare.html` for nine synchronized comparisons. In the first pair, jump to frame 282 to see the effect of adding a second window. Compare the alert masks, the measurements used and the height actually flown.

## Pick a question

| Question | Executable entry point | What to check |
|---|---|---|
| How does yaw balance affect lift? | [Yaw and force bounds](authority/Yaw.md) | Inspect a verified polygon for each of 30 CG and loss combinations |
| Can the response to a loss make things worse? | [Descent comparison](descent/README.md) | Run 29 or 339 synthetic cases. Compare confirmation, command limits, loss of votes and motion |
| Does the response persist after thrust returns? | [Derating and recovery](descent/Recovery.md) | Compare confirmation, false latches, rate backup and delivered requests in 62 or 290 cases |
| Does the virtual processor reproduce local decisions? | [Loss detection](peripheral/Loss.md) and [rate backup](peripheral/Rate.md) | Replay selected C++ functions on a big-endian Cortex-R5F instruction model |
| What reaches the aircraft when ten receivers vote locally? | [Distributed closed loop](distributed/README.md) | Reconstruct packets, votes, holds and allocation residuals in 38 short cases and four full missions |
| Can two timely timestamps still miss the vote? | [Physical cutoff](distributed/Timing.md) | Compare the five rows in `review/timing.html` at frames 200–203 |
| Can a rate discrepancy identify the bad source? | [Observability](observability/README.md) | Reproduce ambiguous observations and the false alerts from tighter thresholds |
| Do two builds agree? | [Compare recorded runs](comparison/README.md) | Check 94 exact columns and ten numeric differences across all frames |
| What happens if both height sources drift? | [Position, speed and inertial evidence](distributed/Height.md) | Compare detection, substitution and trajectory changes under the same faults |
| Does hover leave any control reserve? | [Static control authority](authority/README.md) | Compare trim, one-axis and simultaneous three-axis moment demands after a station loss |
| Where does the aircraft move after a refused frame? | [Post-refusal motion](continuation/README.md) | Compare three open-loop assumptions from three terminal prefixes |
| Does failure timing change which policy performs better? | [Loss during climb](sensitivity/README.md) | Compare crossing times and down speeds at 13 onset frames |
| Can delayed thrust feedback implicate a healthy station? | [Offline station diagnostics](feedback/README.md) | Compare fresh, delayed, frozen and incorrectly stamped measurements against local proposals |
| Can the numerical results be checked independently? | [Dynamics cross-check](reference/README.md) | Check single steps and 100-step windows and quantify moment changes from local selection |
| When can stale samples escape a check? | [Polling](peripheral/README.md) and [synthetic interrupts](peripheral/IRQ.md) | Separate task decisions from actual reception in 9 polling, 22 IRQ and 17 readback cases |
| How does a frame relate to a hazard? | [Offline replay](viewer/README.md) and [system safety review](../assurance/simulation/README.md) | Locate the first affected receiver and review evidence and limits for each layer |

The six cases below use the original centralized commit rule. Choose the first row above to let receivers continue through disagreement. The two runners have separate JSON formats, terminal conditions and receipts.

## Run six centralized cases

Run these commands from the repository root. This example uses Ninja and the same Python entry point on Linux and Windows.

```sh
cmake -S . -B ../ot-sim -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-sim --target triplex_scenario
python -B simulation/run.py --build ../ot-sim --out ../ot-sim-run
```

Use `--case simulation/scenarios/combined-split.json` to select a single case. Repeat `--case` to select several. Choose a new output directory. Each case retains the original JSON, complete CSV, standard error and a JSON receipt. The receipt hashes the original case, executable and trace, and records an LF-normalized trace hash for cross-platform comparison. Unexpected results retain the original records. An expected refusal can pass the regression while the hazard remains visible in the simulation result.

## Add a case

Copy the [combined link split](scenarios/combined-split.json) and edit its identifier, frame limit, events and checkpoints. Frames start at zero and events use the half-open interval `[start, end)`. Concurrent events of the same kind combine their masks by bitwise OR. Injection ends at the specified boundary. The flight logic still governs recovery and re-entry.

| Event | Additional fields | Behavior |
| --- | --- | --- |
| `imu-drop` | `lanes` | Fail virtual IMU reads |
| `path-drop` | `lanes`, `path` | Suppress copies from these sources on the selected path |
| `receiver-cut` | `lanes`, `path`, `receiver` | Suppress copies at the selected receiver |
| `monitor-veto` | `lanes` | Simulate a monitor revoking transmit grants |
| `station-loss` | `stations` | Simulate a loss of the specified propulsion stations |

`lanes` is a mask from 1 to 7 with P1 in the least significant bit. `stations` ranges from 1 to 63 with station 0 in the least significant bit. Paths are `a` and `b`. Receivers are numbered 0 to 9. Each case allows up to 27,600 frames and 128 events. The `expect` object records the number of commits, last stage, flight result and selected CSV values at important frames.

The Python checker independently reconstructs receiver source sets from the fault schedule and recorded transmit grants. It checks the copy count, ballot provenance, commits and checkpoints. The grants are observations. Command values and physical fidelity require separate validation.

## Related simulation levels

- **Host closed loop** — [Existing six-degree-of-freedom, navigation and link tests](../docs/v012/Guide.md).
- **Partition services** — [APEX host test doubles](../runtime/avionics/README.md) exercise startup, sampling, timeouts and commit.
- **Processor instructions** — [Cortex‑R5 and e500mc replay](../engineering/README.md) covers selected programs, big-endian ABI and serialization.
- **Logic and circuits** — [KiCad, RTL and passive circuit checks](../hardware/README.md).

Public scenarios use synthetic time. Physical environments, target worst-case execution time and aircraft installation compliance require applicable independent evidence.
