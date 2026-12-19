# Three lanes, ten receivers and one simulated aircraft

[简体中文](README.zh-CN.md) · [Simulation entry point](../README.md) · [Interactive replay](../viewer/README.md) · [Safety review](../../assurance/simulation/README.md)

## Optional low-speed descent experiment

The [descent study](../descent/README.md) generates a separate selection of scenarios. The default remains normal route tracking. Setting `descent` to `isolate`, `direct`, `local` or `endpoint` enables [lane-local detection](descent.cpp) on stations 0 and 3. `confirm_frames` accepts 3 or 6. The `sample` and `windowed` evidence policies support either length, `integrated` requires 6. `feedback_noise_n` accepts 5, 25 or 50 N. `thrust_tau_ms` is a plant-only integer in [45, 250]. Omission gives the original quantization and a 45 ms time constant.

With all four height checks enabled, active descent can set `coast_ms` to 500. `coast_control: true` also bounds the controller’s local height copy before confirmation. The unavailable-source warning persists. The private trace adds optional `descent`, `coast` and `coast_control` fields. The OT12 format and the 104 summary columns are unchanged. [Independent checks](descent_check.py) reconstruct local evidence from earlier samples and publications. No case can switch policy through an event.

The [recovery study](../descent/Recovery.md) adds two six-interval policies. `sustained` checks recent acceleration and the opposite station. `compensated` also estimates the other five stations’ response. `rate_backup: true` requires `coast_control`. Each lane integrates from a stationary start and can use that rate only once loss is confirmed. The optional `rate_backup` trace row contains anchor validity, trusted count, age, readiness, use, refusal, recovery, integrated rate and backup rate, in that order. Refusal and recovery mark only the exit frame. See the [implementation](rate_backup.cpp) and [independent check](rate_check.py).

**At frame 200 all ten receivers have a quorum. The aircraft can still receive a command vector that no lane proposed.** Reproduce this in [station-split](cases/station-split.json). Each receiver updates only its own effector. Motion continues with the assembled requests even when receivers choose different sources.

## Inspect frame 200

From the repository root, use Python 3.10+, CMake 3.20+, Ninja and a C++20 compiler. Windows users can configure Zig as in the [PowerShell guide](../../docs/v012/Guide.md). Choose a fresh output directory. Open `station-split.html` locally in a browser and select English.

```sh
cmake -S . -B ../ot-host -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-host --target triplex_node
python -B simulation/distributed/run.py --build ../ot-host --case simulation/distributed/cases/station-split.json --out ../ot-one
python -B simulation/viewer/build.py ../ot-one/station-split --out ../station-split.html
```

Select station 4. It hears only P2 and P3 and chooses P2. The other nine receivers choose P1. Step back one frame, then jump to frame 220 and compare eligible sources. In [isolated-view](cases/isolated-view.json) surface receiver 9 also chooses a different source but the corresponding deflection is identical.

## Run the regression

```sh
python -B simulation/distributed/test_distributed.py --build ../ot-host
python -B simulation/distributed/run.py --build ../ot-host --out ../ot-all --full
python -B simulation/distributed/run.py --build ../ot-host --verify ../ot-all --full
python -B simulation/distributed/test_replay_lanes.py --build ../ot-host
python -B simulation/distributed/replay_lanes.py --build ../ot-host --run ../ot-all --full
python -B assurance/simulation/distributed.py --run ../ot-all --full
python -B assurance/simulation/test_distributed.py --run ../ot-all --full
```

Omit every `--full` to run the 38 short cases with 30,778 frames. The full run adds four 138 s missions for a total of **42 cases and 141,178 frames**, about 687 MiB. Repeat `--case` for custom files. Select the same inputs, tools and executable for verification.

Each case produces the original `scenario.json`, a `trace.jsonl` record per frame, a 104-column `summary.csv`, `receipt.json` and local diagnostics in `stderr.txt`. Read-only `--verify` checks existing records without relaunching the C++ simulator. It decodes packets, reconstructs decisions and commands, recomputes motion and checks digests of the executable, scripts and records. [Lane replay](replay_lanes.py) also executes the three lanes and plant from a trusted local build. It compares the transmitted bytes, silent lane outputs, raw and substituted estimates, inertial evidence, allocation and plant state exactly. It feeds the plant the recorded requests, so the independent ballot check still matters. The private D307 worker protocol requires a matching build and fresh records. Receipts are unsigned. Keep run directories, generated HTML and logs outside the repository.

## What happens every 5 ms

```mermaid
flowchart LR
    P["Six-degree-of-freedom plant · 1 process"] --> S["Virtual sensors and effector feedback"]
    S --> L["P1 / P2 / P3 · 1 process each<br/>Estimate → Control → Allocate → Monitor"]
    L --> A["Path A"]
    L --> B["Path B"]
    A --> V["10 receiver processes<br/>Check age, deduplicate, vote or hold"]
    B --> V
    V --> M["6 thrust and tilt pairs + 4 surface requests"]
    M --> P
    M -.-> R["Offline numerical checks and hazard review"]
```

1. A [coordinator](execute.py) advances common synthetic time. Each [lane](lane.cpp) owns its devices, navigation filter, control law, allocation and output monitor. Virtual instruments receive the same aircraft truth sample, actuator feedback and dynamic pressure. Control uses measurements, estimates and the preloaded straight route. Assumptions include a 2,400 kg mass, zero CG offset, still air and fixed geometry.
2. At 3,200 µs on its local clock each permitted lane releases two [OT12](../../hardware/sil/transport12.cpp) packets. Each 272-byte packet carries a generation, frame, timestamp, state, commands and CRC32C. Delays on A and B default to 100 and 200 µs. Sender clock offset shifts physical release. Receiver offset changes the local arrival timestamp. Require the current frame and an age of 0–200 µs inclusive. In-flight copies can arrive after a restart.
3. Each [receiver](receiver.cpp) counts a lane once. With three mutually compatible offers it chooses the one with the smallest total distance to the others. With one compatible pair it selects a member of that pair. Receivers 0–5 update one station's thrust and tilt each. Receivers 6–9 update one surface each. Without a compatible pair, hold the last output. Initial values come from the simulated hover trim. No hold timeout is imposed, so stale commands can persist.
4. The coordinator assembles 16 requests without global veto or rollback. The [plant process](worker.cpp) advances 5 ms with two RK4 substeps. In this baseline it applies the selected command over the entire interval. Packet delays affect admissibility. This baseline omits transport and computation latency within that interval. Optional [`latch_us`](Timing.md) cuts off the inbox at a physical instant and applies the previous request until then. `station-loss` affects physical thrust response only. The controller has no access to the fault table. The [ballot witness](ballot.py), [trace audit](audit.py) and [independent integration](../reference/README.md) run offline.
5. The 14 C++ processes and Python coordinator share a host, code, model, scenario time base and frame boundaries. Process separation isolates memory state. Drift affects message timing only. A stalled process can terminate the host experiment. The explicit `lane-pause` injection cannot establish asynchronous scheduling, target worst-case execution time or physical independence.

The [original centralized bench](../README.md) compares all ten decisions before committing. This experiment uses each receiver's actual output. Re-entry, power, energy, exit management and fault identification differ too. Comparing the two does not isolate the effect of a single global voting rule.

## Counterexamples to reproduce

| Comparison | Observation and limit |
|---|---|
| `station-split` / `isolated-view` | Out of 225 frames, 17 / 16 have different sources. The delivered vector differs from every transmitted proposal in 17 / 0 frames. Exact inequality alone says little about moment error. |
| `gap-strict` / `gap-revalidate` | Only receiver 4 misses two votes at 200. The default holds through 799, a total of 600 frames. The optional policy holds for one frame and recovers at 201. |
| `gap-reboot` / `gap-small-common-error` | A new sender generation prevents fast recovery. A shared 100 mm down error can pass the check. Even three simultaneous missed IMU reads for one frame can permit recovery in a [negative control](test_distributed.py). |
| `pause-reboot` / `late-task` / `in-flight-copy` | Cold start clears local state. Late completion latches until restart, old frames are rejected, and a second missed read resets re-entry progress. |
| `sender-drift` / `receiver-drift` | A drifting sender can lose only one path's copies. Receiver 9 loses all timely sources at 211 and keeps holding after its clock recovers. |
| `single-bias` / `common-bias` | Add 0.5 m to estimated down position from frame 200. One affected lane is excluded. All three affected lanes win a unanimous vote with final relative height about +0.191 m. |
| `common-bias-reference` / `common-bias-tracker-lost` | Quantized height and integrated vertical rate bring the final height to about −0.00025 m. Losing the tracker first latches unavailability. The primary estimate is used again and the spurious climb returns. Both aids depend on synthetic truth. |
| `reference-drift` / `primary-drift` | Rate disagreement alone cannot identify which source is wrong. A veto can discard the healthy reference. |
| `gradual-inertial` / `gradual-dual` | With correlated drift the 100 ms window misses a change. The longer window flags all auxiliary rates at frame 282. Both runs deliver identical requests. [Reproduce the navigation comparisons](Height.md). |
| `stepped-reference` / `successive-faults` | In the second run paired substitution ends at 289 after primary recovery. Both runs reject the later faulty reference at 629. A one-frame difference in the earlier recovery can change the outcome of a subsequent fault. |
| `loss-during-climb` / `loss-feedforward` | Lose station 0 at frame 1,000. A thrust request nears its bound at 1,039 in both cases. The first allocation residual flags appear at 1,043 / 1,044. The assumed plane is crossed at 1,527 / 1,529 without any of the five motion flags. |

For loss at five seconds, 433 and 436 frames respectively have an excessive residual in at least one transmitted proposal. Peak single-station thrust request changes are about 1,777 and 2,219 N. Down speeds at the **last sample** of the crossing interval are about 2.537 and 2.613 m/s. See [onset sensitivity](../sensitivity/README.md) for interpolated speeds and other failure times. The plane is 0.75 m below the hover origin. Ground effect, landing gear and impact are absent. [Open-loop continuation after a bench refusal](../continuation/README.md) uses different assumptions.

## Climb feedforward tradeoffs

Optional `climb_feedforward` differences two consecutive climb-rate setpoints on the preloaded route, divides by 5 ms, clamps the result to ±0.5 m/s² and applies a first-order filter with coefficient 0.10. Clear a tail below 1e−14 m/s² only at zero request. Total acceleration remains limited to ±2 m/s². No future measurement is used.

| Same nominal straight route | [Baseline](missions/conversion.json) | [Feedforward](missions/conversion-feedforward.json) |
|---|---:|---:|
| Initial segment, climb and level-off, frames 0–3599, peak absolute height error | 0.24673 m | 0.02046 m |
| Acceleration, conversion, cruise and return, frames 3600–23799 | 0.19555 m | 0.19568 m |
| Descent and final hover, frames 23800–27599 | 0.16400 m | 0.01485 m |
| Frames above 0.2 m absolute height error | 1,014 | 0 |
| Peak single-station thrust request change per frame | 54.75 N | 56.55 N |
| Frames with a thrust request near a bound | 428 | 428 |

Feedforward improves tracking on the two altitude changes. The conversion peak grows slightly. The effect on down speed after a loss depends on the onset. Feedforward defaults to off. The 0.2 m line is diagnostic only. Unobserved phases have `null` peaks in the receipt.

The [third full mission](missions/conversion-monitor.json) uses both inertial windows with no injected fault. It produces the same requests and motion as the baseline for all 27,600 frames on the same build. This single mission cannot bound the false alarm rate.

## Write a case

Copy [an example](cases/gap-revalidate.json) and keep `schema` set to `opentriplex-distributed-1`. Files are limited to 128 KiB. Use 1–48 lowercase letters, digits or hyphens for `id`, beginning with a letter or digit and avoiding reserved device names. Set `frames` to 1–27,600. Up to 128 events use zero-based `[start,end)` intervals. `lanes` is a mask from 1 to 7 with P1 in the low bit. `stations` ranges from 1 to 63 with station 0 in the low bit. Use 0–9 for `receiver` and `a` or `b` for `path`.

| `kind` | Additional fields | Effect |
|---|---|---|
| `imu-drop` / `monitor-veto` / `task-late` | `lanes` | Fail IMU reads, revoke grants or signal late task completion |
| `lane-pause` / `restart` | `lanes` | Cold boot on resumption or explicitly reboot for one tick. Pause and restart cannot overlap on the same lane |
| `down-bias` / `tracker-drop` | `lanes`, add `mm` for bias | Combined down bias within ±10,000 mm. Tracker loss requires `height_check: true` |
| `primary-drift` | `lanes`, `mmps` | Linear down position error and corresponding constant speed offset at the filter output |
| `tracker-bias` / `tracker-drift` / `doppler-bias` | `lanes`, `mm` for position step, `mmps` otherwise | Auxiliary position step, position ramp or speed offset before quantization. Requires `height_check` |
| `path-drop` / `receiver-cut` | `lanes`, `path`, add `receiver` for a cut | Lose copies across a path or at one receiver |
| `delay` | `lanes`, `path`, `receiver`, `extra_us` | Add 1–10,000 µs up to a total delay of 10,200 µs |
| `lane-drift` / `receiver-drift` | `lanes` or `receiver`, plus `ppm` | Rate within ±10,000 ppm, effective next frame, accumulated offset limited to ±1 ms |
| `station-loss` | `stations` | Zero thrust target at failed stations with actuator lag |
| `station-cap` | `stations`, `thrust_n` | Integer plant ceiling of 1–6999 N in both latch phases. Original requests persist. Overlapping loss or cap events on the same station are invalid |

The switches `height_check` → `rate_guard` → `inertial_guard` → `dual_window` default to off. Enable them in order to compare position, rate disagreement, inertial increments and an additional one-second window. Combined offsets per lane are limited to ±10 m and ±1 m/s. Ramps start at zero and the full error term disappears at `end`.

Optional `gap_policy` defaults to `strict`. An excluded source needs two eligible peers and 20 consecutive frames with three mutually compatible offers to rejoin. Two excluded sources cannot recover one another. Under `one-frame`, 20 complete decisions can qualify a single missed quorum for revalidation on the following frame. All three offers must return, agree with each other and be compatible with the last full offer accepted locally. A rejected packet or generation change on either frame disqualifies the attempt. This check cannot identify a common cause.

`expect` gives `status`, `attempts` and 1–128 distinct `checkpoints`. Each specifies `frame` and `check`. Integers match exactly and real values use closed intervals. `HORIZON` marks the end of the run. `GROUND` indicates that the reference point reached the assumed plane. `NUMERIC` retains the last valid state after an unusable step. A passing test means the observed outcome matched the prediction.

Set `latch_us` to an integer from 3,200 through 4,999 to use a shared physical cutoff. Optional `gap_policy: "two-clean"` requires this field, one surviving source, a compatible inspection frame and two more consecutive clean frames. Read the [timing assumptions and negative controls](Timing.md) before comparing runs.

## Interpret the summary

- Proposals use the start of interval k. Motion and height error compare the end sample to the target at the same instant. `measured` marks valid measurements and `sent` marks transmitted proposals. `raw_error_m` and `peak_down_error_m` give the respective maximum down errors. Empty sets yield 0, so read the masks first.
- `primary_step` and `doppler_step` mark lanes whose current primary or auxiliary vertical speeds disagree with inertial increments. `reference` marks substituted positions. `pair_used` marks substitutions that also replace speed. `unavailable` means the auxiliary reference is unavailable.
- `seen4`, `eligible4`, `votes4` and `winner4` give the sources seen, eligible sources, supporting votes and selected source at receiver 4. Indices 0, 1 and 2 denote P1, P2 and P3. Index 3 means hold. `held` and `revalidated` use receiver masks. `off_vector` requires at least one transmitted proposal.
- `allocation_limited` identifies sent lanes with an absolute residual over 150 N of collective thrust or 150, 150 and 50 N·m of roll, pitch and yaw moment respectively. `peak_force_residual_n` and `peak_moment_residual_nm` are absolute peaks across all sent proposals. With `sent=0` there is no sample. `thrust_bound` marks stations whose assembled request is ≤1 N or ≥6,999 N. `limits` only covers aircraft roll, pitch, yaw, angle of attack and vertical speed.
- The observer-only `allocation` record contains the flag mask, four demands and four residuals per sent offer. The audit checks demand minus reconstructed effort using packet fields, geometry and feedback. Independent derivation of flight objectives and proof of remaining authority are outside this check. The diagnostic alone does not trigger an exit here.

[Case validation](profile13.py) · [Receiver permutation and boundary tests](test_receiver.cpp) · [Independent numerical cross-check](../reference/README.md) · [Continuous integration](../../.github/workflows/verify.yml)
