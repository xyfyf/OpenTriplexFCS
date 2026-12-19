# Why can the thrust request stay at zero after the fault clears?

[简体中文](Recovery.zh-CN.md) · [Descent study](README.md) · [Safety review](../../assurance/simulation/Recovery.md) · [Fixed inputs](recovery_cases.py) · [Regression targets](recovery_expected.csv)

**A 5 ms loss can trigger hundreds of frames of isolation.** In `one-slow-base`, station 0 loses its target thrust only at frame 507. The plant can respond to the request again at 508. All three lanes declare the station lost at 513. The receiver limits changes to 800 N per frame, so the request reaches zero at 518 and stays there for 247 frames.

These are three distinct events. The physical fault clears, a diagnosis latches and the receiver acts. **Clearing the fault does not guarantee that the station will be used again.** This experiment compares diagnostic policies and preserves cases where a change makes the outcome worse. All results refer to the assumed six-tilt model. Frames, lanes and stations are numbered from zero.

## Reproduce the comparisons

Run from the repository root with Python 3.10+, CMake 3.20+, Ninja and a C++20 compiler. On Windows see the [build guide](../../docs/v012/Guide.md) for Zig and substitute `py -3` for `python3` if needed. Use fresh output locations outside the checkout. The private D307 protocol requires matching tools and engine.

```sh
cmake -S . -B ../ot-host -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-host --target triplex_node
python3 -B simulation/descent/recovery.py --build ../ot-host --out ../recovery
python3 -B simulation/descent/recovery.py --build ../ot-host --verify ../recovery --replay --view ../recovery.html
python3 -I -B -S assurance/simulation/recovery.py --study ../recovery
python3 -I -B -S assurance/simulation/prefix.py --study ../recovery
```

Open `../recovery.html` locally. Select a comparison and jump to a confirmation, hold or recovery. Inspect the lane evidence, selected source and thrust. The two trajectories share a frame axis. A trace ends on its last attempt. The full table covers all 290 cases and can be filtered for numerical stops. Frame traces cover the 62 standard cases.

| Selection | Cases | Attempts | Completed steps | Plane crossings | Horizon | Numerical stops |
|---|---:|---:|---:|---:|---:|---:|
| Standard | 62 | 119,083 | 119,081 | 45 | 15 | 2 |
| `--full` | 290 | 679,565 | 679,559 | 222 | 62 | 6 |

For a complete run add `--full` to both the generation and verification commands. The safety review recognizes the selection from the report. `--family` accepts `pulse`, `restart`, `derate`, `timeout`, `rates`, `continuity`, `response` and `nominal`. For just the two initially indistinguishable receiver inputs, use the following commands. Page generation and the 94-field review require a standard or full study.

```sh
python3 -B simulation/descent/recovery.py --build ../ot-host --id split-sources-rate --id paired-sources-rate --out ../two-sources
python3 -I -B -S assurance/simulation/prefix.py --study ../two-sources
```

## Comparisons to try

| Case prefix | Input | Observation |
|---|---|---|
| `joint-restart` | Five lost frames starting at 917. Only lane 1 restarts at 924 | With the original rule only lane 0 latches. All ten receivers lose quorum for 1,320 frames. Down speed at crossing is 12.765 m/s. Neither additional detector latches before the horizon |
| `cap-release` | Cap station 0 at 3,500 N for frames 507–526 | The original rule keeps the request at zero for 133 frames after release. The tail check avoids isolation |
| `cap-asymmetric` | Persistent 1,000 N cap at station 0, 250 ms time constant, 50 N readback error amplitude | The original rule declares the opposite station lost for 211 lane samples. The tail check leads to seven held frames. Compensation leads to 253 held frames and 113 frames outside limits |
| `anchor-94` and `anchor-95` | Apply a 6 m primary down bias and lose the position tracker 94 or 95 frames before the loss | A 5 ms change moves the tail check from synchronous confirmation to a missed diagnosis on one lane. The compensated rule confirms on all three at frame 925 in the latter case |
| `common` | Station loss at 917 with a simultaneous +0.9 m/s step on both primary and Doppler rates | The original controller holds for 690 frames. `common-rate` avoids holds but allocation residuals still exceed thresholds for 391 frames |
| `delay-4` | Move the rate step four frames later | `both` has 1,482 ready lane samples and zero uses due to missed confirmation. `combined` confirms and first uses the backup at frame 924 |
| `split-sources` and `paired-sources` | Change only the Doppler input to lane 1 | The two `rate` cases have byte-identical OT12 traffic for the first 936 frames. Starting at frame 936 one case holds for 357 frames and the other has no hold |
| `triple` and `tracker-gap` | Drift the tracker too, or interrupt it at frame 1,000 | The backup is refused or discontinued. The cases still have 690 and 662 held frames respectively |
| `imu-onset` | All three lanes miss one inertial sample at loss onset | Both cases stop on attempt 1,161 after only 1,160 completed steps |

A held frame counts once if any receiver lacks a valid quorum. A lane sample counts separately for each lane. `GROUND` denotes crossing a synthetic plane 0.75 m below the starting point. Velocity is interpolated between the bracketing states. `HORIZON` denotes the scheduled end. `NUMERIC` means motion could not commit a step and the crossing fields stay empty. The model has no ground contact, landing gear or occupant loads. Counts over unequal horizons give no fault probability.

## Case suffixes

| Suffix | `evidence_policy` | `rate_backup` |
|---|---|---|
| `base` | `integrated` | off |
| `tail` | `sustained` | off |
| `rate` | `integrated` | on |
| `both` | `sustained` | on |
| `comp` | `compensated` | off |
| `combined` | `compensated` | on |

Each group shares a plant, input schedule, feedback disturbance and receiver rules. All use `endpoint`, six intervals, dual-window height checks, 500 ms extrapolation and the local height constraint. Normal route tracking remains the distributed simulator default. Each lane reads its own observations and successful publications since boot. The injected faults, actual time constant, true motion and receiver selections never enter the diagnosis.

### Loss and derating at the plant

`station-loss` drives selected targets to zero. `station-cap` selects a `stations` mask and an integer `thrust_n` from 1 to 6,999 N. Intervals include the start and exclude the end. Events affecting the same station cannot overlap. With a physical latch, the new ceiling applies to both the old and the new requests during their respective parts of the frame. Memory retains the original request for the next frame. The [plant](../distributed/worker.cpp) integrates a first-order lag and the [independent dynamics model](../reference/README.md) checks the same inputs.

### Loss confirmation

[Local detection](../distributed/descent.cpp) covers only the outer stations 0 and 3 at low speed and small tilt. The original rule uses consecutive publications, thrust feedback, vertical acceleration and change in roll rate. A lane cannot infer the full receiver output from its own requests.

- `sustained` requires both final downward acceleration increments to exceed 0.015 m/s². It also propagates a lower bound from the opposite station’s initial reading minus 50.25 N. At each interval it uses the smaller of two consecutive requests and a response fraction of 0.019 or 0.222. The detector abstains if the final opposite reading plus 50.25 N falls below this bound.
- `compensated` additionally checks whether all 21 pairs of seven readings admit a common decay ratio from 0.775 to 0.982 with a 50.25 N measurement half-width. C++ compares integer powers and uses fixed-count bisection. The [Python check](../distributed/descent_check.py) uses fractional powers. For the other five stations, the first interval uses the mean of adjacent published totals and the last two use the smaller total. The model assumes a mass of 2,400 kg and estimates the other stations’ response from the suspect station. Latency, unequal response and aerodynamic forces can invalidate that estimate.
- Missing a publication clears uncommitted evidence. A latched diagnosis persists until a lane restart clears its history. A six-frame pulse can supply the same local evidence as a permanent loss at the first confirmation. Rejection of five-frame pulses offers no general duration guarantee.

### Rate availability

The [backup estimator](../distributed/rate_backup.cpp) integrates each lane’s local vertical acceleration from an assumed stationary start. It requires 40 consecutive trusted samples. Both primary and Doppler rates must jump by more than 0.205 m/s in absolute value after subtraction of the inertial increment. The jumps must agree within 0.045 m/s. Single-interval, cumulative and 200 ms displacement residuals constrain the estimate. It can become ready at the third consecutive interval and lasts at most 1,600 intervals.

The report counts use only on a published proposal with an active loss and unavailable height source. Only the initial descent reference and subsequent collective demand may use the backup. The navigation packet, warning and receiver eligibility retain their original meanings. An interrupted inertial history or a restart precludes re-anchoring in flight. Simultaneous rate recovery can leave a drifting tracker. See the [independent rate check](../distributed/rate_check.py), [virtual ARM loss experiment](../peripheral/Loss.md) and [virtual ARM rate experiment](../peripheral/Rate.md).

All thresholds are synthetic assumptions. A passing regression establishes reproducibility of the specified outcomes. The software has no authorization for installation or crewed flight.
