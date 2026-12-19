# How can three lanes detect drift when they agree on height?

[简体中文](Height.zh-CN.md) · [Distributed simulation](README.md) · [Paired replay](../viewer/README.md) · [System safety review](../../assurance/simulation/README.md)

All three lanes can select the same faulty height source. A monitor can also detect a fault while the aircraft continues along the same trajectory. These experiments use three lanes, ten receivers and one six-degree-of-freedom plant to examine **detection, measurement substitution and a change in trajectory** separately.

## Start at frame 282

Run this command at the repository root with the [lab prerequisites](../README.md) and a fresh output directory outside the checkout.

```sh
python3 -B simulation/lab.py --out ../triplex-height
```

Open `../triplex-height/review/compare.html` in a browser. Choose the first pair, jump to frame 282, then inspect frames 302 and 999. One slider synchronizes both traces in each of nine pairs. The default lab includes 12 five-second navigation cases and two 15-second sequences. Add `--full` to check a 138-second [conversion mission](missions/conversion-monitor.json) with no additional fault injection.

- The [100 ms window](cases/gradual-inertial.json) and [two windows](cases/gradual-dual.json) receive the same faulty inputs. From frame 200, the primary estimate and auxiliary speed each gain 10 mm/s every 20 frames, eight times. Both positions drift at the corresponding rates. The 100 ms window misses the change.
- At frame 282, the additional one-second window flags auxiliary speed on all three lanes. Only P1 and P2 flag primary speed at that frame. P3's residuals at frames 280–282 are approximately 0.044361, 0.044349 and 0.044361 m/s, all below 0.045 m/s. At frame 302, all three lanes flag primary speed.
- Both runs keep the biased primary estimate. All 16 actuator requests and all 36 plant values match frame by frame. Both end at about 1.97551 m. Peak position error across transmitted proposals is about 0.29390 m. The longer window detects an additional anomaly. Neither run recovers correct height.

## How each lane selects measurements

The [sensor and control loop](lane.cpp) reads local inertial measurements and filter state. The [position and rate check](height.cpp) sees only local measurements, history and experiment options. It has no access to peer decisions, fault onset or plant truth. Down is positive in the measurements and up is positive for displayed height. Each frame spans 5 ms. Inputs are sampled at the beginning of a frame and motion is shown at the end. All four options default to off. Each requires the preceding option.

| Option | Decision and effect |
|---|---|
| `height_check` | The [position check](../../runtime/src/vertical11.cpp) compares quantized auxiliary position with the integral of auxiliary speed. A residual above 0.085 m latches unavailability. Primary position disagreement latches above 0.15 m or after 10 consecutive frames above 0.06 m. If rates differ by at most 0.10 m/s, the lane can substitute auxiliary position while retaining primary speed. |
| `rate_guard` | An absolute rate difference above 0.05 m/s for 20 consecutive valid samples vetoes the auxiliary reference unless the inertial evidence below supports substitution. A disagreement between two sources alone cannot isolate the fault. |
| `inertial_guard` | Rotate [calibrated specific force](../../runtime/src/observe10.cpp) using local attitude and compensate for gravity to obtain down acceleration. Compare the change in each rate with the integral of acceleration over 20 complete intervals. Flag a source after three consecutive absolute residuals above 0.045 m/s. |
| `dual_window` | Also check 200 intervals spanning 201 consecutive samples. Each window and each rate has its own counter. Either window can flag the corresponding source. |

At the first 20-frame rate disagreement, a lane may substitute both position and speed only when the **100 ms window** flags primary speed alone, the auxiliary pair is valid and no veto has latched. A long window can reach back into an earlier fault. It can trigger a warning or veto a reference, but it cannot authorize a switch by itself. An auxiliary speed flag takes precedence and vetoes the reference. A missing acceleration sample clears the history and revokes any active pair substitution. After a restart there is no independent starting point for integration, so the reference remains unavailable for the rest of the mission. A lane with primary measurements keeps using them after a veto. If both sources are wrong, there is no trusted recovery source.

The inertial check shares sensors, attitude and calibration with the primary estimate. Auxiliary position, speed and the IMU share a synthetic aircraft and clock. An increment check sees changes within a window. Constant biases cancel in the difference. Short gaps, slow drift and common calibration errors can all compromise the evidence. The thresholds are experimental assumptions open to challenge. They do not establish aircraft requirements or release criteria.

## When does substitution end?

Compare [stepped reference drift](cases/stepped-reference.json) with [successive faults](cases/successive-faults.json) in the ninth pair. Only the second run adds 80 mm/s of primary drift for frames 200–249. Both start accumulating an extra 39 mm/s of auxiliary position drift and speed offset at each of frames 400, 610, 820, 1030 and 1240. The steps are farther apart than either window.

1. The second run starts using both auxiliary measurements at frame 219. A permission without expiry survived primary recovery in an earlier test. At 15 seconds the aircraft reached 14.24005 m against a 12 m target, with peak proposal error of 2.12404 m.
2. The current check ends the substitution after 20 consecutive valid samples without an inertial discrepancy. Rates must agree within 0.05 m/s and primary position must be within 0.06 m of **both** auxiliary position and integrated speed. At frame 289 the permission ends. The existing position latch stays recorded and cannot restore the previous permission. A new unexplained position discrepancy reports the reference unavailable while the lane keeps the primary estimate.
3. At 629 both runs veto the auxiliary reference. Neither flags auxiliary speed against the IMU. The sustained disagreement with insufficient evidence to authorize a switch triggers the veto. Peak proposal error in each run is 0.03369 m. Final heights are 12.10753 and 12.10757 m.

The [sequence tests](test_distributed.py) cover two more ways to reuse stale evidence. At frame 409 of one test, a one-second window still starts inside the old primary fault. It raises a primary flag, while the recent window blocks a second switch. In another, faults overlap without a period of agreement. A rate difference above 0.05 m/s in the opposite direction for 20 consecutive valid samples revokes the earlier permission at frame 669.

**A reversal can also discard a healthy reference.** In a paired negative control the primary fault returns in the opposite direction. After 19 qualifying samples, the old substitution is still active and the reversal causes a veto at frame 308. After 20 samples the old permission ends and the new primary fault qualifies for a separate switch at 309. Neither policy can identify the faulty sensor from disagreement alone.

## Results

The aircraft starts at zero relative height. Climb starts at frame 400 and the target at five seconds is 1.875 m. Unless specified otherwise, drift starts at frame 200 at 80 mm/s. Proposal error is the largest absolute difference between proposed down position and truth over **all transmitted** proposals in the run. Tracking error is the largest absolute difference between actual and target height at the same instant. Both are offline simulation metrics in metres.

| Input and policy | First action | Proposal error | Tracking error |
|---|---|---:|---:|
| [No fault, two windows](cases/clean-inertial.json) | No substitution or veto | 0.03369 | 0.22053 |
| [Auxiliary drift, position check](cases/reference-drift.json) | Uses faulty position at frame 357 | 0.31958 | 0.09407 |
| [Auxiliary drift, rate rule](cases/reference-guarded.json) | Veto at frame 219 | 0.03369 | 0.22053 |
| [Auxiliary drift, two windows](cases/reference-inertial.json) | Veto at frame 202 | 0.03369 | 0.22053 |
| [Primary drift, position check](cases/primary-drift.json) | Substitutes position at frame 356 | 0.06368 | 0.12387 |
| [Primary drift, rate rule](cases/primary-guarded.json) | Vetoes a healthy reference at frame 219 | 0.32255 | 0.13012 |
| [Primary drift, two windows](cases/primary-inertial.json) | Substitutes position and rate at frame 219 | 0.03369 | 0.22434 |
| [Both rates step together](cases/shared-inertial.json) | Flags both at frame 202 and keeps primary | 0.32255 | 0.13012 |
| [Auxiliary drift at 40 mm/s](cases/slow-inertial.json) | Uses faulty position at frame 498 | 0.15958 | 0.16739 |

A downward position error can make the aircraft climb and temporarily compensate for tracking lag. Optimizing peak tracking error alone would reward a faulty navigation source. [A missing sample after substitution](cases/abrupt-then-gap-inertial.json) illustrates another distinction. P2 misses one IMU read at frame 320 and loses permission to use the reference. P2 rejoins the vote at frame 340, while only P1 and P3 still substitute the pair. At frame 691 all ten receivers exclude P2 again. At that frame its largest single-station request differs from P1 by about 251.815 N and from P3 by 258.519 N. The remaining vote mask is 5 through frame 999.

The [baseline mission](missions/conversion.json) and the full mission with two windows produce identical requests and plant states on every frame of the same build. There are no rate flags, substitutions or vetoes. A single nominal route cannot establish a false alarm rate.

## Inputs, replay and verification

In the [case definition](profile13.py), `primary-drift` adds linear drift to primary position and a constant offset to primary speed. `tracker-drift` changes only auxiliary position and `doppler-bias` changes only auxiliary speed. These three take an integer `mmps`. `tracker-bias` adds a position step in integer `mm`. Effects add per lane. Combined position and rate offsets are limited to ±10 m and ±1 m/s. Each ramp starts with zero position error at `start`. The entire contribution disappears at `end`. Auxiliary injection requires `height_check` and precedes instrument quantization. Primary injection changes the filter output without modifying internal filter state.

`primary_step`, `doppler_step`, `reference`, `pair_used` and `unavailable` are three-bit lane masks with P1 in the low bit. The first two report inertial discrepancies **on the current frame**. `reference` covers both kinds of position substitution. Its subset `pair_used` indicates speed substitution as well. `inertial` records a quality word and down acceleration for each lane. Bits 0–3 denote a primary speed discrepancy, auxiliary speed discrepancy, pair substitution and valid acceleration, respectively. A zero value without a sample has no physical meaning.

```sh
python3 -B simulation/distributed/run.py --build ../triplex-height/build --verify ../triplex-height/records
python3 -B simulation/distributed/replay_lanes.py --build ../triplex-height/build --run ../triplex-height/records
python3 -B assurance/simulation/distributed.py --run ../triplex-height/records
```

These commands target the default lab. Add `--full` to each for a full run. The first uses [Python recomputation](audit.py) to check timing, packets, decisions and motion without launching C++ processes. The second [reruns the local engine](replay_lanes.py) to check silent lanes, pre-substitution filter outputs and transmitted packets. Use a trusted copy of the original build. The third [checks across scenarios](../../assurance/simulation/distributed.py) that the counterexamples above remain reproducible. Engine replay shares the original implementation. Checksums cannot authenticate the source. Older private process protocols are incompatible with D307. Build the engine and regenerate the records from the same revision.

## Check the backup for simultaneous vertical rate steps

The [frame comparison](rate_grid.py) builds and loads the [C++ implementation](rate_backup.cpp) in a temporary directory and feeds the same samples to the [Python implementation](rate_check.py). Use trusted source and a trusted local compiler. Run from the repository root.

```sh
python3 -B simulation/distributed/rate_grid.py --cxx g++
python3 -B simulation/distributed/rate_grid.py --cxx clang++ --full
```

For Zig, replace `--cxx g++` with `--zig zig`. Seed 307041 drives 128 trials of 256 frames by default. `--full` runs 4096 trials, or 1,048,576 samples. Sixteen input families cover shared steps, single-source errors, quantization, drift, missing samples, restarts and changes close to the thresholds. Even the short run exercises the 0.205 m/s step threshold exactly and at adjacent floating-point values on both rates. Failures report the trial, family and tick.

Every tick must agree exactly on the cold anchor, clean count, backup age, readiness, refusal and recovery. Both velocities must be finite. Live results must agree within 1e-11 m/s absolute error. Inactive values must be exactly zero. Math libraries can produce slightly different inputs across hosts, so the check compares both computations at each tick. The [C++ boundary test](test_rate_backup.cpp) exercises the 1600-interval limit beyond these short trials. The generator sets the trust flag directly. The [closed-loop recovery study](../descent/Recovery.md) separately checks whether the controller used a ready backup and how the plant responded.
