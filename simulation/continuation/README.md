# Six-degree-of-freedom motion after a refused frame

[简体中文](README.zh-CN.md) · [Simulation entry point](../README.md) · [Original results](../../docs/v012/Results.md)

**Holding the last command after a low-altitude station loss leads to a roll excursion in this model.** In `loss0`, the mission returns `FLIGHT / NO_EXIT` at frame 1003. The first observed roll limit occurs 0.520 s later. The last valid sample is at 1.215 s. The next step exceeds the usable integration domain, leaving any subsequent ground crossing unknown.

The offline experiment copies the airframe and actuator states retained by [B12](../../hardware/sil/bench12.cpp) and [M11](../../runtime/src/mission11.cpp). The original mission remains terminal. Its commit count, receipts and historical evidence are unchanged. Each branch uses only the last committed command and elapsed steps to set requests. Plant truth supports integration and analysis. No onboard access to fault truth or global knowledge of a missing vote is assumed.

## Reproduction and CI

Run from the repository root. Keep builds and results outside the checkout. On Windows, the Zig option in the root guide is available. Append `.exe` to the executable name.

```sh
cmake -S . -B ../ot-motion -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-motion --target triplex_motion test_motion12
ctest --test-dir ../ot-motion -R motion --output-on-failure
../ot-motion/triplex_motion
../ot-motion/triplex_motion --trace loss0 hold > ../ot-motion/hold.csv
../ot-motion/triplex_motion --ground-down-m 2 --steps 400 --substeps 16
```

The default CSV has nine summary rows. Use `--trace CASE POLICY` for the initial sample and each integration attempt. The default horizon is 400 steps or 2 s. Choose a positive step count within the remaining scenario interval from refusal up to frame 27600, exclusive. `--substeps` accepts 1 through 16 and defaults to 2. It affects only the continuation RK4 integration. Exit code 0 reports a simulation outcome, including `NUMERIC`. Bad arguments, an unusable prefix or horizon, and output failures return 2, 3 and 4 respectively.

## Three assumptions

| Policy | Six thrust requests | Six tilts and four surface requests |
| --- | --- | --- |
| `hold` | Keep the last committed values | Keep the last committed values |
| `zero` | Request zero from the first uncommitted interval | Keep the last committed values |
| `delay` | Hold for 20 steps (100 ms), then request zero | Keep the last committed values |

The common change across all six thrust requests is an experimental choice. Actual thrust follows the actuator lag, failures and supply limits of the [F11 plant](../../runtime/src/tilt_plant11.cpp). The [bench scenarios](../../hardware/sil/cases12.cpp) apply station 0 loss continuously from frame 1000 in `loss0`. At frame 200, receiver 4 alone lacks a pair in `gap`, and all ten receivers lack pairs in `blackout`. Both return `NO_PAIR / DELIVERY`. The network injections last one frame. There are no subsequent votes or recovery transactions in this experiment. The two communication scenarios produce identical motion because each branch imposes the same response across all endpoints. Real endpoint coordination remains unverified.

## Default results

The coordinate systems are north-east-down and body forward-right-down. The assumed horizontal plane lies 0.75 m below the initial hover origin, borrowing the value of M11's down-position check. At refusal the model reference point is 2.4452 m above this plane for `loss0` and 0.7490 m above it for both missing-pair cases. All times are relative to the start of the refused frame.

| Scenario | Policy | First observed limit | Stop or crossing time | Down speed at crossing |
| --- | --- | --- | --- | --- |
| `loss0` | `hold` | Roll at 0.520 s | `NUMERIC`, attempt 244 failed | Unknown |
| `loss0` | `zero` | Vertical speed at 0.680 s | `GROUND`, about 0.888 s | 7.079 m/s |
| `loss0` | `delay` | Vertical speed at 0.765 s | `GROUND`, about 0.987 s | 7.209 m/s |
| `gap`, `blackout` | `hold` | None observed | `HORIZON`, 2.000 s | No crossing |
| `gap`, `blackout` | `zero` | None observed | `GROUND`, about 0.433 s | 3.806 m/s |
| `gap`, `blackout` | `delay` | None observed | `GROUND`, about 0.533 s | 3.807 m/s |

Moving the plane changes the result. With `--ground-down-m 2`, `gap zero` first exceeds the vertical speed limit at 0.560 s and crosses at about 0.682 s with 6.242 m/s down speed. The model lacks landing gear geometry, contact dynamics, ground effect, obstacles and post-fault energy assurance. Motion beyond a limit is exploratory. Neither a crossing nor a run without observed limits or a completed horizon establishes a safe landing.

## Interface and events

Link `ot_motion` and include [motion12.h](motion12.h). Call `c12_init(&r, &bench.flight.plant, &exit_input.world, plane, steps)` to copy the start state. Use `bench.flight.last_command` for the last committed request. The rejected attempt already occupies `bench.flight.last`. Treat the public fields of `r` as read-only. While `r.status == C12_RUNNING`, call `c12_step(&r, &world, &command, substeps)` once per 5 ms. Supply the current `F11World`, including persistent or cleared physical faults, and the complete `F11Actuators` with thrust in N, tilts and surface deflections in radians. The caller may mix requests from different endpoints. The interface adds no votes, fault latching or control policy.

- Sample 0 is the start of the uncommitted interval. The first `input_frame` equals `exit_frame`. Continuation inputs are blank at sample 0. The `cmd_*` columns show requests for the attempted interval and `actual_*` show the latest valid actuator states. Only successful intervals increment `step`. Mission time is `(exit_frame + step) × 0.005 s`.
- The `limit_mask` bits check absolute roll above 0.40 rad (1), absolute pitch above 0.40 rad (2), absolute yaw above 0.70 rad (4), model dynamic pressure above 225 Pa together with absolute angle of attack above 0.265 rad (8), and absolute vertical speed above 5 m/s (16). There is no continuing reference path or altitude target. The `first_limit_mask` retains all bits at the first sample with a limit. Zero leaves the first time blank. Limits alone do not stop integration.
- `GROUND` means the down coordinate has reached or passed the assumed plane. Only `ground_crossed=1` reports a crossing time, down speed and horizontal speed. Linear interpolation uses the two positions and velocities bracketing the crossing. The state columns retain the end sample. Starting at or below the plane reports no new crossing. Crossing takes priority over a simultaneous horizon. Events within one 5 ms interval cannot be reliably ordered, and brief excursions between samples may be missed.
- `NUMERIC` marks an unusable integration or sample. The `numeric_attempt_step` identifies the failed attempt. The final trace row repeats the last valid state and time. `HORIZON` indicates completion of the requested steps and `INVALID` indicates bad input. Calls after termination leave the run unchanged.

## Verification scope

The [C++ tests](test_motion12.cpp) compare position, velocity and crossing interpolation to a closed-form vertical fall with quadratic drag. A constant 8700 N·m yaw moment and 8700 kg·m² inertia provide independent yaw angle and rate checks. Exponential decay checks thrust lag. The tests also cover mixed commands, jams, equality at boundaries, invalid inputs, numeric failure and preservation of the original B12 state. When CMake finds Python 3.10 or later, CTest also runs [check.py](check.py) to reconstruct events and compare all nine summaries with the traces. Run it separately with `python -B simulation/continuation/check.py ../ot-motion/triplex_motion`. These checks cover the synthetic model and reporting only.
