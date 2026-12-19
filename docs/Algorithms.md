# Navigation, rate control and output checks
[简体中文](Algorithms.zh-CN.md) · [Home](../README.md) · [Flight control library](Flight-Control.md)

The default CMake host configuration is **24-PID**. Each logical lane owns a double-precision error-state Kalman filter and an angular-rate controller. The [standalone route library](../runtime/include/pilot11.h) takes already qualified estimates. The [host mission](../runtime/src/mission11.cpp) also builds those estimates from sensor models. Select `--managed` in that mission to enable the new wing handover.

## Why 24, 22 and 15 all appear

A quaternion has four stored elements and three local rotational degrees of freedom. In the full [layout](../engineering/navigation/eskf.h) the nominal state has 25 scalars, the error vector has 24 components and the covariance is 24 × 24. Offsets below are zero based.

| Error indices | Quantity | Unit |
|---|---|---|
| 0–2, 3–5 | Local NED position and velocity | m, m/s |
| 6–8 | Right-multiplicative attitude error in the body frame | rad |
| 9–11, 12–14 | Accelerometer and gyro biases | m/s², rad/s |
| 15–17, 18–20 | Earth field in NED and body-fixed magnetic bias | µT |
| 21 | Local terrain down coordinate | m |
| 22–23 | North and east wind | m/s |

- [PX4 generated state definitions](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/modules/ekf2/EKF/python/ekf_derivation/generated/state.h#L12-L55) distinguish nominal storage from tangent dimensions. [ArduPilot EKF3](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/libraries/AP_NavEKF3/AP_NavEKF3_core.h#L573-L589) includes four quaternion components among its 24 states. Its [active state limit](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/libraries/AP_NavEKF3/AP_NavEKF3_Control.cpp#L214-L233) can change. These numbers alone cannot establish equivalent algorithms or accuracy.
- The 22-error build omits wind and reports pitot fusion as unsupported. The [15-error baseline](../engineering/sensors/include/nav15.h) keeps the historical prediction and observation equations. Drivers, estimation, control, allocation, monitoring and partition adapters all use C++20 `.cpp` implementations. The `.h` interfaces support C callers. The `.hpp` headers expose typed C++ APIs. Rebuild callers with matching definitions and headers. A language choice cannot establish airworthiness.

## Estimation and integrity

[Prediction and update](../engineering/navigation/eskf.cpp) use a midpoint IMU rotation, a bounded exponential map and SO(3) right Jacobian. Measurements share a joint normalized innovation test within each group. The implementation uses a Cholesky solve, Joseph covariance update and reset transport after attitude correction. Invalid observations are diagnosed by group. Numerical failure rolls back the update and latches failure. Inspect `fresh`, `reason`, `nis`, `accepted` and `rejected` together.

[The front end](../runtime/src/observe10.cpp) can replay up to four samples for a 15 ms delayed barometer. GNSS, three-axis magnetic field and barometric pressure constrain the primary navigation solution. A synthetic 20 Hz downward slant range only corrects terrain. A 50 Hz differential pressure input only corrects wind, with a recent GNSS update within 300 ms, at least 25 Pa and predicted axial speed ≥8 m/s. The observation model assumes zero vertical wind. Primary-state uncertainty participates in both innovation tests. No terrain following or independent wind integrity claim follows. The mission's air-data monitor still uses a separate synthetic wind reference.

## From attitude to actuator publication

The [attitude law](../engineering/control/attitude.cpp) separates tilt and heading. The [rate loop](../engineering/control/rate.cpp) computes `Kp (ωsp − ω) + I − Kd filtered(dω/dt) + Kff ωsp`. Filtering the measurement derivative avoids a derivative kick on target steps. Integral memory leaks over time. Large errors reduce integration. Signed saturation feedback blocks additional windup and permits unwinding. Gaps reset derivative history. Duplicate or old stamps cannot age the integral. The caller must separately reject stale samples.

In the [tilt law](../runtime/src/tilt_law11.cpp), inertia and gyroscopic coupling convert angular acceleration to moment. The [allocator](../runtime/src/tilt_alloc11.cpp) solves for six thrusts and four surfaces using measured tilt. The [second calculation](../runtime/src/tilt_recheck11.cpp) reconstructs effort. A positive tilt residual means requested minus allocated. The hover path [converts its opposite sign](../runtime/src/triplex10.cpp) before feedback. Allocation deficit and actuator tracking lag have different meanings. The second calculation shares geometry and coefficients with the allocator. Common model errors can pass both.

Compare [PX4 attitude](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/modules/mc_att_control/AttitudeControl/AttitudeControl.cpp#L148-L215), [rate control](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/lib/rate_control/rate_control.cpp#L71-L122), [allocation residuals](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/modules/control_allocator/ControlAllocator.cpp#L690-L709), [ArduPilot PID](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/libraries/AC_PID/AC_PID.cpp#L242-L350) and [motor limits](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/libraries/AP_Motors/AP_MotorsMatrix.cpp#L277-L396). PX4 differentiates measured rate, while the cited ArduPilot implementation differentiates filtered error and has separate feed-forward terms. This project uses measured-rate D.

## How pitch rate reaches the body axes in a turn

Start with the [two-frame handover](../engineering/control/client/attitude.cpp). `FlightPlan::attitude_limits` sets two reference acceleration limits in rad/s². Two zeros retain the previous rate-limited law. To enable shaping, both values must be in 0.10–10.0. These are software input bounds. Choosing values for an aircraft requires its dynamics.

1. The [attitude targets](../runtime/src/tilt_law11.cpp) combine longitudinal trim, aerodynamic side force, path curvature and protection limits. Each lane uses the last winner’s angles and rates while retaining its own observations and controller integrals.
2. [Discrete capture](../engineering/control/AttitudeProfile.cpp) computes an end rate every 5 ms and integrates the average of the two endpoint rates. Roll and pitch are limited to 0.30 and 0.32 rad/s. Both directions reserve [discrete stopping distance](../engineering/control/DiscreteBraking.hpp). Curvature preview contributes the moving roll target rate once.
3. [Recovery](../engineering/control/AttitudeCommand.cpp) can interrupt the normal acceleration constraint. Corridor protection takes over roll, an energy deficit takes over pitch, and flow or lift protection can take over both. Each recovery step still respects angular travel limits and suppresses feed-forward on the affected axis. Actual tracking depends on available moments and aircraft dynamics.
4. The [quaternion loop](../engineering/control/attitude.cpp) transforms three distinct axes to the measured body frame. Roll acts about the desired nose, pitch about the horizontal right axis `[-sin ψ, cos ψ, 0]` at the desired heading, and yaw about local down. When banked, a pitch request can change both body pitch and yaw rates.
5. The [release review](../runtime/src/AttitudeReview.cpp) reconstructs trim and bank targets from the original measurement and previous integrals. It checks the origin, step, end rates and feed-forward. Two wrong targets can share the same saturated first step, so the targets are checked too. Both paths use the same trim model.

## How each lane integrates after a vote

The [triplex example](../engineering/control/client/feedback.cpp) supplies vertical nacelles and three different roll rates. Lane 1 wins. Lanes 0 and 2 see +240 and −240 N·m of roll shortfall respectively. All three would see almost zero error if each tracked only its own local solution.

[CommandFeedback.cpp](../runtime/src/CommandFeedback.cpp) calculates the force and moment change from each lane’s proposal to the winner at that lane’s measured angles. Subtracting the change from the original residual and dividing each torque by inertia yields the acceleration shortfall. A second path rebuilds the absolute loads from the six motors, four surfaces and aerodynamic trim. Both paths still share the aircraft model.

- `voting_mask` identifies supporters. `feedback.tracking_mask` identifies lanes tracking the issued command. When 0 agrees with 1 and 1 with 2 but 0 disagrees with 2, an uncounted lane 2 can still participate next frame. It updates its integrals without acquiring a veto over lanes 0 and 1. Isolated rows are zero.
- [ForceWindow.cpp](../engineering/control/ForceWindow.cpp) starts at maximum upward force inside the six movement and motor limits. It orders strokes by directional gain per newton of support spent and returns one split for each endpoint. The bounds reserve no torque. Two directional extrema may require different splits.
- With `min_projected_support` enabled, [ForceFeedback.cpp](../engineering/control/ForceFeedback.cpp) feeds along-track error to speed and total energy, upward error after measured wing lift to rotor height, and pitch moment error to wing energy balance. Positive and negative shortfalls are separate. Unwind may reach zero. Every review starts from the retained and provisional values of the same integration step.
- `OT_FORCE_FLOOR_IMPOSSIBLE` means even the peak lift falls short. In that case the intervals cover only the motor box. `OT_FORCE_FLOOR_MISSED` describes the issued vector. Tracking lag requires a subsequent measurement.

See the independent moment-arm calculation in [test_command_feedback.cpp](../engineering/control/test_command_feedback.cpp) and the equal-total cases with different directional forces in [test_force_feedback.cpp](../engineering/control/test_force_feedback.cpp).

## Can a different split restore upward support?

In the [single-frame calculation](../engineering/control/client/balance.cpp) the first six columns represent motors and the last four represent surfaces. The first row sums axial thrust. The remaining rows map to roll, pitch and yaw moments in body axes. Any residual from the initial allocation `u0` must remain unchanged in the proposed allocation `u`.

```text
B (u - u0) = 0                    lo <= u <= hi
c[i] = min(up_measured[i], up_at_check_angle[i])
U(u) = sum(c[i] * u[i], i = 0..5)
horizontal_change = hypot(delta_along, delta_right)
```

1. [BalanceDirector.cpp](../engineering/control/BalanceDirector.cpp) runs in nominal control with `min_projected_support` enabled. If reducing tilt already covers the floor, it keeps the original allocation. Otherwise it uses the best angle allowed by the first check and computes the lowest upward projection on each station’s path.
2. [MomentReserve.cpp](../engineering/control/MomentReserve.cpp) freezes all four surfaces. It determines the rank on movable motors, examines at most 240 boundary combinations, reconstructs all four loads and checks a separate force upper bound. Ambiguous rank or an unconfirmed optimum invalidates this candidate.
3. [SurfaceReserve.cpp](../engineering/control/SurfaceReserve.cpp) compensates moments with the roll differential and the sum and difference of the two tail surfaces. The sixth thrust change cancels the first five. The [five-variable solver](../engineering/control/SurfacePolytope.cpp) starts at the original feasible point and allows up to 96 pivots. It rebuilds an upper bound from the original constraints and checks the full vector against the original travel and moment rows.
4. [SupportBalance.cpp](../engineering/control/SupportBalance.cpp) moves along a feasible segment just far enough to fill the deficit, with a small rounding allowance. It checks horizontal force change at the measured angles. The managed controller uses a 150 N research limit. In the example, reaching 4,160 N costs 277.13 N of forward force, so it keeps the original command. The standalone call illustrates coordinated recovery with a 350 N budget without changing the controller’s limit.

See [test_balance_release.cpp](../engineering/control/test_balance_release.cpp) for `f11_fly` and the triplex entry point. Read `FlightOutput::balance.method` to distinguish disabled, unchanged, motors only and coordinated. For an accepted change, inspect `before_up_n`, `after_up_n`, `delta_along_n` and `delta_right_n`. The initial allocation is for review only. Final effort reconstruction, asynchronous tilt, actuator limits, voting and publication checks still apply.

Moment equivalence holds only at the current dynamic pressure, measured angles and local effectiveness model. The horizontal check screens two candidate paths and does not search every split under that budget. Iteration caps do not prove a 5 ms worst-case execution time.

## Why pause a transfer if the yaw command is tracking?

The [fixed-input example](../engineering/control/client/moments.cpp) has a yaw residual of only −0.00062 N·m. How much further can the motors and surfaces turn the aircraft if a disturbance arrives?

| Required yaw margin on each side | Further decrease | Further increase | Transfer held | Rate integral affected |
|---|---|---|---|---|
| 40 N·m | 53.14 N·m | 84.46 N·m | No | None |
| 60 N·m | 53.14 N·m | 84.46 N·m | Yes | Yaw |

1. The [effectiveness matrix](../runtime/src/Effectiveness.cpp) uses six measured tilts, center of gravity and dynamic pressure. The [margin check](../runtime/src/MomentGuard.cpp) combines the previously issued command, per-frame travel and motor caps. Each station gets the smaller upward projection of its measured and requested angles.
2. [AxisReserve.cpp](../engineering/control/AxisReserve.cpp) considers both signs of roll, pitch and yaw separately. For the current allocation `u` and an increment `d`, keep collective and the other two moments unchanged. Require `u + d` to stay within travel and meet the support floor. Eliminate one motor and the held moment rows, then solve a [bounded linear program](../engineering/control/BoundedPolytope.hpp) with at most 96 pivots per direction.
3. Each endpoint carries six motor thrusts and four surface positions. Check the original constraints and upper bound, then reconstruct the moment change using arm cross force. Each maximum belongs to a different alternative. Simultaneous use of all three maxima and actual future torque delivery are unproven. Aerodynamics, inertia, surface effectiveness, response time and worst-case execution time still require validation.
4. The [rate PID](../engineering/control/rate.cpp) keeps the physical residual. With negative authority constrained, its integral may increase or unwind from a positive value toward zero. With both directions constrained it stays between its retained value and zero. Each tracking lane recalculates the restriction on its own geometry using the winning command.

See [degeneracy and analytic solutions](../engineering/control/test_axis_reserve.cpp), [transfer boundaries](../engineering/control/test_moment_transfer.cpp) and [voting and publication review](../engineering/control/test_moment_vote.cpp).

## What can the three axes do together?

Pitch uses the sum of the two tail deflections. Yaw uses their difference. Adding the two maximum requests can run one surface into a stop. In the [shared-tail example](../engineering/control/test_combined_moments.cpp) each axis has enough margin in isolation, yet the most constrained combined direction can deliver only two thirds of the request.

The [moment_ray function](../engineering/control/MomentRay.hpp) takes a signed moment increment `v`. It maximizes a nonnegative scale `t` for which a single allocation produces `t × v` while preserving collective, support and travel. A verified zero scale is a valid result. A failed optimality or physical check returns an empty optional.

[CombinedMoments.cpp](../engineering/control/CombinedMoments.cpp) solves all eight sign combinations of the three floors. Bits 0, 1 and 2 select positive roll, pitch and yaw. For example, corner 5 means positive roll, negative pitch and positive yaw. Each corner has its own feasible allocation. The smallest scale `s` defines a box covered in all directions. At frozen geometry these constraints are linear, so every convex combination of the vertices stays feasible. Use `mix_moments` to interpolate one full alternative inside this box and check it against the physical rows. A request outside the box can be checked separately with `moment_ray`.

Set `plan.moment_floor.coupled` to `1` to enable the managed check. If `s < 1`, pause the transfer and prevent rate integral growth. If `s ≥ 1`, the extra budget per axis is `(s − 1) × axis floor`. [IntegralBudget.cpp](../engineering/control/IntegralBudget.cpp) first charges inertia times the change toward zero, then applies one common scale to the growing portions of the three integrals. If unwinding alone exceeds the budget, it still proceeds. The report sets `rate_budget.unwind_exceeded_mask` and stops further growth. The original margin can no longer be assumed for the next step.

These calculations concern alternatives at the current sample. No test disturbance is sent to an actuator. The integral budget cannot predict changes in sensors or in proportional and derivative terms at the next frame.

## Reproduce only the comparison you need

For controller-only tests use the [library guide](Flight-Control.md). For the complete host build use the [CMake guide](../runtime/CMAKE.md). The optional commands below write to new directories outside the source tree. The comparison builds `15-P`, `22-PID`, `24-P` and `24-PID`. Never mix an executable from one layout with the headers of another.

```sh
python3 -B simulation/algorithms/compare.py --out ../ot-pairs --seeds 32
python3 -B simulation/algorithms/signals.py ../ot-pairs/build/24-PID/triplex_tilt
python3 -B simulation/algorithms/transition.py --build ../ot-pairs/build --out ../ot-transition --jobs 2
```

Open `../ot-pairs/control.html` locally to inspect eight nominal-amplitude disturbances and both loops at 5 ms resolution. [The comparison script](../simulation/algorithms/compare.py) also checks four other amplitudes. [The signal audit](../simulation/algorithms/signals.py) separates allocated and plant moments. [The transition comparison](../simulation/algorithms/transition.py) supports an optional `--full` exploratory grid. The latter uses the reference mission without `--managed`.

### Navigation observations

Mean of per-seed RMS errors from 32 deterministic input seeds across six trajectories. Inputs are matched by fingerprint. Each run contains 4,800 samples. The 4 s GNSS gap is an estimator-only experiment. The host front end applies a 3.5 s validity limit.

| Metric | 15 | 22 | 24 |
|---|---:|---:|---:|
| Attitude with a fixed magnetic bias, ° | 1.58210 | 0.73418 | 0.73418 |
| Position during GNSS loss, m | 0.02843 | 0.02960 | 0.02960 |
| Position in the next 2 s, m | 0.02405 | 0.02388 | 0.02388 |
| East wind, straight / turning, m/s | — | — | 1.51554 / 0.19727 |

The fixed-bias attitude error fell in 32/32 pairs. During GNSS loss only 15/32 position errors improved. Steady heading provides weak crosswind observability. A stationary sensor cannot fully separate Earth field and fixed magnetic bias. These synthetic errors exclude many real disturbances.

### Hover observations

The [hover benchmark](../engineering/control/benchmark.cpp) keeps the 24-error estimator and publication policy fixed. Eight input cases at five amplitudes give 40 pairs. Each row averages a per-case metric equally. No retuning was performed on the separate [rate input sequence](../engineering/control/test_rate.cpp). This is an engineering regression, with no independent flight data.

| Metric | P | PID + FF | Lower with PID |
|---|---:|---:|---:|
| Peak absolute angle, ° | 2.97425 | 2.89934 | 40/40 |
| Maximum single-station step, N | 64.11960 | 53.01627 | 40/40 |
| Integrated absolute error under load, °·s | 2.95344 | 2.47011 | 31/40 |
| RMS angle in seconds 20–22, ° | 0.00938 | 0.01205 | 7/40 |
| Peak modeled moment lag, N·m | 149.975 | 159.514 | 17/40 |

The peak step improved while average late residual and modeled lag increased. A lower peak alone cannot justify switching to flight hardware. No number here establishes adequate real-time margins, full-envelope performance, hardware independence or certification.
