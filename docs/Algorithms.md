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
