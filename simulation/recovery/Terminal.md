# v0.17 Back-transition, go-around and landing after motor loss

[简体中文](Terminal.zh-CN.md) · [Home](../../README.md) · [Cruise experiment](README.md)

**Isolated software-in-the-loop research.** Airframe, aerodynamics, power, thermal parameters and contact stiffness are synthetic. The controller returns trial commands to a host program. It has no hardware output, installation approval, crewed flight clearance or airworthiness approval.

## Distance and mass come first

The six-tilt model loses one motor at 45 m and 60 m/s. Two checks determine whether the vertical landing experiment can begin.

- **Is there room to stop?** The [stopping model](../../engineering/control/StoppingDistance.cpp) uses 64 m/s including a 4 m/s margin. At 0.85 m/s² deceleration, 0.4 m/s³ jerk and 0.5 s response time it requires 2,509.41 m. This experiment requests handoff at 2,650 m. The earlier 450 m entry returns `TooLate`. This entry check cannot guarantee actual stopping performance.
- **Can it balance in hover?** The [static trim solver](../../runtime/src/hover11.cpp) requires lift and simultaneous roll, pitch and yaw balance. At zero CG offset and 2,400 kg, losing motor 1 or 4 requires at least 7,777.69 N peak station capacity. Losing any other motor requires 7,845.32 N. The limit is 7,000 N. All six cases return `NoHoverTrim`. Complete back-transitions below deliberately use a lighter 1,850 kg model. Those results do not extend to 2,400 kg.

## Trace one frame

1. The [driver](terminal.cpp) starts near cruise trim and holds the initial command for the first frames. At frame 10 the plant alone loses one motor. Frames are 5 ms apart with four RK4 substeps each. The [observation guard](../../engineering/control/RecoveryGuard.cpp) compares height with clearance and actuator readbacks with an independent thrust proxy, then looks for compatible whole lanes. [Isolation](../../engineering/control/FaultIsolation.cpp) predicts the response to the previous command.
2. [Emergency cruise](../../engineering/control/EmergencyCruise.cpp) holds tilt and heads toward the surveyed site. [Terminal guidance](../../engineering/control/TerminalRecovery.cpp) limits reference speed by distance, bounds the rate of change of longitudinal acceleration and reduces nacelle angle monotonically with equivalent axial speed. It solves for pitch normal to the shaft and accounts for measured vertical aerodynamic support. Specific force predicts vertical motion between height and velocity corrections. Safety checks and voting still use raw navigation.
3. The [rate loop](../../engineering/control/RateRecovery.cpp) and [allocator](../../engineering/control/DynamicRecovery.cpp) predict actuator travel from measured positions and vote on complete commands. A larger penalty on thrust changes at speed reduces sensitivity to pitch noise near horizontal tilt. Physical residual thresholds remain unchanged. The host propagates `Transient` trials. Insufficient support or a failed vote stops the experiment. Rejected frames leave terminal controller state unchanged.
4. Descent requires 100 consecutive frames within 0.5 m of the site, below 0.25 m/s horizontal speed and within the other capture limits. Flare starts within 3 m. During descent a blocked pad, excessive displacement or abort request triggers a climb to hover if height and reserve allow it. A blocked pad during forced landing, before capture or below 1 m stops the trial. There is no automatic retry.
5. Pad contact uses a unilateral spring and damper on level ground. For positive compression z, normal acceleration is max(0, 225z + 27v_down). Normal load limits tangential resistance. Position and velocity are never reset. A contact majority and position, velocity and attitude checks permit proportional rundown. `Rest` requires zero command, each station below 5 N and quiet motion for 200 ms. About 4 cm of negative height represents pad compression. Tires, strut moments, slopes, ground effect and bounce qualification are outside the model.

## Two configurations and thermal feedback

The [profiles](../../engineering/control/TerminalRecovery.hpp) are copied at start with inertia, gain, actuator, thermal and configuration checks. Both examples share synthetic inertia, airframe aerodynamics and mass range. The four-lift configuration covers the vertical segment only, with zero CG offset and axial speed up to 8 m/s. Loss of a lift station blocks vertical landing.

| Parameter | Six tilt | Four lift, two cruise |
|---|---|---|
| Rate proportional gains | 10 / 10 / 3.2 | 8 / 9 / 4 |
| Motor and surface time constants | 45 and 50 ms | 60 and 65 ms |
| Return tilt rate limit | 0.28 rad/s | Fixed axes |
| Sink, flare and go-around speeds | 1.3 / 0.28 / 1.2 m/s | 1 / 0.22 / 1 m/s |
| Propulsion power ceiling | 2,200 kW | 2,000 kW |

The [thermal network](../../engineering/control/ThermalNetwork.cpp) has one battery, six winding and six inverter nodes. Station thrust, angle and axial speed drive an electrical power proxy. The model integrates energy in kWh and updates each node analytically from heat capacity, fractional losses and linear cooling. Battery derating at 55–65°C limits total power. Motor and inverter derating at 90–110°C and 85–105°C respectively limit station thrust. Trips and depletion latch. Temperatures, energy and cooling parameters are experiment inputs. Cell voltage, coolant dynamics and measured calibration are outside scope.

## Local host observations

| Case | Observed outcome |
|---|---|
| Separate losses at all six stations, 1,850 kg | All six at rest around 125.1 s. Contact at 0.284 m/s down, 21.80–22.12 kWh consumed. Each case had 203 transient frames in approximately 23,725 airborne terminal allocations. |
| Go-around | Abort requested crossing 6 m. Reached the hover criterion at 11.87 m without contact. 503 transient frames. |
| Forced landing | An artificial 94 kWh reserve out of 95 kWh triggers cruise refusal. The emergency screen considers all remaining energy for three surveyed sites. It rejects the 450 m site and selects 2,700 m over 3,400 m. Supporting lanes agree before commitment. At rest around 120.1 s. The screen uses maximum power times estimated duration. No terrain or obstacle search. |
| Noise and drift | Sinusoidal height, vertical speed and thrust noise with a gradual 120 N bias on station 0 in the third lane. Two lanes sustained 22,917 frames. Contact at about 0.284 m/s. |
| Double loss | Motor 2 lost first, motor 3 at 45 s. Confirmation 15 ms later stops the single-fault path. All 15 simultaneous motor readback pairs also deny single-fault authority. Dual-fault landing remains unproven. |
| Four lift, two cruise, 2,400 kg | Loss of pusher 4 near hover at 10 m. Contact at about 0.223 m/s. |

[Adverse tests](../../engineering/control/test_terminal.cpp) include 8,000 frames across 16 seeds with bounded noise and two-frame dropouts. No false confirmations occurred in that set. A persistent common zero readback fools the original detector and conflicts with the extra observation. **Matching bias in both height and clearance still passes.** All observations derive from one simulated plant. The independent proxy perturbs simulated thrust and the three contact signals share a reaction force. These cases establish neither physical independence nor a false-positive probability.

## Reproduce locally

From the repository root, see the [Windows build guide](../../runtime/CMAKE.md) for CMake and Zig. Append `.exe` on Windows. Keep generated files outside the repository.

~~~sh
b=../ot17
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build "$b" --target recovery_terminal test_terminal --parallel 4
ctest --test-dir "$b" -R '^(test_terminal|recovery_terminal)$' --output-on-failure
"$b/test_terminal"
"$b/recovery_terminal" --csv > "$b/terminal.csv"
~~~

CSV phase values −1 through 7 denote pre-handoff, approach, capture, descent, flare, go-around, escape hold, unload and rest. Samples are normally 100 ms apart with every frame at startup and after contact. See stderr for termination events. The lanes and axes masks identify usable channels and confirmed faults. Allocation values 5 and 6 denote transient and settled trials respectively.
