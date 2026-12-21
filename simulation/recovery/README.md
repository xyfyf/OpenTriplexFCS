# v0.16 fault isolation and emergency cruise

Continue to [v0.17 back-transition and landing](Terminal.md) for an earlier handoff, thermal feedback and a compliant pad.

[简体中文](README.zh-CN.md) · [Home](../../README.md) · [Dynamic allocation](../../docs/DynamicRecovery.md) · [Envelope](../../docs/Envelope.md)

Start at 45 m and 60 m/s. At two seconds one motor loses power. Which one failed? Can the aircraft hold altitude and reach the vicinity of an alternate? The six-degree-of-freedom plant receives the fault. The detector sees consecutive actuator readings. The test harness uses the injected location to check the result.

**Software research only.** The host experiment connects the normal controller to a separate emergency controller. The normal controller receives no fault flags and does not publish emergency commands. These cases cannot establish crew safety, remaining endurance or landing capability.

## Follow one flight

1. The [cruise experiment](cruise.cpp) runs the triplex controller at 200 Hz with envelope checks, surface allocation scheduling and a 20/37/43% cruise thrust preference per side. Four RK4 substeps per frame advance the plant and actuators. Wing support uses the local vertical projection of aerodynamic forces, including body forces. All three lanes share simulated truth.
2. [Fault isolation](../../engineering/control/FaultIsolation.cpp) predicts each lane's current actuator positions from the previous reading and last command. It looks for thrust deficits with spin-down or low delivery, and missing motion on excited nacelles and surfaces. Two lanes each need three successive discrepancies on the same axis. A jam at rest can be invisible. Multiple confirmed axes return `Ambiguous` and cannot authorize single-fault recovery. The detector taps synchronous raw readings upstream of the simulated staggered route link.
3. [Emergency cruise](../../engineering/control/EmergencyCruise.cpp) initializes the six-tilt rate loop from the last normal command. Entry requires a common tilt command of at least 1.46 rad. Hold the axes and split forward and upward thrust. Mass, airspeed, dynamic pressure, normal load, winding temperature and available propulsion power constrain bank and thrust. Bank is limited to 0.20 rad and falls to zero during an envelope caution. Divide power equally among healthy stations and invert the synthetic electrical model for a thrust cap. The example derates linearly over 90–110 °C and stops at 110 °C. Temperature is an external input. No battery or winding heat-transfer model is included.
4. Each lane estimates wind-corrected straight-line transit, turn time and height-change time for home and alternate. Multiply the time estimate by available propulsion power, add 25% and retain a separate energy reserve. Choose the lower cost admissible option across lanes, then switch only if the choice becomes infeasible. Bearing error drives bank, while height and airspeed errors drive pitch and thrust. The [rate loop](../../engineering/control/RateRecovery.cpp) and [five-axis allocator](../../engineering/control/DynamicRecovery.cpp) calculate a trial each tick.
5. Within 450 m horizontal distance, `HandoffRequired` stops the trial for approach handoff. When energy is insufficient or both sites are unusable, `ForcedLandingRequired` is an alert only. Terrain, obstacles, approach direction, hover energy and landing energy still need separate evaluation.

## Earlier gaps revisited

Results below use the current software. Only the first row includes a direct before-and-after run. Earlier tags have not been individually requalified.

| Question | Inputs and observations |
|---|---|
| Managed conversion and level-off | The original +6 m climb, 20° turn and +3 m/s east wind component aborted at frame 12316. After correction it completed 27,600 frames with 0.247 m peak height error. For height changes of −6, −3, 0, 3, 6 and 8 m and east wind components of −3, 0 and 3 m/s, all 18 runs of 138 seconds returned `TRACK`. Maximum height error was 0.3181 m. |
| v0.13 staggered readback and gust | Two alternating lanes with the third temporarily absent paired 59 frames. The same 12 s run included a 2 m/s tailwind pulse and one second of thermal warning. Peak height error was about 0.142 m. |
| v0.14 envelope and trim | Starting pitch of 0.134 rad with dynamic actuators over 12 healthy seconds gave 0.112 m peak height error. A return trial derated one station at 95 °C for 200 ticks. Another trial refused output at 110 °C. |
| v0.15 six-tilt fault | Six independent motor losses, each with 2 s before failure and 20 s after. All confirmed in 15 ms. Peak absolute height error was 0.444 m, peak absolute body yaw rate about 0.0106 rad/s. A separate headwind pulse with surface and motor lags of 100/60 ms against the predictor's 50/45 ms gave 0.447 m peak height error. |
| v0.15 lift and cruise | [Four hover cases](faults.cpp) lose one lift station each. All reported insufficient support for 87 frames after confirmation and lost about 0.289 m in 0.45 s after failure. The comparison shares airframe aerodynamics and inertias and changes propulsion geometry only. No full second route controller is provided. |
| Jam detection and handoff | Six nacelles and four surfaces jammed separately. Confirmation took 50 and 20 ms respectively after excitation. These cases test detection only. A separate motor 0 trial reached the alternate handoff radius at frame 5518. |

### Two corrections

- The [level-off support calculation](../../engineering/control/RotorSupport.cpp) held 1 g while the scheduled vertical acceleration was negative. The normal control law and publication review now use `scheduled_support`. With outbound or cruise intent and sufficient dynamic pressure, feedback, tilt and support, it uses `m(g + a_up)` for the tilt ceiling with a maximum reduction of 0.05 g. Measured support and the level-capacity check remain intact. Explicit projected support floors retain the original calculation. This change to normal control needs independent review.
- On the [surface rate plateau](../../engineering/control/ActuatorResponse.cpp), different commands can yield the same position. Compute the fixed step directly to avoid inverting a zero-width interval through roundoff. When every command gives the same endpoint, choose the one nearest the readback.

## Reproduce locally

Use a full build from the repository root. See the [build guide](../../runtime/CMAKE.md) for Windows CMake and Zig configuration. Executables on Windows have an extra `.exe` suffix. Keep generated CSV and HTML outside the repository. The report generator refuses to overwrite existing files.

```sh
b=../ot16
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build "$b" --parallel 4
ctest --test-dir "$b" -j 4 --output-on-failure
"$b/recovery_cruise" --csv > "$b/cruise.csv"
"$b/recovery_faults"
python3 -B simulation/recovery/report.py "$b/cruise.csv" "$b/recovery.html"
python3 -B simulation/recovery/sweep.py "$b/triplex_tilt" > "$b/grid.csv"
python3 -B tools/tilt11.py "$b/triplex_tilt" --jobs 4
python3 -B simulation/algorithms/signals.py "$b/triplex_tilt"
```

The plot shows the pre-command state and current command, sampled every 50 ms and every 5 ms during 2.0–2.5 s. The terminal frame has no trial. See standard error for stop reasons. Peaks and checks use every tick independently of chart sampling.

All 88 legacy 24-state PID cases matched their expected outcomes. Counts were 20 TRACK, 16 ABORT, 25 STOP, 8 FIXED, 7 FORWARD, 3 LATENT, 2 MISS and 7 RETAIN. The misses were a 50 m/s partial conversion and a crosswind turn without crab correction. Latent cases were two surfaces and one late nacelle jam. These legacy missions do not score the new detector. Realistic noise, fault probabilities, sustained control after multiple failures, full post-fault reconversion and landing remain untested.
