# Flight control library and wing-borne guidance
[简体中文](Flight-Control.zh-CN.md) · [Home](../README.md) · [Estimation and rate control](Algorithms.md)

**Start with the controller.** [A small C++20 client](../engineering/control/client/main.cpp) supplies three sets of estimates and a route. One successful call returns a complete command for six thrust values, six nacelle angles and four surface deflections. The library runs without a vehicle simulator or RTOS. All values and limits describe one synthetic six-tilt configuration. No flight approval or safe-exit claim follows.

## Triplex voting in two frames

Run [`attitude_client`](../engineering/control/client/attitude.cpp) first. It feeds the controller two fixed observations. After the first frame it marks the winning lane unavailable, so the remaining pair votes on the second frame. Build the two libraries and this one client.

```sh
b="$PWD/../ot-controller"
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_FLIGHT_ONLY=ON
cmake --build "$b" --parallel 4 --target opentriplex_flight opentriplex_computer
cmake --install "$b" --prefix "$b/pkg" --component Flight
cmake -S engineering/control/client -B "$b/client" -G Ninja -DCMAKE_PREFIX_PATH="$b/pkg"
cmake --build "$b/client" --target attitude_client
"$b/client/attitude_client"
```

On Windows, run this PowerShell block from the repository root with CMake, Ninja, and Zig on PATH.

```powershell
$zig = (Get-Command zig.exe).Source
$src = (Get-Location).Path
$b = (New-Item -ItemType Directory -Force -Path ../ot-controller-zig).FullName
$client = (New-Item -ItemType Directory -Force -Path "$b/client").FullName
cmake -E chdir $b cmake -S $src -B $b -G Ninja "-DOPENTRIPLEX_ZIG:FILEPATH=$zig" -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_FLIGHT_ONLY=ON
cmake --build $b --parallel 4 --target opentriplex_flight opentriplex_computer
cmake --install $b --prefix "$b/pkg" --component Flight
cmake -E chdir $client cmake -S "$src/engineering/control/client" -B $client -G Ninja "-DOPENTRIPLEX_ZIG:FILEPATH=$zig" "-DCMAKE_PREFIX_PATH=$b/pkg"
cmake --build $client --target attitude_client
& "$client/attitude_client.exe"
```

Expect the following output.

```text
frame 0, lane 0, roll 0.031985, pitch 0.130012 rad, rates -0.0060 / +0.0050 rad/s
frame 1, lane 1, roll 0.031940, pitch 0.130050 rad, rates -0.0120 / +0.0100 rad/s
```

Notice that `lane` switches from 0 to 1. The roll reference rate moves from −0.0060 to −0.0120 rad/s. The example compares the new lane's starting roll and pitch angles and rates against the previous publication. Any difference returns exit code 3. These displayed values are **issued controller references**. The example supplies the aircraft attitude as a fixed input.

Change only `roll_accel_rad_s2` in the example from `1.2` to `0.6`, then rebuild and rerun the client. Expect roll reference rates of −0.0030 and −0.0060 rad/s, the same lane switch, and the same pitch reference rates. A frame is 5 ms, so the roll reference rate can change by `0.6 × 0.005 = 0.003 rad/s` per frame. [Reference shaping implementation](../engineering/control/AttitudeProfile.cpp)

Follow two calls into the library. The example passes all three observations to [`FlightController::update`](../engineering/control/FlightController.cpp). [`Cycle::vote`](../runtime/src/PilotVote.cpp) selects one complete command. Run `ctest --test-dir "$b/client" -R '^installed_attitude$' --output-on-failure` to check the example.

## Wing takeover in five lines

After installing the library above, build [handover_client](../engineering/control/client/handover.cpp). It starts at cruise trim with fixed observations. On Windows use `cmake --build $client --target handover_client` and `& "$client/handover_client.exe"`.

```sh
cmake --build "$b/client" --target handover_client
"$b/client/handover_client"
```

```text
 59  votes=7 fresh=7 lane=0 transfer energy=0.22125 accel=+0.0000
 60  votes=7 fresh=1 lane=0 transfer energy=0.22125 accel=+0.0000
 61  votes=7 fresh=6 lane=1 wing     energy=0.22500 accel=+0.0000
401  votes=7 fresh=7 lane=1 wing     energy=1.00000 accel=-0.0030
402  votes=5 fresh=5 lane=0 wing     energy=1.00000 accel=+0.0000
```

* `votes` identifies voters and `fresh` identifies those with new actuator readback. Lanes 0, 1 and 2 contribute 1, 2 and 4. All three vote at frame 60, but only lane 0 updates. At frame 61 lanes 1 and 2 update and the mode becomes `wing`. The longitudinal wing share `energy` is still only 22.5%. The rotor law supplies the remainder.
* Frame 401 requests 60 m/s true airspeed. Lanes 1 and 2 estimate a slight headwind and lane 0 a slight tailwind. Remove lane 1 at frame 402. Lane 0 starts from the previous published acceleration. At 5 ms per frame and a jerk limit of 0.6 m/s³, reference acceleration `accel` may change by at most 0.003 m/s².

## Build the controller only

Use CMake 3.20+, Ninja, a C++20 compiler. From the repository root, build the library, test it with fixed sensor inputs and consume its installed headers and archive from a second project.

```sh
b="$PWD/../ot-controller"
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_FLIGHT_ONLY=ON
cmake --build "$b" --parallel 4
ctest --test-dir "$b" -L controller --output-on-failure
cmake --install "$b" --prefix "$b/pkg" --component Flight
cmake -S engineering/control/client -B "$b/client" -G Ninja -DCMAKE_PREFIX_PATH="$b/pkg"
cmake --build "$b/client"
ctest --test-dir "$b/client" --output-on-failure
"$b/client/flight_client"
"$b/client/wind_client"
"$b/client/transition_client"
"$b/client/turn_client"
"$b/client/vector_client"
"$b/client/balance_client"
"$b/client/feedback_client"
"$b/client/climb_client"
"$b/client/moments_client"
"$b/client/coupled_client"
"$b/client/changing_wind_client"
"$b/client/attitude_client"
"$b/client/computer_client"
"$b/client/executive_client"
"$b/client/link_client"
"$b/client/inertial_client"
"$b/client/power_client"
```

```cmake
find_package(OpenTriplex CONFIG REQUIRED)
target_link_libraries(flight_client PRIVATE OpenTriplex::Flight)
target_link_libraries(wind_client PRIVATE OpenTriplex::Flight)
target_link_libraries(transition_client PRIVATE OpenTriplex::Flight)
target_link_libraries(turn_client PRIVATE OpenTriplex::Flight)
target_link_libraries(vector_client PRIVATE OpenTriplex::Flight)
target_link_libraries(balance_client PRIVATE OpenTriplex::Flight)
target_link_libraries(feedback_client PRIVATE OpenTriplex::Flight)
target_link_libraries(climb_client PRIVATE OpenTriplex::Flight)
target_link_libraries(moments_client PRIVATE OpenTriplex::Flight)
target_link_libraries(coupled_client PRIVATE OpenTriplex::Flight)
target_link_libraries(changing_wind_client PRIVATE OpenTriplex::Flight)
target_link_libraries(attitude_client PRIVATE OpenTriplex::Flight)
target_link_libraries(computer_client PRIVATE OpenTriplex::Computer)
target_link_libraries(executive_client PRIVATE OpenTriplex::Computer)
target_link_libraries(link_client PRIVATE OpenTriplex::Computer)
target_link_libraries(inertial_client PRIVATE OpenTriplex::Computer)
target_link_libraries(power_client PRIVATE OpenTriplex::Computer)
```

The target exports the `OT_RATE_PID=1` layout and links the math library. Keep all translation units on the same ABI. Do not serialize struct padding or mix historical and current headers. For Windows builds add the [Zig flags](../runtime/CMAKE.md) to both configure commands.

## One input frame

### Step 1. Qualify measurements

```mermaid
flowchart TD
    L["Incoming IMU and aiding sensors"] --> F["Calibration and optional vibration filters"]
    F --> N["Independent ESKF in each lane"]
    N --> E["Three navigation estimates"]
    P["Pitot and static pressure"] --> A["Air data and force checks"]
    E --> A
    W["External wind and its sample time"] --> A
    C["Paired actuator readbacks"] --> A
    A --> G["Eligible lanes for this frame"]
```

### Step 2. Compute each lane’s demand

```mermaid
flowchart TD
    G["Eligible lanes"] --> T["Route cursor and flight director"]
    T --> H["Rotor and wing handover"]
    W["Per-lane wind trend"] --> H
    H --> E["Power, climb and pitch trim"]
    H --> B["Bank limit and corridor protection"]
    B --> Y["Coordinated turn and slip damping"]
    W --> Y
    E --> S["Optional roll and pitch profiles"]
    B --> S
    R["Last issued attitude reference"] --> S
    S --> Q["Quaternion attitude error and feed-forward"]
    Y --> Q
    Q --> PID["Body rate PID"]
    PID --> D["Total thrust and three moments"]
```

### Step 3. Check authority and choose a complete command

```mermaid
flowchart TD
    D["Total thrust and three moments"] --> A["Allocate six motors and four surfaces"]
    P["Power zones and motor ceilings"] --> A
    R["Last accepted command"] --> A
    A --> T["Rebalance support and check each tilt path"]
    T --> M["Verify individual and combined moment margins"]
    M -->|"retry from previous state"| H["Restrict handover"]
    H --> D
    M --> V["Vote on whole proposals"]
    V --> I["Recompute residuals and constrain integrals"]
    I --> U["Review wind, attitude and actuator bounds"]
    U -->|"direct interface"| O["Output"]
    U -->|"supervised interface"| K["Timing, permit and power"]
    K -->|"accepted"| O
    K -->|"rejected"| X["No new publication"]
    O --> RX["Optional A and B transport"]
    RX --> J["Independent measured feedback"]
```

### Follow one frame through the source

The [redistribution example](../engineering/control/client/balance.cpp) keeps the same 6,000 N total and the same three moments throughout. The initial split gives 4,000 N upward. Moving motors alone permits 4,150 N. Allowing 0.01 rad of movement on each tail surface raises that to 4,172 N. Looking only at the total suggests 4,200 N and misses the moment limit. The controller also checks the change in horizontal force. See the [allocation equations](Algorithms.md).

Open [vector.cpp](../engineering/control/client/vector.cpp) at step 1. With `plan.min_projected_support = .95`, the six measured motors provide 23,539.25 N of upward force. Applying the allocated thrusts at the measured angles gives 23,531.49 N. Allowing each nacelle to move independently lowers the bound to 23,530.31 N. Inspect `thrust_vector.measured_up_n`, `allocated_up_n` and `allowed_up_n` in that order. The last two are calculated. Rebuild the library and the client together because the route, request and output structures have changed size.

For a single algorithm, open [turn.cpp](../engineering/control/client/turn.cpp) and follow three values. The input station is `650 m` from the tangent. [TurnSchedule.cpp](../engineering/control/TurnSchedule.cpp) computes a goal of `57 m/s`. [TurnDirector.cpp](../engineering/control/TurnDirector.cpp) passes the current reference of `59.9999925 m/s` to the controller. The example also prints the remaining lateral margin.

Start with `f11_pilot_step` in [pilot11.cpp](../runtime/src/pilot11.cpp). Follow a successful call first, then inspect the rejection paths. [PilotCycle.hpp](../runtime/src/PilotCycle.hpp) defines the temporary state used by all five steps.

| Step | Source | What to follow |
|---|---|---|
| 1. Form proposals | [PilotLane.cpp](../runtime/src/PilotLane.cpp) | `prepare_route` reads each lane’s own position, speed and thrust. The route cursor and controller histories remain local. |
| 2. Coordinate crossings | [PilotGates.cpp](../runtime/src/PilotGates.cpp) | `compute` settles the crossing before recomputing dissenting lanes from the last commit. Heading, distance and thrust still come from the original measurements. |
| 3. Select a whole command | [PilotVote.cpp](../runtime/src/PilotVote.cpp) | `vote` checks isolation and protections. When only one pair agrees on geometry, departure, return and final voting use that same pair. |
| 4. Track the issued vector | [CommandFeedback.cpp](../runtime/src/CommandFeedback.cpp) | `track_issued` reconstructs loads from the six winning thrusts, four surfaces and each lane’s own measured angles before updating integrals. |
| 5. Review and commit | [GuidanceReview.cpp](../engineering/navigation/GuidanceReview.cpp) | With `FlightComputer`, check the heading step, remaining distance and stopping demand against the winning sensor lane before switching banks. |

For managed turns, distinguish `turn.goal_mps` from `turn.speed_mps`. A feasible goal must satisfy every supporting lane’s speed interval. The issued speed continues from the last published speed and acceleration. The [voting example](../engineering/control/test_turn_vote.cpp) shows how nearly identical references can hide different goals. The [release checks](../engineering/control/test_turn_release.cpp) use `confirms_turn` on the controller before advancing its state. This verifies the turn against the winning lane and its observations. Other publication checks still apply.

**A concrete crossing.** Two lanes measure stations 1999.88 m and 2000.18 m at a 2000 m tangent. Their midpoint of 2000.03 m selects the next leg. Each lane retains its own progress of −0.12 m or +0.18 m. See `measured_fix_crossing` in [test_pilot.cpp](../engineering/control/test_pilot.cpp).

### Read the results from fixed inputs

[changing_wind.cpp](../engineering/control/client/changing_wind.cpp) reads 61 fixed frames. With untimed wind, the pitot trend alone allows the takeover count to reach 60. Five timed observations show a tailwind growing at 4 m/s². Predicted axial speed falls from 55 to 52 m/s and the lift ratio from 1.190 to 1.064, resetting the count. See the [transition assumptions](Transition.md).

[attitude.cpp](../engineering/control/client/attitude.cpp) uses two frames. With `plan.attitude_limits` set to `{1.2, 1.0}`, the initial roll and pitch rates are −0.006 and +0.005 rad/s. After the winner drops out, another lane continues from the same angles and rates to −0.012 and +0.010 rad/s. Compare `out.attitude_profile.origin` and `issued`.

[moments.cpp](../engineering/control/client/moments.cpp) compares two yaw floors on the same observation. Read `out.moment_hold` for the transfer decision, `out.feedback.lane[i].moments` for the constrained directions and `blocked_rate_axes` for the integrals actually limited. Call `confirms_moments` on the pre-update controller to verify margins.

[feedback.cpp](../engineering/control/client/feedback.cpp) calls `update` once. Lane 1 wins. The two other roll moments miss by +240 and −240 N·m. Read `residual[1]` in each `out.feedback.lane[i]`, then bit 0 of `blocked_rate_axes`. With all six nacelles vertical the total thrust error is nearly zero, yet the along-track deficit is 345.60 N. Only `OT_BLOCK_SPEED` is set in `force.blocked`.

[climb.cpp](../engineering/control/client/climb.cpp) varies the per-motor ceiling at fixed attitude and airspeed. Compare `maximum_ground_climb_mps` and `permitted_mps`. A negative maximum indicates inadequate power for level flight. This component can withdraw positive climb. It cannot select a descent path.

**Review order.** Use `confirms_turn`, `confirms_vector`, `confirms_moments`, `confirms_wind`, `confirms_attitude`, `confirms_slip` and `confirms_climb` on a controller that still has its previous state. Call `confirms_feedback` on the controller just updated successfully to check the complete command, vote and isolation masks, residuals and integrals. The higher-level `FlightComputer` keeps both banks. The C function `f11_publication_ok` can check one proposal. Reviewing history requires the previous state as well. Rebuild all consumers with the library.

[coupled.cpp](../engineering/control/client/coupled.cpp) sets the three floors to 1,800, 650 and 50 N·m. Each axis passes on its own, but `moments.box.minimum_scale` is only 0.63047. Halving all three floors brings the scale to 1.26093 and restores `rate_budget.growth_fraction` to 1. These settings illustrate the calculation. Zero `coupled` retains separate axis checks.

### Calling convention

1. Compile 2–10 local fixes with [`ot_plan`](../engineering/control/plan.cpp). Activate [`f11_pilot_init`](../runtime/include/pilot11.h) with an explicit initial frame and previous actuator publication. Start from established hover or already aligned cruise. A route change requires a deliberate new initialization.
2. Call [`f11_pilot_step`](../runtime/src/pilot11.cpp) once per 5 ms logical tick. Each valid bit needs a matching `sample_frame`. `F11Sense` contains local NED position and velocity, body-to-NED unit quaternion `[w,x,y,z]`, FRD rates, wind, axial airspeed, density, mass, CG, measured wing support and actuator readback. The caller owns sensor qualification. Use metres, seconds, kg, newtons and radians. Positive tilt rotates up-thrust toward body forward.
3. The [director](../engineering/control/route.cpp) advances at a measured tangent crossing. Near a boundary, two compatible lanes can settle which leg to evaluate. With only two compatible lanes straddling a boundary, their midpoint determines the crossing. `gate_rule` and `realigned` expose the decision. All rate loops still use their own measurements. A jump over a complete segment is rejected.
4. Each lane calls [`f11_fly`](../runtime/src/tilt_law11.cpp). Only physically compatible [whole proposals](../runtime/src/vote11.cpp) can vote. Reentry requires 20 consecutive matches to both members of a healthy pair, including mode and control weights. A lane missing samples during cruise must regain transfer evidence before reentry. Recovery cannot clear a genuine protection latch.
5. On `F11_PILOT_OK`, `action.command` and the new state are available together. Any other status leaves both objects unchanged. It grants no authority to repeat old commands. The enclosing supervisor owns deadlines, bus delivery, common-cause detection, power limits and degraded exits. The route library rejects lanes reporting failed airframe equipment. The separate SIL mission has additional failure studies.

## Choose an input boundary

[FlightController](../engineering/control/FlightController.hpp) takes three already qualified estimates. Read [main.cpp](../engineering/control/client/main.cpp), then [update](../engineering/control/FlightController.cpp). [FlightComputer](../engineering/navigation/FlightComputer.hpp) also owns three estimators and the observation history. Start with [computer.cpp](../engineering/control/client/computer.cpp) and follow [the frame transaction](../engineering/navigation/FlightComputer.cpp). The example's identical inputs illustrate a call. They provide no evidence of sensor independence.

| Step | Input, processing and rejection |
|---|---|
| 1 · [Acquire](../engineering/navigation/SensorAcquisition.cpp) | One context per suite. Synchronous SPI and I²C callbacks read ICM-42688-P, LIS3MDL, BMP280 and MS4525DO devices. Feed UBX NAV-PVT one byte at a time. A successful poll can contain missing measurements. Check each status. |
| 2 · [Time alignment](../engineering/navigation/NavigationLane.cpp) | Align with a known position, velocity, attitude and local origin. Use `prime` for slower sensors before activation. Six IMU samples cover at most 25 ms of accepted delay. Pressure keeps its trigger epoch. GNSS local arrival can align to the nearest IMU within 2.5 ms. Other aids require an exact match. |
| 3 · [Estimate](../engineering/navigation/eskf.cpp) | The default 24-error ESKF estimates horizontal wind. The 22-error build requires external wind. Supply density or static air temperature, plus wing support, actuator readback and vertical wind. Valid barometer, magnetic and GNSS updates expire after 100, 250 and 300 ms. |
| 4 · [Admit](../engineering/control/FlightController.cpp) | Release times stay within ±1 ms of the original 5 ms schedule. Navigation, air data and readback may be at most 5, 25 and 10 ms old. The next navigation timestamp must advance. Report masks use bits 0, 1 and 2. |
| 5 · [Commit](../engineering/navigation/FlightComputer.cpp) | `accepted()` authorizes exactly one command. On rejection, both the control and navigation snapshots stay unchanged. Diagnostics describe the attempted update. Discard the previous output. Bus I/O cannot be undone. Loss of a frame deadline or quorum requires a separate supervisor. |

After an IMU gap over 10 ms, an isolated lane needs independent realignment. After a route gap over 200 frames, the pilot can rebuild a shadow cursor from the leg, phase and clock of two agreeing peers. The returning measurements must agree with both peers. Protection latches, a return or disagreement block this restart. No peer filter or control integrator is copied. Normal voting probation still applies. The estimator admits positions within ±5 km on each axis, a smaller domain than the route-only north limit.

The [register-to-command check](../engineering/navigation/test_acquisition.cpp) uses fixed register bytes. [Navigation checks](../engineering/navigation/test_navigation_lane.cpp) compare the state and covariance of delayed and chronological measurements. [Computer checks](../engineering/navigation/test_computer.cpp) cover rejection, retry and an isolated IMU. None of these measure bus timing or establish a worst-case execution time.

## Why a sensor lane was excluded

Read [the frame definition](../engineering/control/FlightInputs.hpp) and [the admission checks](../engineering/control/AirDataMonitor.cpp). Inspect `Decision::air` or `ComputerReport::control.air` even on rejection. The checks apply to the three C++ entry points. A caller of the underlying `f11_pilot_step` C interface still owns upstream sensor qualification.

| Field | Interpretation |
|---|---|
| `timed_lanes` | Passed timestamps, qualification and frame checks. |
| `credible_lanes` | Passed local input, pressure identity and physical residual checks. |
| `compared_lanes[i]` and `pair_issues[i][j]` | First check bit j in row i. A zero issue mask only has meaning for a compared pair. |
| `usable_lanes` | Permitted to calculate a candidate. Isolated lanes still face a probation period. |
| `FlightOutput::voting_mask` | Only available after acceptance. Identifies the actual supporting command voters. |

All comparisons use the same pair for speed, density, dynamic pressure, horizontal and vertical wind, and wing support. If A agrees with B and B with C but A differs from C, three live lanes have no unique pair. `AmbiguousPair` refuses the frame. An already isolated observer cannot remove a healthy pair. See [fixed comparisons](../engineering/control/test_air_data.cpp).

The sensor path projects bias-corrected IMU specific force onto local up and compares it with the sum of the measured rotor and aerodynamic loads divided by weight. Specific force at level rest points up at one g. At zero sensor skew, a discrepancy over 0.55 g is rejected immediately. A discrepancy over 0.18 g requires four same-sign distinct readbacks. The thresholds increase by 5 g/s times the timestamp difference. For external estimates, `force_checked == false` means the check was unavailable. Wind estimated with the same pressure sensor can mask an airspeed bias. Shared attitude, installation or calibration errors can pass the checks. These residuals cannot identify the failed device.

### Five IMU samples per control frame

Run [`inertial_client`](../engineering/control/client/inertial.cpp) for a fixed input example. Keep the default single-sample mode or select `ImuSchedule::FiveAt1kHz` for each high-rate lane when aligning. The latter requires all five samples, exactly 1,000 µs apart from the last estimate. A missed block leaves a gap that requires a new alignment on that lane. Never backfill it with repeated values.

| Input source | Calls per 5 ms |
|---|---|
| Calibrated body data | Give each [sampler](../engineering/navigation/InertialSampler.cpp) one sample per millisecond. The first four `push` calls return `S_WAIT`. Only `S_OK` on the fifth call permits `Measurements::set_block`. |
| ICM-42688-P registers | Set `SensorConfiguration::high_rate` before initialization. Call [`capture_imu`](../engineering/navigation/SensorAcquisition.cpp) at 1, 2, 3 and 4 ms, requiring `S_OK` each time. A normal `poll` reads sample five and the other devices. Check `status.imu` separately from the return value. |
| Shaft tachometers | Call `observe` or `observe_rpm` with a station index 0–5, measured RPM, sample time and reception time. Without fresh speed data the corresponding notch fades out. The low-pass sections remain active. |

[NavigationLane](../engineering/navigation/NavigationLane.cpp) propagates the estimate and covariance five times. It applies available aiding observations once at the final epoch. Delayed corrections replay each saved sub-sample. `inertial_samples` counts the new samples and `replayed_inertial_samples` counts the earlier ones reprocessed for a correction. The [fixed tests](../engineering/navigation/test_inertial_sampler.cpp) compare these results with one-by-one updates.

The [filter](../engineering/navigation/VibrationFilter.cpp) tracks up to two orders per shaft, merges nearby centers and applies fixed filtering. The four-pole default uses 1× and 2× shaft speed, Q = 6 and a 60 Hz cutoff. Order means a multiple of shaft rotation frequency. For example, 2,400 RPM gives 40 and 80 Hz. Actual blade counts and structural modes require independent identification.

**Delay and rejection.** With all six shafts at 2,400 RPM and the tracking notches 20% engaged on the fifth sample, `response(5.)` freezes the current coefficients. The default 60 Hz four-pole filter gives about 7.07 ms of group delay near 5 Hz. The example selects `TwoPoleWithFoldNotches` with a 70 Hz two-pole low pass and fixed notches at 200 and 400 Hz. It gives about 3.72 ms. This option suppresses the two frequencies that fold to DC but provides less rejection near 100 Hz. Recalculate after RPM or notch depth changes. At a notch zero, `phase_defined` is false.

The age gate checks acquisition timestamps. These calculations omit sensor, transport, navigation and actuator delays and cannot establish closed-loop stability or phase margin. Scheduling at 1 kHz, worst-case execution time and the filtered noise model remain unverified.

### From pressure to airspeed

`poll_with_temperature` uses BMP280 static pressure, an externally measured static air temperature and MS4525DO impact pressure. [AirDataComputer](../engineering/navigation/AirDataComputer.cpp) applies a calibrated offset, die-temperature drift and scale, then uses dry-air density and the subsonic isentropic pressure relation. The pressure supplied to the estimator is dynamic pressure. Read `AcquisitionStatus::air` for the calibrated input, axial speed, equivalent speed and Mach number. Neither chip temperature substitutes for outside air temperature. The original `poll` path accepts supplied density and treats the adjusted pressure as dynamic pressure directly.

At the pitot timestamp, static pressure and temperature may be up to 75 ms and 475 ms old. This leaves 25 ms for retaining pressure observations. [Analytic checks](../engineering/navigation/test_air_computer.cpp) cover a known Mach number and timestamp wrap. The model assumes aligned, unobstructed probes and does not correct for moisture, installation effects or rotor wash.


### Optional temperature and range probes

Set the options before initializing each acquisition context. Both are off by default. The [register fixture](../engineering/navigation/test_acquisition.cpp) passes the decoded observations to the actual estimator. An acquisition call can succeed with individual measurements unavailable. Inspect the device status and optional sample separately.

```cpp
SensorConfiguration config{};
cal_identity(&config.calibration);
config.sht3x_address = 0x44;
config.lidar_lite_v3 = true;
SensorAcquisition suite{};
Measurements data{};
AcquisitionStatus status{};
if (suite.initialize(bus, config) == S_OK) {
    const bool acquired = suite.poll_from_probes(now_us, data, status);
    // Continue polling this same suite at each acquisition epoch.
}
```

- [SHT3x-DIS](../engineering/sensors/drivers/Sht3x.cpp) at `0x44` or `0x45` issues `0x2400` every 100 ms. Read six bytes after at least 16 ms. Both words must pass CRC-8. A failed check withdraws the cached temperature. Only temperature enters the dry-air density calculation. Installation heating and airflow recovery require separate characterization. See the [Sensirion data sheet](https://sensirion.com/media/documents/213E6A3B/63A5A569/Datasheet_SHT3x_DIS.pdf), sections 4.3 and 4.12–4.13.
- [LIDAR-Lite v3](../engineering/sensors/drivers/LidarLiteV3.cpp) at `0x62` requires a STOP between pointer write and read. The bus owner must serialize the two transfers. The driver stamps each sample at its own successful trigger, limits latency to 25 ms and screens health, process errors, missing echoes, secondary returns and clipping. The last two are conservative project exclusions. Range bounds of 0.15–40 m are input limits only. See the [Garmin manual](https://static.garmin.com/pumac/LIDAR_Lite_v3_Operation_Manual_and_Technical_Specifications.pdf), pages 4 and 6–9.

The [bus tests](../engineering/navigation/test_environment.cpp) use fixed bytes. No new connector is fitted to the existing Sense drawing. Provide a suitable bus, power supply, voltage translation and isolation outside that drawing. The callbacks are synchronous and must have their own timeouts. No end-to-end timing measurement has been made.


## How a frame reaches the output

The [supervised example](../engineering/control/client/executive.cpp) runs one frame from [fixed input values](../engineering/control/client/ExampleInputs.hpp). It needs no vehicle model. Read [FlightExecutive.cpp](../engineering/navigation/FlightExecutive.cpp) from `prepare` to `publish`. `FlightComputer::update` and `FlightController::update` are direct research interfaces. They bypass the supervisor.

| Call | Effect |
|---|---|
| `align` → optional `prime` → `start` | Supply a common local datum, a nonzero boot epoch, the first frame and schedule, a previous command, the route and four explicit power ratings. The caller owns the clock, epoch and authorization source. |
| `prepare` | Check [16 feedback axes](../engineering/navigation/ActuatorMonitor.cpp). Advance navigation and control in a separate bank. Return a ticket and diagnostics. Commands remain private. |
| `publish` | Recheck time, ticket, permission, voting lanes, observation ages, movement and [zone power](../engineering/control/PowerBudget.cpp). Only `published()` allows the caller to read a new vector. Navigation, control, tracking history and power credit advance together. |
| `check_deadline` / `stop` | Call the deadline check even if input or permission never arrives. An inhibited instance retains the first fault. External restart requires `stop`, fresh alignment and a newer epoch. |

For a nominal sample at 5,000 µs the permitted publication interval is **[8,200, 8,500) µs**. Sampling jitter does not move it. A grant must be issued inside this interval, cover all voters and be no more than 200 µs old. A wrong ticket, early call or invalid grant time can be retried inside the window. Reversed time, deadline overrun, stale voting input, denied permission, failed tracking, lost consensus or insufficient power inhibit this instance. The caller's output buffer may still contain old data. Never forward it on a failed call. Serialize all calls and keep the object outside the cyclic task stack. Compare 32-bit microsecond times less than half a counter range apart.

[Tracking](../engineering/navigation/test_actuator_monitor.cpp) compares the complete feedback vectors across lanes. It uses the minimum and maximum published demands in each axis's lag window. Bits 0–5 mean thrust, 6–11 mean tilt and 12–15 mean surfaces. The default confirmation rule needs four consecutive same-direction violations supported by distinct measurement pairs. A repeated sample supplies no new evidence. The tolerance and lag values are hypotheses. Three agreeing instruments can still share a bias.

[Power accounting](../engineering/control/test_power_budget.cpp) bounds the load using the previous vector, voting readbacks, the proposal and a supplied upper bound on axial speed. Above the continuous rating, excess kW times elapsed seconds consumes kJ. Below it, only the configured fraction of unused power restores credit. The check covers the next frame's deadline. The [synthetic model](../runtime/src/supply11.cpp) cannot infer battery state, motor temperature or a safe response to a failed supply. The [software transaction](../engineering/navigation/test_executive.cpp) cannot acknowledge device delivery, authenticate a permit, run a watchdog in the background or guarantee a safe aircraft state after an inhibit.

The [local projection](../engineering/navigation/LocalProjection.cpp) uses a fixed latitude scale, wrapped longitude and mean sea level heights. GNSS and the route use the same local axes. The computer rejects mismatched alignment origins, legs or orbit extrema outside ±5 km and a new braking line ending outside that chart. See the [dateline and orbit cases](../engineering/navigation/test_projection.cpp). These are local geometric limits. Tracking errors and obstacles require separate checks.

### How a reduced motor rating reaches the allocator

Try [power_client](../engineering/control/client/power.cpp). At 2,400 kg the level-hover example starts at 3,922.66 N per motor. It caps station 0 at 3,850 N. The allocator can change the other five demands and all four surfaces to track total thrust and moments. Compare `capped_stations` with `binding_stations`. The first mask records a smaller command range. The second marks the upper limits actually reached.

1. Set `ExecutiveConfig::require_power_preview = true` and call `prepare(frame, preview)`. Match the boot epoch and frame number. The preview must be no more than 1,000 µs old at acquisition release. A missing or stale preview gives no candidate. A credible supply with no admissible planning box inhibits the instance. The legacy path without a preview uses kinematic bounds and still checks actual power at publication.
2. [PowerAllocation.cpp](../engineering/control/PowerAllocation.cpp) uses the greater of the previous command and qualified feedback per motor and allows a full positive tilt step. Both ends of the release window constrain short-term energy credit through the next deadline. Winding pairs share their two zones. When a zone fills, only motors on that zone stop gaining headroom. Convexity of the synthetic power curve makes linear interpolation conservative. The simultaneous upper corner is evaluated again.
3. [RotorSupport.cpp](../engineering/control/RotorSupport.cpp) checks the resulting vertical capacity before tilt. The [allocator](../runtime/src/tilt_alloc11.cpp) solves for each lane within those ceilings and ±200 N per motor. Conflicting limits reject the command. Lanes disagreeing on vertical support cannot share a vote. A command is never clipped after voting.
4. Supply a fresh permit. If the preview included station limits, the permit must include them too. The [executive](../engineering/navigation/FlightExecutive.cpp) rechecks the real demand and the whole box used to schedule tilt. `PowerEnvelopeChanged` means the command itself fit, but its assumed authority did not. Only the actual accepted vector advances the ledger. See [power fixtures](../engineering/control/test_power_allocation.cpp) and [publication fixtures](../engineering/navigation/test_power_release.cpp).

The box can reject a condition that a coupled thrust and tilt solver could accommodate. A failed supply zone or a jammed station still requires separate failure management. These data describe a mathematical model and supply no evidence of physical motor or battery performance.


### How delivery and feedback differ

Run [`link_client`](../engineering/control/client/link.cpp) with two fixed input frames. The first uses independent bootstrap readings. The second consumes observations associated with its predecessor. The result uses the example clock in microseconds. A lane mask of `7` means all three lanes.

```text
published_us=8300 delivered_us=8410 readback_lanes=7 tracking_lanes=7 next_frame=1
```

| Step | What to check |
|---|---|
| [Encode](../engineering/navigation/ActuatorPackets.cpp) | Pass a successful `Publication` to `expect` and `encode_command`. Both paths carry the entire vector. The encoder checks fields but cannot authenticate a caller or prove permission. |
| [Receive](../engineering/navigation/CommandReceiver.cpp) | Call `receive` with the actual arrival path and time. The receiver checks motion on receipt. Once the two payloads agree, `take` returns the vector once. Poll even if both paths are silent. A mismatch, clock reversal or missed deadline inhibits further delivery until a new epoch. |
| [Read back](../engineering/navigation/ReadbackCollector.cpp) | Each source supplies actual measured values, the applied command stamp, a shared application time and its own sample time. Supply wing load and wind separately at the sample time. `attach` needs both paths per source and at least two sources matching the same application event. |
| [Inspect](../engineering/navigation/ActuatorMonitor.cpp) | Call the next `prepare` only after `attached()`. The monitor compares complete measured vectors and checks tracking. A refused call can leave old data in its destination. Do not forward them. |

The [interface](../engineering/navigation/ActuatorLink.hpp) assumes a delivery and application budget of 500 µs from publication, with a hard cutoff 4,000 µs after nominal sampling. The next sample is due at 5,000 ± 1,000 µs. Calls use one serial, wrapping clock. Start a new nonzero epoch before reusing a frame number. Losing one command path blocks this receiver. A collector may exclude a single failed observation source. These assumptions are for host research. No physical bus, actuator latch, fault isolation or safe continuation is demonstrated.

[OTAL v1](../engineering/navigation/test_actuator_link.cpp) uses 164 bytes in network byte order. Bytes 0–7 hold `OTAL`, version, kind, path and source. Bytes 8–19 hold epoch, frame and publication or sample time. The command uses bytes 20–22 for voters, isolation mask and mode. The readback uses bytes 20–31 for application time, command CRC normalized to path A and observation fault mask. Unused fields are zero. Bytes 32–159 contain 6 thrust, 6 tilt and 4 surface values as binary64. CRC-32C covers the first 160 bytes. The separate [bench protocol](../hardware/sil/transport12.h) carries pre-vote offers and has a different layout.

## Airborne departure and arrival

The [executive example](../engineering/control/client/executive.cpp) starts in a hover 12 m above the local datum. The first waypoint is at 18 m and the last at 12 m. Optional procedure settings apply at activation. Omitting `departure` preserves the original forward ramp. Omitting `arrival` ends the route at a hold or orbit. These settings require a matching rebuild of the library and caller.

```cpp
route.rotor.departure = HoverDeparture{.initial_height_m = 12.};
route.rotor.arrival = HoverArrival{.surface_height_m = 2., .final_clearance_m = 4.,
                                   .escape_height_m = 20.};
frame.rotor = {.issued_frame = frame.number, .action = RotorAction::Hold};
```

| Phase | Command and evidence |
|---|---|
| `DepartureHold` → `Climbing` | Renew `Climb` to raise the reference after two lanes each record 20 stable feedback samples. The forward clock stays stopped. |
| `Ready` → `OnRoute` | Stabilize at the first height, then issue a new `Depart` edge. A held request must be released first. A return during the departure hold latches cancellation. |
| `ArrivalHold` → `Descending` | Reach the planned stop in rotor mode. Renew `Descend` with two compatible ranges agreeing with the surface datum. Unplanned returns cannot start an arrival. |
| `FinalHover` | The example holds 4 m above a surface at 2 m, giving a local reference of 6 m. No surface contact, disarm or landing authorization. |
| `GoAround` → `EscapeHover` | An explicit request, or loss of tracking or range agreement after starting descent, latches a climb to 20 m in the example. Further descent is blocked. |

[Vertical guidance](../engineering/control/RotorDirector.cpp) limits commanded rise to 1.5 m/s, descent to 0.70 m/s and acceleration to ±0.5 m/s². A command older than 40 frames behaves as `Hold`. A latched go-around takes precedence. A commanded reversal must arrest the existing descent first. A go-around request does not assure climb, obstacle clearance or power margin.

[Evidence checks](../engineering/control/RotorEvidence.cpp) assume a known level surface and support an initial clearance up to 38 m and a final clearance of at least 3 m. The sensor path keeps the accepted slant range projected at its original IMU epoch. Clearance must stay within 100 ms of acquisition through publication. The transition evidence and command vote need two common lanes. Inspect `output.rotor` and the [fixed examples](../engineering/control/test_rotor_director.cpp). The host logic has no independent safety monitor for an incorrect route or common pad datum.


**Hover admission.** The vertical components of the six measured thrust vectors must sum to at least 85% of weight. Combined support including the wing must be between 94% and 115%. Starting climb, releasing departure and starting descent each require a stable pair with fresh feedback. Descent also needs valid range measurements on that pair. A high command ceiling cannot compensate for insufficient measured thrust. Changing a thrust, tilt or surface value at the same feedback epoch triggers `ChangedReadback`.

For alternating 100 Hz buses, one request can span two consecutive 5 ms frames. The first lane must have voted on the previous frame. Its readback must still be valid and unchanged, and a different lane must supply a new sample now. Descent requires agreeing range data on the same pair in both frames. `fresh_stable_lanes` marks new samples and `carried_lanes` marks one retained observation. Two held packets, a different pair, an expired request or a withdrawn command cannot complete this release. See the [vertical procedure fixtures](../engineering/control/test_rotor_director.cpp).

## Rate gains in conversion and wing-borne flight

Set `FlightPlan::rate_schedule` to interpolate roll, pitch and yaw gains across rotor-borne flight, conversion and wing-borne flight. Each axis is limited by its control authority, axial dynamic pressure, the smallest of the six measured tilt angles and measured wing support. An all-zero configuration retains the default rate loop. [`example_rate_schedule`](../engineering/control/RateSchedule.hpp) and its gain bounds are for host research.

Each lane starts from the previous winning weights and uses its own inertial, air-data and actuator observations. When its readback timestamp equals its last accepted timestamp, that lane can only keep or decrease its wing weight. Fresh air data and support measurements can still drive a bounded reduction. New valid readback permits at most one cycle of growth.

On its own, a lane reusing readback holds forward tilt and wing authority. The [fixed-input test](../engineering/control/test_wing.cpp) supplies 59 new observations that qualify for wing takeover. Reusing sample 59 leaves acquisition pending, and the next qualifying sample completes the dwell. Authority can still decrease when wing support falls. The paired case below allows two staggered buses to contribute one observation each.

Read `out.rates.schedule` for desired and issued weights and limiting flags. `out.rates.axis` exposes the P, I, D, feed-forward and gyroscopic contributions. Each lane's integral after the vote is in `out.feedback.lane[i].integral_rad_s2`, alongside `rate_schedule_flags` for reused readback. Rebuild the library and clients together. [Controller unit test](../engineering/control/test_rate_release.cpp)

The [triplex vote](../runtime/src/PilotVote.cpp) requires fresh readback on the winner before increasing forward tilt, wing authority or scheduled PID weights, or first entering wing mode. With all three voting, at least one other voter must also update in this frame. Inspect `fresh_readback_mask` for actual updates and `OT_READBACK_HOLD` for a missing pair. If the final group shrinks and an advancing proposal loses that backing, the vote returns `NoConsensus`. The caller must not reuse an old output.

A departure procedure pause sets `OT_TRANSFER_PAUSED`. A readback hold preserves the 19th qualifying departure observation so the next good update can complete the 20-sample route handover. A new allocation shortfall still resets the count. See the [executive test](../engineering/navigation/test_executive.cpp) and [handover test](../engineering/control/test_pilot.cpp).

With just two alternating 100 Hz buses, the same voters can form one pair across adjacent 5 ms frames. Suppose only A updated during the last hold. If B updates now and A retains the same timestamp and readings within the 10 ms age limit, B can advance once. `carried_readback_mask` marks A. Its PID schedule still sees repeated readback. Two held samples, a changed voter group or a return request cannot reuse the observation. The [six lane orderings](../engineering/control/test_rate_release.cpp) start with both fresh, then take 59 pairs to reach confirmation 60 on frame 119. Return and hover release have separate timing rules. Rebuild both library and clients after the public structure changes.

See [conversion control](Transition.md) for allocation, gust response and fault proposals. After installing as above, run `cmake --build "$b/client" --target recovery_client`, then `"$b/client/recovery_client"`. In Windows PowerShell run `& "$client/recovery_client.exe"`. This example only prints proposals and refusals.

## Fixed-wing selections

On an established straight cruise leg, the operator can select a track or heading, an altitude or vertical speed with altitude capture, and a ground or true airspeed. Leave any unselected axis at its default. The [director](../engineering/control/FixedWingModes.cpp) runs independently in each lane after segment agreement. The route keeps its measured progress. A lateral selection has a cross-track guard and releases before a turn or planned braking.

```cpp
frame.selection = {
    .issued_frame = frame.number,
    .lateral = opentriplex::LateralMode::Track,
    .vertical = opentriplex::VerticalMode::VerticalSpeed,
    .speed = opentriplex::SpeedMode::TrueAir,
    .angle_rad = 0.05,
    .height_m = 24.0,
    .vertical_mps = 0.8,
    .speed_mps = 60.0,
};
```

Renew an intentional selection within 40 frames (200 ms). Assign `frame.selection = {}` to resume the plan. Check `selected_axes`, `rejoining_axes` and [selection_flags](../engineering/control/modes.h). A valid flight frame can contain a refused selection. Height and speed references have bounded derivatives. A return request has priority and captures the active selected references. These are local guidance experiments, with no certified avoidance or guaranteed recovery corridor. See [fixed inputs and expected values](../engineering/control/test_modes.cpp).

During a turn, true airspeed selection uses the course reachable on this tick, including crosswind and vertical airflow. If that triangle is infeasible, all selected axes resume the plan from their previous published references. After a gate forces a rejoin, clear every selection before engaging again. A corridor lock requires releasing the lateral selection.

## Flight phases and authority

The [tilt and fixed-wing guide](Transition.md) walks through a cruise review, rotor support, airspeed prediction, the shared lift budget and the reasons for refusing a selection. Rebuild library and clients together after changes to the public structures.

The route describes the requested maneuver. Measured lift and control authority determine which law can act on each axis. The following limits describe the local research model.

| [Mode](../engineering/control/conversion.cpp) | Decision and output |
|---|---|
| `rotor` → `accelerate` | An outbound or cruise request starts acceleration. Tilt is initially restricted by dynamic pressure, measured lift fraction and the lag of the slowest station. |
| `transfer` | Minimum tilt above 0.45 rad, support above 0.28 and lift capacity ratio above 0.55. Partial energy authority is limited to 60% before acquisition. |
| `wing` | 60 consecutive samples meet the gate. Minimum tilt ≥1.46 rad, spread ≤0.045 rad, support 0.80–1.22 and capacity ratio ≥1.18. Incidence, slip, vertical speed, path, wind and sequence also gate entry. |
| `reload` → `decelerate` → `rotor` | On a planned or protective return, nacelles may move back toward vertical at up to 0.30 rad/s. Hover release requires vertical intent, zero wing authority, 80 qualifying readbacks on each supporting lane and a check of the current allocation. See [rotor handover](Transition.md). |
| `fallback` | The host mission hands authority to the existing abort, retained collective or jam synchronization logic. The standalone nominal pilot does not authorize this mode. |

**Lift and bank.** Capacity ratio is `0.5 ρ u² S CLlimit cos(bank) / (m g)`. Here `u` is axial airspeed, `S = 14 m²` and `CLlimit = 1.08`. Measured support is a separate input. Lateral authority reserves 8% of modeled lift capacity. Heading authority falls first as sideslip grows. This estimate does not describe separated flow, wake interference or actuator uncertainty.

**Course and energy.** [Line and orbit guidance](../engineering/control/track.cpp) uses signed cross-track error, speed-dependent lookahead and a bounded intercept. A positive radius turns clockwise. Curvature feed-forward fades far from the path. A wind triangle yields an airspeed target and crab angle. [Energy control](../engineering/control/energy.cpp) combines `g Δh` and `(Vsp² − V²)/2` in J/kg. Total energy rate requests propulsive acceleration. Weighted energy balance adjusts climb demand and then vertical acceleration. Low speed, large incidence, overspeed and sustained loss of power margin constrain those requests. The trim solver converts them to pitch, collective and tilt. These are independent implementations of selected ideas.

**Attitude and allocation.** The [quaternion outer loop](../engineering/control/attitude.cpp) aligns the body normal, then applies the heading twist. Large tilt errors reduce heading weight. The heading derivative is projected onto all three body axes. The rate PID feeds the bounded allocation. The [publication check](../runtime/src/publication11.cpp) verifies the signed effort residual, mode, tilt ceiling and local step box. A healthy station can change by at most 200 N and a free surface by 0.014 rad per frame in the managed nominal path. The allocator enforces the limits while solving. A competing degraded law can use different bounds.

**Route limits.** The planner allows 40–75 m/s requested ground speed, 2–80 m height and north/east coordinates within [−5,000, 10,000] m and ±5,000 m. It checks tangent length, `V²/R ≤ 1.25 m/s²` and analytic quintic climb limits. A signed final radius requests a loiter. Zero requests a braking leg and position hold. A brake request from an orbit uses the current tangent. A stop outside the local area is rejected. The route provides no terrain avoidance, landing flare, obstacle clearance, diversion or energy-to-destination guarantee. Geometric acceptance does not prove wind or propulsion feasibility.

## Use the same laws in the host mission

The full build includes a 138 s demonstration with an intentionally limited course sector. It supplies timed intentions to the same `f11_fly` interface. The waypoint driver above accepts full-circle headings and uses measured crossings. Use `--managed` to select measured handover. Without it the original reference controller remains available for the published comparisons.

```sh
b=../ot-full
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build "$b" --parallel 4
"$b/triplex_tilt" nominal --managed --turn 20 --wind-e 3 --wing-climb 6 --wing > "$b/wing.csv"
ctest --test-dir "$b" -R 'test_managed11|managed_conversion' --output-on-failure
```

Inspect `phase`, `mode`, `wing_votes`, `return_votes`, `blend`, `lateral_blend` and `heading_blend` separately. Vote fields are bit masks. `7` means lanes 0–2. The diagnostic flags are defined in [wing.h](../engineering/control/wing.h). A gate can be unsatisfied in hover without an active emergency. The short demonstration limits commanded heading to ±0.64 rad. All data remain synthetic.

## Source comparisons

- PX4 [tilt phases](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/modules/vtol_att_control/tiltrotor.cpp#L132-L174), [energy balance](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/lib/tecs/TECS.cpp#L333-L389), [total energy rate](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/lib/tecs/TECS.cpp#L590-L633), [directional guidance](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/lib/npfg/DirectionalGuidance.cpp#L47-L102) and [coordinated turn](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/modules/fw_att_control/FixedwingAttitudeControl.cpp#L278-L300).
- ArduPilot [transition and timeout](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/ArduPlane/quadplane.cpp#L1524-L1564), [control handoff](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/ArduPlane/quadplane.cpp#L1603-L1648), [energy weights](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/libraries/AP_TECS/AP_TECS.cpp#L996-L1035) and [L1 capture](https://github.com/ArduPilot/ardupilot/blob/85c7498257be9a4693d2fa4b276455f3f1ee13d5/libraries/AP_L1_Control/AP_L1_Control.cpp#L282-L341).
- PX4 [stops its fixed-wing energy loop during transition](https://github.com/PX4/PX4-Autopilot/blob/35836139b395a32ffcb0cd4aba897fa8743d8255/src/modules/fw_lateral_longitudinal_control/FwLateralLongitudinalControl.cpp#L417-L454). Here partial energy authority during transfer is a project-specific choice. The upstream algorithms and their test evidence do not transfer to this model.
