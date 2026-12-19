# Flight control library and wing-borne guidance
[简体中文](Flight-Control.zh-CN.md) · [Home](../README.md) · [Estimation and rate control](Algorithms.md)

**Start with the controller.** [A small C++20 client](../engineering/control/client/main.cpp) supplies three sets of estimates and a route. One successful call returns a complete command for six thrust values, six nacelle angles and four surface deflections. The library runs without a vehicle simulator or RTOS. All values and limits describe one synthetic six-tilt configuration. No flight approval or safe-exit claim follows.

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
"$b/client/computer_client"
```

```cmake
find_package(OpenTriplex CONFIG REQUIRED)
target_link_libraries(flight_client PRIVATE OpenTriplex::Flight)
target_link_libraries(computer_client PRIVATE OpenTriplex::Computer)
```

The target exports the `OT_RATE_PID=1` layout and links the math library. Keep all translation units on the same ABI. Do not serialize struct padding or mix historical and current headers. For Windows builds add the [Zig flags](../runtime/CMAKE.md) to both configure commands.

## One input frame

```mermaid
flowchart TD
    Fix[Waypoints and turn radii] --> Plan[Plan geometry and limits]
    Plan --> C[Three route cursors]
    I[Calibrated measurements] --> W[Six IMU epochs per lane]
    W --> N[Three independent ESKF states]
    N --> S[Three timestamped estimates]
    S --> G[Validity and sequence gates]
    G --> C
    C --> B[Segment crossing agreement]
    B --> M[Supervised fixed-wing selections]
    M --> T[Course guidance and wind triangle]
    T --> H[Measured lift transfer]
    H --> E[Energy and vertical acceleration]
    H --> L[Bank and heading authority]
    E --> Q[Trim and quaternion attitude]
    L --> Q
    Q --> R[Body rate PID and feed-forward]
    R --> A[Bounded thrust and surface allocation]
    A --> D[Independent effort reconstruction]
    D --> V[Vote on complete proposals]
    V --> O[One accepted publication]
    O -->|previous publication| A
    A -->|signed residual| R
```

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
| 3 · [Estimate](../engineering/navigation/eskf.cpp) | The default 24-error ESKF estimates horizontal wind. The 22-error build requires external wind. Provide density, wing support, actuator readback and vertical wind separately. Valid barometer, magnetic and GNSS updates expire after 100, 250 and 300 ms. |
| 4 · [Admit](../engineering/control/FlightController.cpp) | Release times stay within ±1 ms of the original 5 ms schedule. Navigation, air data and readback may be at most 5, 25 and 10 ms old. The next navigation timestamp must advance. Report masks use bits 0, 1 and 2. |
| 5 · [Commit](../engineering/navigation/FlightComputer.cpp) | `accepted()` authorizes exactly one command. On rejection, both the control and navigation snapshots stay unchanged. Diagnostics describe the attempted update. Discard the previous output. Bus I/O cannot be undone. Loss of a frame deadline or quorum requires a separate supervisor. |

After an IMU gap over 10 ms, an isolated lane needs independent realignment. After a route gap over 200 frames, the pilot can rebuild a shadow cursor from the leg, phase and clock of two agreeing peers. The returning measurements must agree with both peers. Protection latches, a return or disagreement block this restart. No peer filter or control integrator is copied. Normal voting probation still applies. The estimator admits positions within ±5 km on each axis, a smaller domain than the route-only north limit.

The [register-to-command check](../engineering/navigation/test_acquisition.cpp) uses fixed register bytes. [Navigation checks](../engineering/navigation/test_navigation_lane.cpp) compare the state and covariance of delayed and chronological measurements. [Computer checks](../engineering/navigation/test_computer.cpp) cover rejection, retry and an isolated IMU. None of these measure bus timing or establish a worst-case execution time.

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

## Flight phases and authority

The route describes the requested maneuver. Measured lift and control authority determine which law can act on each axis. The following limits describe the local research model.

| [Mode](../engineering/control/conversion.cpp) | Decision and output |
|---|---|
| `rotor` → `accelerate` | An outbound or cruise request starts acceleration. Tilt is initially restricted by dynamic pressure, measured lift fraction and the lag of the slowest station. |
| `transfer` | Minimum tilt above 0.45 rad, support above 0.28 and lift capacity ratio above 0.55. Partial energy authority is limited to 60% before acquisition. |
| `wing` | 60 consecutive samples meet the gate. Minimum tilt ≥1.46 rad, spread ≤0.045 rad, support 0.80–1.22 and capacity ratio ≥1.18. Incidence, slip, vertical speed, path, wind and sequence also gate entry. |
| `reload` → `decelerate` | Requested return, 45 s acquisition timeout, sustained loss of margin or a severe drop initiates unloading of the wing controller. At most 0.30 rad/s in reload. A new departure requires an explicit vertical request and 80 rotor-borne samples. |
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
