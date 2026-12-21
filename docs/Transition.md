# Tilt conversion and fixed-wing control

See the [v0.14 flight envelope and motor loss comparison](Envelope.md). The single-fault table below uses the original cruise input with the new trim preference off.
[简体中文](Transition.zh-CN.md) · [Build the flight libraries](Flight-Control.md) · [Single-frame example](../engineering/control/client/executive.cpp)

**Start with the question that led you here.** All thresholds on this page are research assumptions for one six-tilt configuration. These calculations provide no flight clearance, guaranteed exit, fault independence or certified performance. Rebuild the library and caller together after updating. The public wing, selection and output structures have changed size.

| Question | Read first | What to inspect |
|---|---|---|
| Does a planned turn fit the wind and speed limits? | [CruiseReview.cpp](../engineering/control/CruiseReview.cpp) | `restricted_legs`, `min_ground_mps`, `max_ground_mps` |
| Why was a pilot selection refused? | [FixedWingModes.cpp](../engineering/control/FixedWingModes.cpp) | `selected_axes`, `rejoining_axes`, `selection_flags` |
| Can the nacelles tilt farther forward? | [RotorSupport.cpp](../engineering/control/RotorSupport.cpp) | `combined_support_fraction`, `tilt_ceiling_rad` |
| Will the estimated flow angles remain inside the local envelope? | [FlowProtection.cpp](../engineering/control/FlowProtection.cpp) | `flow.limiting`, `flow.history.held`, `flow.bank_fraction` |
| Why is wing acquisition paused? | [conversion.cpp](../engineering/control/conversion.cpp) | `mode`, `protection_flags`, `energy_weight` |
| How much lift is left for a turn? | [WingLoad.cpp](../engineering/control/WingLoad.cpp) | `forecast_lift_ratio`, `climb_limit_mps2`, `lateral_limit_mps2` |
| How does a turn change propulsion demand? | [energy.cpp](../engineering/control/energy.cpp) | `airspeed_feedforward_mps2`, `energy_rate_request_w_kg` |
| What does the controller actually command? | [tilt_law11.cpp](../runtime/src/tilt_law11.cpp) | `longitudinal` → `attitude` → `allocate` |

Read the selected lane's diagnostics in [FlightOutput](../engineering/control/FlightController.hpp) and `FlightOutput::wing`. They describe the accepted command and its estimates. A successful software publication cannot confirm actual motion.

## From staggered readback to a turn command

1. **Can conversion advance?** If A updates first and waits, B can complete the pair on the next tick and offer its entire command. Check `fresh_readback_mask` and `carried_readback_mask`. The [voting rules](Flight-Control.md) also apply with default gains.
2. **Which actuators produce the moments?** Set `plan.schedule_allocation = true` before starting. The default is off to preserve earlier examples. The [allocator](../runtime/src/tilt_alloc11.cpp) solves for six thrust values and four surface angles together. Wing support is measured and nacelle travel is scheduled upstream. The [surface preference](../runtime/src/Effectiveness.cpp) rises smoothly across 400–2000 Pa of dynamic pressure, 0.65–1.46 rad of minimum measured tilt and 35–85% wing support. The least established of longitudinal, roll and heading authority also limits it. A readback hold, return or flow limit removes the extra preference. Thrust, deflection, travel and residual limits stay unchanged. `surface_priority` describes solver preference and cannot be read as a fraction of delivered torque. The [two yaw directions](../engineering/control/test_moment_transfer.cpp) check for a larger tail split and smaller thrust spread at the same demand.
3. **What if tailwind builds in a turn?** After wing acquisition, the [wind response](../engineering/control/WindResponse.cpp) looks ahead 0.75 s and deducts losses already measured by the pitot trend. As the forecast lift ratio falls from 1.18 to 1.08, it raises the airspeed floor by up to 3 m/s. Measured overspeed takes precedence. Missing or unqualified timed wind adds no reserve. In the [55 m/s case](../engineering/control/test_wind_response.cpp), tailwind builds at 4 m/s² and `wing.wind_response.gust_reserve_mps` reaches 3. Total energy control asks for more propulsion, available lift limits the coordinated turn and climb demand does not increase. [Triplex review](../engineering/control/test_wind_release.cpp) rejects a modified reserve.

## One stopped motor or one jammed nacelle

The normal route still rejects these faults. The separate [RecoveryController](../engineering/control/RecoveryController.cpp) returns a research proposal with `OT_FALLBACK` and `OT_NO_AUTHORITY`. It has no route publication path. The caller independently qualifies sampling times and confirms the fault, then supplies the previous common command and first frame number. Each tick requires fresh readback from at least two lanes agreeing on the configuration and single fault. The controller captures initial altitude, ground speed and track. Fault changes and rejoining voters are excluded. Rejection preserves history. Never reuse an earlier output after rejection.

| [Fixed cruise input](../engineering/control/client/recovery.cpp), 2400 kg at 60 m/s | Result |
|---|---|
| Motor 1, 2, 4 or 5 stopped, counting from zero | Zero failed thrust, hold healthy nacelles and redistribute thrust and surface travel |
| Outer motor 0 or 3 stopped | Reject the proposal because the single-tick yaw residual exceeds 50 N·m |
| Any one nacelle stuck 0.02 rad from horizontal | Hold its measured angle and move the others toward it by at most 0.0015 rad per 5 ms |

Each voter reconstructs force and moment residuals from the winning command and updates its own PID integral. Dynamic pressure and bank cap wing support. Rotor support uses the less favorable vertical force over measured and commanded travel. Combined support below 95% of weight blocks acceptance. The [test](../engineering/control/test_single_fault.cpp) checks 16 successive ticks for feasible cases using the last command as the next readback. This omits actuator delay. Sustained stability, diversion and full-envelope fault control remain unverified.

## Why pause braking when measured support equals weight?

Open case 5 in the [fixed-input examples](../engineering/control/client/transition.cpp). The wing reports 95% of weight and the rotors report 5%. The example deliberately pairs this lift reading with a low axial airspeed of 28 m/s to test how much wing support the controller trusts.

The [rotor handover guard](../engineering/control/Reload.cpp) looks 1.5 s ahead at 1.2 m/s² deceleration. The resulting axial speed is 26.2 m/s. It credits the smaller of measured wing support and the model limit at that speed, density and bank. To retain 94% combined support, the rotors would need to carry 69.0% of weight. The measured 5% sets `OT_RELOAD_PROJECTED`. In this distance-based example braking eases from 1.200 to 1.198 m/s². At 35 m/s along the leg the estimated motion takes 562.92 m, with only 400 m left. The shortage counter increments once. Easing braking consumes room and cannot guarantee a stop before the endpoint.

```mermaid
flowchart LR
  S["Six measured thrusts and angles"] --> M["Vertical projection"]
  A["Wing lift and axial speed"] --> P["Lift after slowing"]
  M --> G{"Rotor share sufficient?"}
  P --> G
  G -->|no| J["Ease braking at the jerk limit"]
  G -->|yes| B["Continue braking"]
  B --> V{"Speed and attitude settled?"}
  J --> R["Check remaining distance"]
  B --> R
  V -->|yes| Q["80 readbacks per lane"]
  Q --> C["Check current allocation and vote"]
  R --> D["Block planned descent if restricted"]
```

### Enable measured departure, distance-based arrival and corridor protection

```cpp
#include "FlightController.hpp"
#include "Departure.hpp"
#include "FinalApproach.hpp"
#include "CorridorProtection.hpp"
#include "VectorSupport.hpp"
using namespace opentriplex;
FlightPlan plan{.count = 2, .cruise_ground_speed_mps = 60.,
                .approach = example_approach, .launch = example_launch,
                .corridor = example_corridor,
                .min_projected_support = example_projected_support};
plan.waypoints[0].height_m = 12.;
plan.waypoints[1] = {.north_m = 4500., .height_m = 12.};
```

- [Departure.cpp](../engineering/control/Departure.cpp) aims to keep the forward speed reference within 4 m/s of measured progress in this example. Acceleration and jerk limits can temporarily leave a larger lead if measured speed drops abruptly. Height loss, sink, insufficient support or nacelle lag can pause forward tilt. Recovery requires 40 qualifying readbacks. Insufficient straight distance or a severe excursion aborts departure. To wait for an explicit release at the first waypoint, also set `plan.rotor.departure = HoverDeparture{.initial_height_m = 12.}`.
- Entering departure from position hold 0.8 m ahead of the first waypoint starts with a −0.20 m/s² correction. `OT_LAUNCH_CAPTURE` takes it to −0.197 on the next frame and releases it to zero before increasing the forward speed reference. An explicit return or severe protection can interrupt capture. The bound applies to reference shaping. Vehicle jerk depends on the physical response.
- [VerticalPath.cpp](../engineering/control/VerticalPath.cpp) defines a quintic height curve over along-track distance `s`. A [speed change](../engineering/control/PathRetiming.cpp) checks the entire leg and updates climb and vertical acceleration as `h′v` and `h″v² + h′a`. Inspect `vertical_path.max_speed_mps`. An active altitude or vertical speed selection takes over vertical guidance from this curve.
- [EnergyProtection.cpp](../engineering/control/EnergyProtection.cpp) lowers the positive climb ceiling after 30 frames of constrained thrust, low airspeed, a power deficit and sustained kinetic energy loss. It preserves the propulsion demand and suppresses integration in the limited direction. Relaxation starts after 100 recovery frames. Check `wing.energy_guard`.
- [CorridorProtection.cpp](../engineering/control/CorridorProtection.cpp) checks both edges of the original line or arc during heading selection. [Protection voting](../engineering/control/ProtectionVote.cpp) requires a complete candidate to satisfy the climb ceilings, lateral boundaries and turn-speed intervals of its supporters. No compatible solution or two conflicting groups both prevent release.

### Returning, stopping and descending have separate gates

1. A healthy planned return can hand back wing authority gradually according to measured vertical rotor force and credible wing lift. A protective exit cannot reacquire wing authority. Forward tilt is inhibited in `reload`, `decelerate` and the final release frame. A maximum measured angle more than 0.12 rad ahead of the previous command or a station spread over 0.045 rad signals return lag.
2. Read `approach` for a distance-based arrival and `tangent` for a timed stop or early return. [Tangent braking](../engineering/control/TangentBrake.cpp) retains the original stop, eases acceleration at bounded jerk during a pause and resumes from the last published reference. Persistent lack of room restricts descent. A diverted stop carries `diverted` and cannot authorize descent at the planned site.
3. Position hold requires measured horizontal speed at most 1.25 m/s, zero reference speed and a completed acceleration ramp. Rotor release also needs vertical intent, maximum measured tilt below 0.05 rad, absolute climb at most 0.5 m/s, adequate measured support and zero wing authority. Each supporting lane must collect 80 qualifying observations independently. Held samples earn no credit. An excessive allocation residual vetoes handover and resets the count.
4. Three lanes vote on entire commands. With a single compatible pair, a ready lane can wait one frame. For alternating 100 Hz feedback buses it may retain the just-qualified observation while still within limits. Its peer must complete its own dwell on this frame. Two held samples cannot release. See the [fixed-input counterexamples](../engineering/control/test_reload.cpp). Actual descent still requires position, range and command checks in the separate vertical procedure.

## How far can six independently moving nacelles tilt?

Step 3 in the [single-frame example](../engineering/control/client/vector.cpp) gives each motor 1,000 N. Three point up and three point forward, so the initial upward force is 3,000 N. At the proposed common angle, all six would deliver 4,200 N upward. If the three vertical motors move first, the total falls to 2,100 N. For a requirement of 2,700 N, the [tilt solver](../engineering/control/TiltReach.cpp) reduces the common target from 0.7954 to 0.4510 rad. The large changes here illustrate geometry alone. The actual controller also bounds movement each frame.

1. A zero `min_projected_support` keeps the original collective law. Values from 0.90 to 1.00 enable a minimum fraction of weight in nominal operation. The fallback law stays separate. [PropulsionAxes.cpp](../engineering/control/PropulsionAxes.cpp) resolves along-track, rightward and upward force from attitude, ground-track tangent and each measured angle. A downward contribution keeps its sign.
2. [VectorCollective.cpp](../engineering/control/VectorCollective.cpp) fits the two force demands and corrects the estimate using the last command, the 200 N per-station step and any power ceilings. [DirectionalAuthority.cpp](../engineering/control/DirectionalAuthority.cpp) bounds the total and supplies a preferred split. The allocator then solves for collective and three moments using all six motors and four surfaces.
3. [VectorSupport.cpp](../engineering/control/VectorSupport.cpp) adds each motor’s lowest upward force between its measured and proposed angles. `OT_VECTOR_HELD` means forward travel was reduced. `OT_VECTOR_SHORT` means support remains short. For a deficit at the measured angles, `OT_VECTOR_SPLIT` means the same total admits enough lift in a different split. `OT_VECTOR_TOTAL` means even the single-axis upper bound is too low. Separate force extrema do not establish simultaneous moment and lift authority.
4. The [handover test](../engineering/control/test_vector_transfer.cpp) covers sample 60. The controller may retry once for a support deficit or tilt restriction. A tilt cap interrupts acquisition. A persistent support deficit counts toward return. The optional moment check can request one further, stricter retry. All trials start at the same committed state. Integrals, route and readback history advance only once.
5. In the [two-lane return test](../engineering/control/test_vector_release.cpp), measured support straddles the floor. Both lanes must already be returning or holding position and height in rotor mode, with no new handover, compatible protections and a whole command that respects both lanes. The lower reading and its warning stay with the selected command. This exception cannot start forward conversion or authorize descent. Review also checks projected forces, ceilings and supporter eligibility.

The bound assumes frozen attitude and allocated thrust while each nacelle stays between its endpoints. Motor response, tilt overshoot, rotor–wing interference and actual load transfer still need independent evidence.

## Is there steering authority after meeting the lift target?

The [example](../engineering/control/client/moments.cpp) sets `plan.min_projected_support = .95` and `plan.moment_floor = {100., 100., 60.}`. Each roll, pitch and yaw floor applies in both directions, in N·m. All zero disables this option. Enabling it requires the vector support model and three values between 0.01 and 100,000. These are input checks. The example thresholds have no aircraft identification data behind them.

- **Outbound.** If any margin is low, the [law](../runtime/src/tilt_law11.cpp) restarts from committed state, cancels acquisition and prevents further forward tilt or growth in energy, bank and heading authority. Twenty consecutive poor frames trigger return. The selected `moment_hold` records a deferral even if the retried command has enough margin.
- **Inbound.** Reverse tilt remains available. A shortfall cancels the rotor takeover count, including a provisional release on the 80th qualifying readback.
- **Voting.** The [moment check](../runtime/src/MomentVote.cpp) applies each complete proposal to the supporting lane's measured geometry. One lane cannot change the decision of a working pair. After an unsuccessful normal vote, only physically compatible proposals with matching tasks and other protections may coordinate a hold. Look for `F11_GATE_MOMENTS` in `crossing_rule`.

In `feedback.lane[i].moments`, bits 0, 1 and 2 of `negative_mask` and `positive_mask` mark insufficient roll, pitch and yaw margin. If support is low or the optimum cannot be verified, both masks are 7. Check `status` to distinguish those cases from zero physical authority. See [moment optimization and integral feedback](Algorithms.md).

With `plan.moment_floor.coupled = 1`, check the [eight joint demands](../engineering/control/client/coupled.cpp) as well. `moments.box.short_corners` identifies the combinations that fall short and `minimum_scale` is the common factor available to all of them. A joint shortfall can occur with both individual masks clear. `F11_MOMENT_BOX_UNVERIFIED` means that single-axis calculations succeeded but the joint solution failed verification. It grants no combined margin.

## Wing-borne climb limits

In [climb.cpp](../engineering/control/client/climb.cpp) a 2,400 kg aircraft at 60 m/s TAS reserves 7.2 kW for a planned speed increase of 0.05 m/s². The fixed input uses a previous command of 740 N per motor.

| Per-motor ceiling | Maximum excess mechanical power | Estimated ground climb bound | Limited 1 m/s request |
|---|---:|---:|---:|
| 940 N | 67.9 kW | 2.581 m/s | 1.000 m/s |
| 800 N | 18.0 kW | 0.458 m/s | 0.458 m/s |
| 730 N | −7.0 kW | −0.604 m/s | 0.000 m/s |

1. [AirPathPower.cpp](../engineering/control/AirPathPower.cpp) subtracts three-dimensional wind from ground velocity for the air-path direction. It projects each measured nacelle at the current attitude and solves the limits under one-frame motor travel and minimum support. Axial speed sets dynamic pressure. Propulsive force along the air path times TAS gives mechanical power. The electrical system separately enforces battery-side power.
2. [PowerEnvelope.cpp](../engineering/control/PowerEnvelope.cpp) assumes a shallow flight path and wing support of the weight at the measured bank. It estimates drag, subtracts the kinetic power request from excess power, divides by weight and subtracts down-positive NED wind. The upper bound makes no torque reservation. Allocation and verification still apply.
3. With the six-axis projection enabled and at least 90% longitudinal authority in wing mode, [ClimbPower.cpp](../engineering/control/ClimbPower.cpp) limits positive climb. Low lift, an unusable air vector or infeasible rotor support leave no new climb allowance. A predicted level-flight power deficit appears in the report. The model cannot command a descent. Measured or latched overspeed has separate recovery logic. A clipped airspeed target alone cannot bypass the power limit.
4. [Energy control](../engineering/control/energy.cpp) applies this limit before the measured energy trend. At the ceiling it also restricts positive acceleration feed-forward and upward integral growth. The residual rotor contribution cannot reintroduce the withheld climb. [Each supporter](../runtime/src/ClimbReview.cpp) checks the same command using its own airspeed derivative and wind. Two proposals with the same current climb may differ in their next positive increment.

## Separating sideslip from a coordinated turn

[SlipDamper.cpp](../engineering/control/SlipDamper.cpp) uses air-relative sideslip and removes the contribution of pitching at a bank angle from the yaw gyro measurement. The normal buildup from zero to the planned turn rate receives no extra feed-forward. Filtered sideslip, excess body yaw rate and a slow trim integral correct the wing heading rate before heading handover.

The research limits are ±0.025 rad/s for the correction and normally 0.0005 rad/s movement per frame. The combined heading rate remains within ±0.11 rad/s. Low dynamic pressure, a frame gap, fixed heading or an overriding protection withdraws the correction. A repeated readback earns no new integral credit. A yaw shortfall above 50 N·m on the last issued command blocks only growth in the saturated direction. Direct `ot_wing_step` callers provide the lane’s own gyros and set `gyro_valid`. See the [sign and boundary checks](../engineering/control/test_slip_damper.cpp).

## Check a plan without running a trajectory

`review_cruise` checks every compiled leg at the requested cruise speed. It assumes uniform wind, constant density and a lower bound on axial speed divided by horizontal airspeed. Call it directly, or set `ExecutiveConfig::cruise` before `start` to require a passing review. Without that option the supervisor reports `NotRequested`. Dynamic protections still run.

```cpp
using namespace opentriplex;
FlightPlan route{.count = 2, .cruise_ground_speed_mps = 60.,
                 .final_orbit_radius_m = 3000., .entry = Entry::Cruise};
route.waypoints[0] = {.east_m = -3000., .height_m = 12.};
route.waypoints[1] = {.north_m = 4200., .east_m = -3000., .height_m = 12.};
const Aircraft aircraft{.mass_kg = 2400.};
const CruiseConditions air{.wind_mps = {.north = -7.},
                           .density_kg_m3 = 1.225, .axial_fraction = 1.};
const CruiseReview review = review_cruise(aircraft, route, air);
```

The [fixed example](../engineering/control/test_cruise_review.cpp) isolates aerodynamic review from the estimator's map check. The straight leg passes. The circle fails because the downwind edge needs more lift than the model permits with its margin. The minimum speed for lift exceeds the speed allowed by the turn radius. `restricted_legs == 2` identifies bit 1. This circle also crosses the computer's ±5 km map boundary. A controller with externally supplied estimates has a larger north range. Passing one check never waives another.

For each arc, the code checks both endpoints and the interior extrema of along-wind and drift demand. It considers the complete circumference only for a final orbit. The interval also accounts for the plan's quintic climb profile and the 77 m/s airspeed target ceiling. It is valid only for the compiled geometry. A speed change moves the acceleration and braking points, so compile and check the revised plan again. The check excludes energy reserves, terrain, obstacle clearance and rotor-borne segments.

## How wind changes a cruise reference

Use [wind_client](../engineering/control/client/wind.cpp) to inspect a single decision. With a plan of 60 m/s, a permitted excursion of ±6 m/s and a headwind of 20 m/s, a 77 m/s TAS ceiling gives a feasible ground interval of 54–57 m/s. The goal is 57. After one 5 ms update the reference is 59.9999925 m/s and acceleration is −0.003 m/s². The existing energy and measured-speed protections remain active while the reference moves.

- [WindTriangle.cpp](../engineering/control/WindTriangle.cpp) projects wind onto the requested ground direction. Horizontal air velocity is `(ground − along, −cross)`. Upward air velocity is `climb + wind_down`. Solve the intersection of forward flow ≥5 m/s, drift ≤0.34 rad, TAS and authorized ground-speed bounds. Wind points toward its destination. The solver reports the closest feasible speed or an empty interval.
- Set `FlightPlan::wind_speed_margin_mps` in the range (0, 12] to authorize automatic speed adjustment on level legs in established wing flight. The default is zero. Each lane uses its own lift floor. [WindDirector.cpp](../engineering/control/WindDirector.cpp) handles ordinary straights and terminal orbits. The orbit adds `V²/R ≤ 1.25 m/s²`. On a straight the director reserves at least 16 seconds at the maximum authorized speed to rejoin before a gate. A finite turn takes over in its preview window as described below. The reference allows 1.2 m/s² acceleration and 0.6 m/s³ jerk.
- Compare `FlightOutput::wind.goal_mps` with `target_ground_speed_mps`. A goal only applies with a valid interval. If the authorized interval is empty, `OT_WIND_BLOCKED` raises `OT_WIND_LIMIT`. Persistent adverse observations in wing flight feed the same 20-sample return decision. An intermediate speed or course can still violate a limit, so a feasible goal alone never clears protection. See [geometry](../engineering/control/test_wind_triangle.cpp), [handoff](../engineering/control/test_wind_director.cpp) and [triplex](../engineering/control/test_pilot.cpp) checks.


## Why a growing tailwind can delay takeover at sufficient airspeed

The [fixed-input example](../engineering/control/client/changing_wind.cpp) keeps the pitot reading at 55 m/s. With the tailwind growing by 4 m/s each second, holding ground velocity and attitude would leave 52 m/s of axial airspeed after 0.75 s. The lift ratio falls from 1.190 to 1.064, below the research threshold of 1.08. The controller sets `OT_LIFT_FORECAST`, resets the takeover count and limits further tilt and wing authority.

| Field | How the controller uses it |
|---|---|
| `AirData::wind_time_us` | Supply the actual wind acquisition time. The sensor API accepts `external_wind_mps` and `external_wind_time_us`. Without an independent time, steady-wind control continues. Propagating the IMU alone adds no wind observations. |
| `wing.wind_response.trend` | The [robust fit](../engineering/control/WindTrend.cpp) keeps up to nine points at least 50 ms apart. A median slope needs five points spanning at least 300 ms. A sample older than 100 ms, a fit residual above 0.20 m/s or a 3D wind derivative above 4 m/s² withdraws the trend. Repeated samples add no evidence. |
| `forecast_rate_mps2` | The [lift forecast](../engineering/control/WingLoad.cpp) takes the minimum of zero, projected filtered airspeed rate and wind-induced axial rate. This counts an overlapping loss once and grants no credit for future pressure. |
| `correction_rad_s` | [Heading kinematics](../engineering/control/WindKinematics.cpp) subtract the wind derivative from ground acceleration before finding the air vector’s rotation. The correction is bounded to ±0.015 rad/s and grows by at most 0.0003 rad/s per frame before slip damping. Heading selection, stale data or protection can withdraw it. |
| `feedback.lane[i].wind` | [Review](../runtime/src/WindVote.cpp) reconstructs each voter’s steering, climb and bank margins from its own sample and history. Both voters must support the issued steering correction. |

The estimate describes wind encountered along the observed trajectory. It cannot detect shear ahead of the aircraft. A shared source can bias all three lanes. The numerical limits are research assumptions.

## Choosing the speed for a fly-by

[turn_client](../engineering/control/client/turn.cpp) turns 90° right from north to east at a radius of 3,600 m. The planned ground speed is 60 m/s with ±8 m/s authority. Build the libraries and client to inspect each value below.

| Value | Implementation | Check this example |
|---|---|---|
| `turn.goal_mps` | [TurnWind.cpp](../engineering/control/TurnWind.cpp) | Wind blowing west at 20 m/s becomes a direct headwind at the exit. The 77 m/s TAS ceiling caps ground speed at 57. With north and east wind components of −14 m/s each, both endpoints allow 60 but the cap at 45° is 57.201. |
| `turn.reference_motion_m` | [SpeedChange.cpp](../engineering/control/SpeedChange.cpp) | Reducing speed from 60 to 57 takes a 2 s ramp, a 0.5 s plateau and a 2 s release. The integrated distance is 263.25 m. A positive initial acceleration needs room to unwind first. |
| `turn.required_m` | [TurnSchedule.cpp](../engineering/control/TurnSchedule.cpp) | Take the larger demand from the issued reference and the measured along-track speed. With 0.5 s response, four controller periods and 90 m roll-in, reserve `60 × (4.5 + 0.5 + 0.020) + 90 = 391.20 m`. |
| `turn.speed_mps` | [TurnDirector.cpp](../engineering/control/TurnDirector.cpp) | The tangent is 650 m away. The first reference is 59.9999925 m/s. A selected speed or altitude still rejoining at the tangent retains the prior speed, acceleration and climb history. Lateral guidance returns to the route with bank and yaw slew limits. |

Turns linked by short straights share one ground-speed interval. With a 50 m gap between opposite turns, the first arc contributes to bank preview until 40 m into the second. Overlapping curvature gradients use twice the single-arc bound. See the [linked turns](../engineering/control/test_turn_schedule.cpp). After roll-out, the route must have enough room to recover planned speed before using any final braking distance.

Read `FlightOutput::turn` when `turn.flags` is nonzero. An empty interval, insufficient entry or exit distance, or a release outside authorized speeds raises `OT_WIND_LIMIT`. Temporary loss of speed authority releases the previous acceleration at bounded jerk. Wing and allocation protections still apply. The example assumes uniform wind along the arc. The speed profile, response and bank rates have no aircraft calibration.

### Where the lateral margin goes

Consider a 40 m half-width, a 30 m right offset, 60 m/s along track and 4 m/s drift to the right. At 0.5 s response and 1 m/s² authority, delay and braking alone consume the last 10 m. [RollBudget.cpp](../engineering/control/RollBudget.cpp) also accounts for measured bank, air-vector projection and bank reversal. Starting level at an assumed roll rate of 0.30 rad/s needs 0.339 s to establish left bank. The resulting margin is **−1.373 m**. The [two-edge checks](../engineering/control/test_roll_budget.cpp) compare initial left and right bank. This local estimate freezes curvature, along-track speed and air direction.

## Read one handover decision

1. **Measure vertical support.** Project all six measured thrust vectors onto local up. Add the independently supplied wing fraction. The [rotor checks](../engineering/control/test_rotor_support.cpp) vary pitch, bank, individual tilt lag and the previous thrust command.
2. **Bound forward tilt.** Each healthy station can request up to `min(7000, previous + 200)` N on the next tick. For a common angle, solve for the largest tilt that could support the remaining weight at this upper thrust bound. A nose-up attitude can contribute some vertical force even at full tilt. The actual force is also subject to electrical, rate and moment constraints. When the current angle already exceeds the ceiling, return toward it at the allowed rate.
3. **Watch for a shortfall.** `OT_ROTOR_SHORTFALL` indicates that no common angle at this bound provides level support, or combined support is below 90% of weight while climb falls more than 0.5 m/s below its command. During outbound acceleration or transfer it holds forward tilt. Twenty consecutive such samples request reload. Established wing flight has additional immediate and persistent exit conditions. In `reload` the command cannot move farther forward.
4. **Check the airspeed trend.** A filtered negative airspeed slope is projected 0.75 s ahead, with incidence and sideslip held constant. A positive trend earns no lift credit. `OT_LIFT_FORECAST` identifies a predicted crossing below 1.08 when current reserve still meets that limit. A frame gap resets the derivative. The extrapolation cannot predict a gust.
5. **Share the lift.** Divide forecast maximum wing lift by mass and by 1.08 to obtain `A` in m/s². At the measured bank angle `φ`, the positive climb-acceleration limit is `clamp(A cos φ − g, 0, 2)`. Reserve `Z = g + max(0, a_up)`. The remaining lateral acceleration is bounded by `sqrt(max(0, A² − Z²))` and the guidance limit. A descent does not create extra turning credit. Recompute coordinated yaw rate after limiting the turn. See the [analytic checks](../engineering/control/test_wing_load.cpp).

## Why a transfer can pause before the current angle reaches its limit

[FlowProtection.cpp](../engineering/control/FlowProtection.cpp) reads angle of attack `α` and sideslip `β` from the velocity relative to wind, expressed in body axes. The estimate becomes active at an axial airspeed of 25 m/s. Each lane limits the input slope to ±0.50 rad/s and applies a first-order filter with a 75 ms time constant. It compares the current angles with a 0.25 s extrapolation and uses the worse endpoint in each direction. A frame gap drops derivative history and recovery credit.

| Quantity in radians | Start reducing authority | Stop forward transfer | Recovery region |
|---|---:|---:|---:|
| Maximum `α` | 0.185 | ≥ 0.218 | ≤ 0.175 |
| Minimum `α` | −0.090 | ≤ −0.120 | ≥ −0.080 |
| Maximum absolute `β` | 0.145 | ≥ 0.220 | ≤ 0.130 |

At `α = 0.210` rad with a filtered increase of 0.04 rad/s, the upper estimate is `0.220` rad. Read `output.wing.flow.limiting` for current excursions and `history.held` for the latch. In the caution region, `bank_fraction` scales the lateral budget above. High incidence also scales positive climb authority by `climb_fraction`. High and low angles move the pitch ceiling and floor in opposite directions. The pitch slew limit still applies. The rotor portion of control does not use the wing lift budget.

A held limit pauses further forward tilt and wing acquisition until all three quantities stay in their recovery regions for 50 consecutive frames. A current excursion contributes to the 20-frame return counter in wing flight, and during outbound transfer above 0.50 rad minimum tilt and 28% measured wing support. Below 25 m/s the flow estimator resets and separate low-speed and lift checks apply. The [fixed samples](../engineering/control/test_flow_protection.cpp) and [three-lane vote](../engineering/control/test_pilot.cpp) exercise the logic. A common wind or attitude bias can still mislead every lane. These angles have no validated stall margin.

## Entering and leaving a fixed-wing turn

[TurnPreview.cpp](../engineering/control/TurnPreview.cpp) integrates signed curvature around the measured station. A raised cosine weights the nearby segments. Straight legs contribute zero and short arcs only their share of the window. After the first entry the terminal orbit continues across laps. Braking and selected moving tangents cancel the preview. No future aircraft state is calculated.

The half-width `h` is 1.5 seconds times planned speed. At 60 m/s with a 3,000 m turn radius, `h = 90 m`. An isolated entry requests 0.6 m/s² at tangency and 1.2 m/s² from 90 m inside the arc. In `FlightOutput::wing`, `path_curvature_per_m` describes the measured leg. `turn_curvature_per_m` supplies load, wind and turn feed-forward. Geometric gate logic is unchanged.

[WingLoad.cpp](../engineering/control/WingLoad.cpp) differentiates the planned bank angle at fixed vertical demand. Authority, path error and limits reduce or suppress `roll_feedforward_rad_s`. [Attitude control](../engineering/control/attitude.cpp) rotates the desired roll axis into the measured body frame. The [analytic examples](../engineering/control/test_turn_preview.cpp) check mirrored turns, short arcs and orbit wrap. Flight performance remains unverified.


## Where to start the return to hover

[FinalApproach.cpp](../engineering/control/FinalApproach.cpp) uses the **measured velocity along the last straight** and the signed distance to its endpoint. Opt in before compiling a plan. An all-zero configuration retains the clock-based profile. A terminal orbit has no planned stop.

```cpp
#include "FlightController.hpp"
#include "FinalApproach.hpp"
using namespace opentriplex;
FlightPlan route{.count = 2, .cruise_ground_speed_mps = 60.,
                 .entry = Entry::Cruise, .approach = example_approach};
route.waypoints[0].height_m = 12.;
route.waypoints[1] = {.north_m = 4200., .height_m = 12.};
```

At 60 m/s the example ramps braking to 1.2 m/s² in 3 s, holds it for 47 s and releases it in 3 s. [StoppingDistance.cpp](../engineering/control/StoppingDistance.cpp) integrates these segments analytically, using a triangle for shorter stops. Motion takes 1,590 m. A 0.5 s response allowance adds 30 m and hover capture adds 1 m. **The example triggers 1,621 m before the endpoint**. The plan reserves more room by checking 64 m/s. All values are research assumptions. They cannot establish the braking capability of a vehicle.

1. Read `output.approach.gate_m` for the trigger and `margin_m` for remaining distance less the estimated stopping demand including response. The filter only credits observed slowing, capped by commanded and releasable braking. Any interval other than 5 ms clears that credit.
2. A bounded search of at most 18 bisections adjusts the next braking value. The speed reference never increases. It must reach zero and measured horizontal speed must fall to 1.25 m/s or less before entering `OT_HOLD`. The hover loop gets its own acceleration step on the next frame.
3. Two mutually compatible lanes split across the entry gate take the earlier decision. Hover waits for both. Three lanes use the majority. Each retains its own velocity and control history. An interrupted selection stops on the last accepted tangent and sets `diverted`.
4. Entry too late for the motion distance, excessive entry speed, crossing the endpoint too fast or passing it by more than 3 m latches `OT_APPROACH_RESTRICTED`. This blocks a planned descent. An active descent uses the escape procedure if capture is lost. A separate early return uses `ot_brake`. See the [reference](../engineering/control/test_final_approach.cpp), [vote](../engineering/control/test_pilot.cpp) and [vertical procedure](../engineering/control/test_rotor_director.cpp) checks.


Using the response allowance sets `OT_APPROACH_RESERVE_USED`. If even `motion_m` excluding response exceeds the available distance, the restriction latches immediately on entry or after 20 consecutive samples in progress. Small errors near a captured stop belong to the hover loop. Repeated sensor data, common estimate errors and actual braking performance still need separate evaluation.

## Why heading changes when accelerating in a crosswind

The [yaw reference](../engineering/control/YawReference.cpp) blends rotor crab and wing heading corrections. Let `u` be the air velocity along the ground track and `w` be wind toward the right. With steady horizontal wind the heading rate is `(u·a_lateral + w·a_forward) / (u² + w²)`. At 60 m/s ground speed, 15 m/s wind to the right and 1.2 m/s² forward acceleration, even a straight track requires about +0.00471 rad/s. Low speeds reduce confidence and the denominator has a floor of 225 m²/s².

During handover, the rate includes the offset difference times the rate of change of the blend. Consecutive publications follow the shortest permitted arc from the last winning yaw, up to 0.00055 rad per frame. The first frame initializes directly. Missing frames contribute no derivative. Tightening an explicit heading sector takes priority over slew. Inspect `wing.yaw_rate_rad_s` and the [fixed-input checks](../engineering/control/test_yaw_reference.cpp).

## Why speed can change in a turn

With constant wind, the rate of change of kinetic energy per unit mass equals the dot product of air velocity and commanded acceleration. The terms below are in W/kg. `W_down` is positive down, while `climb` and `a_up` are positive up. `a_turn` comes from signed planned curvature. A brief path correction does not enter as a sustained turn.

```text
d(V_air² / 2) / dt = (V_ground - W_along) * a_along
                    - W_cross * a_turn
                    + (climb + W_down) * a_up
```

The [selection logic](../engineering/control/test_modes.cpp) checks the requested destination and the intermediate course and speed reachable this frame. If the speed is outside the allowed range, inspect `OT_SELECTION_LOW_AIRSPEED` or `OT_SELECTION_HIGH_AIRSPEED`. An invalid combination releases all selected axes and returns from the last accepted references. The [publication check](../runtime/src/publication11.cpp) rechecks the lift allocation, tilt and movement bounds. This check shares assumptions and code with the controller. A common modelling error may pass both.

**How much speed margin does it take to unwind acceleration?** At 60 m/s ground speed and 5.8 m/s tailwind, level-flight TAS is 54.2 m/s. At −0.6 m/s² acceleration and a 0.6 m/s³ jerk limit, even the fastest release takes one second. The reference loses another 0.3 m/s, reaching 53.9 m/s TAS. With a floor of 54 m/s, even a request to accelerate triggers `OT_SELECTION_RELEASE_LIMIT` and the low-airspeed flag. The [director](../engineering/control/FixedWingModes.cpp) cancels the combined selection and unwinds the deceleration at bounded jerk. The warning cannot prevent an already unavoidable excursion.

Check `Vg + a × |a| / (2J)` before and after the reference step. Hold wind and course fixed and recompute climb from the local slope on a vertical profile. This is a local reference estimate. On voter changes, each lane uses the issued reference while keeping its own corridor and gate locks. The [output review](../engineering/control/FlightController.cpp) checks single-tick speed and acceleration changes against the previous winner. The [voter fixture](../engineering/control/test_pilot.cpp) covers opposite wind estimates.
