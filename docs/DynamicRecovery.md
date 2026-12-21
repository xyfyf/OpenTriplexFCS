# v0.15 dynamic fault recovery

[简体中文](DynamicRecovery.zh-CN.md) · [Home](../README.md) · [Previous single-tick check](Envelope.md)

**How much pitch moment is missing on the first tick? Can the tail stop in time once it catches up?** When motor 0 loses all thrust abruptly, anticipating tail travel reduces the opposite-sign pitch error peak from 183.21 to 5.22 N·m. The first tick still misses the request by 1,225.43 N·m. Software can shape subsequent motion within the physical travel limits.

This is an isolated software experiment. The normal route controller still uses six tilting rotors and rejects fault inputs. The experiment cannot publish actuator commands. Geometry, thrust limits and lag constants are research assumptions. They do not represent a manufacturer's aircraft or airworthiness limits.

## Two examples

The [cruise example](../engineering/control/client/envelope.cpp) reuses the v0.14 inputs of 2,400 kg, 60 m/s, zero wind, horizontal nacelles, 98% wing support and a 20/37/43% thrust preference per side. For 301 healthy frames the previous command becomes the next readback. Each trial then zeros one motor reading and captures the original fallback demand from each lane, including rejected demands. Only with horizontal nacelles can this example map collective directly to forward thrust with zero upward thrust. The next 120 frames hold airframe state and demand fixed while the actuators move.

| Pitch | Surface time constant | Previous single-tick passes | Last transient tick across six loss positions |
|---|---:|---:|---:|
| 0.130 rad | 50 ms | 0/6 | 16–18 |
| 0.130 rad | 100 ms | 0/6 | 19–23 |
| 0.134 rad | 50 ms | 6/6 | 9–13 |
| 0.134 rad | 100 ms | 6/6 | 10–11 |

The table uses anticipatory braking. Ticks start at 1 and last 5 ms each. With `transient_through=18`, tick 18 is still transient and every tick from 19 through the end of the observation is `Settled`. The original single-tick check assumed immediate command tracking. These columns measure different properties.

At 0.130 rad the healthy sequence ends with both tails near 0.18157 rad. For motor 0 and a 50 ms surface lag, the one-step strategy records its last transient at tick 24. Braking moves it to tick 18 with identical demands and bounds. The additional allocation pass removes at most about 0.68 N·m of pitch error on any tick in this case. Most of the improvement comes from reversing the tail commands earlier.

The [lift and cruise example](../engineering/control/client/lift_cruise.cpp) starts in level hover with zero airspeed and no wing lift. Vertical stations 0–3 are front left, front right, rear left and rear right. Stations 4–5 point forward. After losing one lift rotor the others can supply at most 21,000 N, or 89.2% of the 23,536 N weight, even without moment constraints. The experiment continues to report `SupportShortfall`. Balancing moments can reduce usable lift further. This second configuration has allocation and rate control interfaces only. It has no dedicated plant, route or conversion law.

## Follow the code

1. [RateRecovery](../engineering/control/RateRecovery.cpp) takes three sets of numbered measurements, body rate targets and propulsive force requests. Each lane runs the existing rate PID and applies principal inertias and gyroscopic coupling. Call [DynamicRecovery](../engineering/control/DynamicRecovery.cpp) directly for five-axis demands.
2. At least two fresh lanes must identify the same fault. A healthy lead-in can transition to one motor loss, nacelle jam or surface lock. The fault latches. Fixed-axis configurations reject nacelle jams. Excluded voters cannot rejoin. The caller supplies fault detection.
3. The [actuator model](../engineering/control/ActuatorResponse.cpp) maps bounds on the previous trial command to reachable positions starting at measured feedback. Healthy command steps are limited to 200 N per motor and 0.014 rad per surface. Default motor, nacelle and surface time constants are 45, 180 and 50 ms. Tilt commands hold at entry and motion is limited to 0.45 rad/s. Surfaces are limited to 2.5 rad/s. The failed motor command goes to zero immediately while residual thrust decays exponentially.
4. The [effectiveness matrix](../engineering/control/ResponseModel.cpp) uses predicted axes, CG and dynamic pressure. The existing [bounded QR solver](../runtime/src/tilt_alloc11.cpp) separates forward thrust, upward thrust, roll, pitch and yaw. Propulsive forces are positive forward and up. Net moments include aerodynamic bias in forward-right-down body coordinates.
5. [Pitch relief](../engineering/control/PitchRelief.cpp) tries to preserve both forces and use roll and yaw margin when pitch error exceeds 150 N·m. The allowed absolute roll and yaw errors are the larger of their respective baseline magnitudes and 75 or 25 N·m. A failed refinement or recheck retains the baseline. With both tails free and in the linear response region the controller estimates common-mode stopping distance and brakes early while keeping the differential unchanged. Reported pitch reserve includes only common tail travel at fixed thrust and differential.
6. Invert the response and vote on whole commands. Each supporting lane predicts the selected command from its own measurements, reconstructs forces and moments using cross products and shaft reaction, and feeds signed predicted moment deficits to its integrators. The check shares geometry and some aerodynamic assumptions with the solver. Common model errors remain possible.

## Read the result

| Status | Meaning |
|---|---|
| `InvalidInput`, `NoPair`, `NoAgreement`, `Unverified` | No valid result. Clear output without advancing the experiment or integrators. |
| `SupportShortfall` | At least one lane cannot reach 95% steady support at frozen attitude, wing loading and held tilt, even ignoring moment constraints. |
| `Transient` | Conditions have yet to hold for the required interval. This can persist indefinitely. |
| `Settled` | The same voters passed both measured and predicted checks for three consecutive ticks. A fault onset or voter change resets the counter. |

The last three statuses advance the research trajectory. Each lane must stay within 150 N per force, 150 N·m each for roll and pitch and 50 N·m for yaw, with a support floor of 95%. Read reviews only for lanes in `voters`. Even `Settled` cannot establish attitude, height, structural or occupant safety through the transient.

## Reproduce

From the repository root, configure the library and client directories using the [installation guide](Flight-Control.md). In PowerShell replace `$b/client` with `$client`.

```sh
cmake --build "$b" --target test_actuator_response test_dynamic_recovery test_rate_recovery
ctest --test-dir "$b" -R 'test_(actuator_response|dynamic_recovery|rate_recovery)$' -V
cmake --build "$b/client" --target envelope_client lift_cruise_client
ctest --test-dir "$b/client" -R 'installed_(envelope|lift_cruise)$' -V
```

The separate [short closed-loop test](../engineering/control/test_rate_recovery.cpp) covers six 0.6 s runs on the six-tilt model. After two healthy frames one motor loses power with thrust still present. All lanes see identical simulated truth, zero target rates and 4,391 N forward demand. Eight RK4 substeps per frame in the existing six-degree-of-freedom plant generate the next readback independently of the predictor. All six runs ended with 99 consecutive settled frames and a peak absolute body rate component near 0.00723 rad/s. This check omits detection latency, independent sensor errors, cascading supply faults, full routes and landing.
