# v0.14 flight envelope and single motor loss

Continue with [v0.15 dynamic recovery](DynamicRecovery.md) for the time history after the single-tick check.

[简体中文](Envelope.zh-CN.md) · [Build and install](Flight-Control.md) · [Conversion and wing control](Transition.md)

If outer motor 0 stops, can the other five motors and four surfaces supply the requested thrust and moments on the next 5 ms tick? Both the pre-fault thrust split and the tail positions matter. This release compares two allocation strategies on identical inputs and adds an optional envelope check to the normal control path.

All numbers describe a six-tilt research model. The example has no manufacturer data, measured structural limits or airworthiness approval. Host software research only. Do not use for flight.

## Run the comparison

Follow the [installation steps](Flight-Control.md) to build the libraries and configure the client directory. Change the final target to `envelope_client`. No vehicle simulator is required.

```sh
cmake --build "$b/client" --target envelope_client
"$b/client/envelope_client"
```

On Windows PowerShell run `cmake --build $client --target envelope_client`, then `& "$client/envelope_client.exe"`.

The [example](../engineering/control/client/envelope.cpp) uses 2,400 kg, 60 m/s ground speed, zero wind, horizontal nacelles, 98% wing support and 740 N per motor initially. Each tick feeds the previous command back as measured actuator positions while holding attitude and velocity fixed. After 301 updates, the example copies the issued command and starts a fresh recovery controller for each of six separate motor losses. Counts show how many of those cases yield a proposal.

| Fixed input | Default split | Optional trim preference | Absolute yaw residual for motor 0 |
|---|---:|---:|---:|
| Pitch 0.130 rad, initial tail 0.11000 rad | 0/6 | 0/6 | 497.4 → 12.1 N·m |
| Pitch 0.134 rad, initial tail about 0.11573 rad | 4/6 | 6/6 | 528.1 → 1.9 N·m |

In the first case, fixed attitude cannot respond to control inputs. The tail moves to about 0.18157 rad. Even after the yaw error falls, the pitch residual reaches about 963.7 N·m against a 150 N·m limit. In the second case the tail is near 0.11876 rad. The worst collective residual is about 145.6 N, close to the 150 N limit. Neither case estimates the probability of success in flight.

`before` uses the initial inputs. `projected` holds the original surface angles and tests a hypothetical thrust distribution. `after` uses the controller's final thrusts and surface angles. Bits 0 through 5 indicate accepted motor loss cases. `0x36` covers motors 1, 2, 4 and 5. `0x3f` covers all six. Bits 0 through 3 of `limits` indicate excessive collective, roll, pitch and yaw residuals. For other refusals inspect `MotorLossSurvey::status`.

## Normal flight control

```cpp
plan.envelope = opentriplex::example_envelope;
// Consider plan.cruise_split = trim->split only after successful offline screening.
```

Both features default to off. With the example profile enabled, each lane needs body specific force in `navigation.specific_force_mps2` and the hottest winding temperature in `hottest_winding_c` at the actuator readback epoch. Sensor clients supply temperature through `AirframeFeedback`. Rebuild libraries and clients together.

1. **At startup** the [profile](../engineering/control/FlightEnvelope.hpp) linearly interpolates centre-of-gravity bounds between two mass stations. Loading outside the bounds prevents activation.
2. **Per lane** the [envelope calculation](../engineering/control/FlightEnvelope.cpp) multiplies axial speed by the square root of the density ratio and interpolates the allowed nacelle angles and normal loads between five speed stations. This speed represents forward dynamic pressure only. Body z points down, so normal load is `-specific_force.down / g`. The example is a partial model of structural limits.
3. **Across lanes** the [controller](../engineering/control/FlightController.cpp) intersects the limits of all time-qualified, air-data-compatible lanes, including compatible lanes on probation. A hard violation from any included lane rejects the frame. A faulty reading can cause a false refusal. A shared bias may still escape detection.
4. **Before allocation** a margin of 0.10 g or less to a load boundary or a winding temperature of at least 90 °C holds increases in forward tilt, wing authority and scheduled rate weights. With wing control active, positive climb acceleration and turn demand share a normal-load budget capped at 1 g during a warning. Each admitted lane needs three new clear readings to release the hold. The example rejects temperatures of 110 °C or more, missing inputs or an empty intersection. External power budgets still supply thrust ceilings. These temperature thresholds do not model battery or motor heating.
5. **After allocation** the lanes vote on complete commands. Check both ends of the tilt range, available thrust for the tick and the load budget before updating history. The [computer](../engineering/navigation/FlightComputer.cpp) recomputes the report against pre-update history before committing. On `EnvelopeRejected`, inspect `Decision::envelope`. Never send an earlier output. There is no automatic diversion after refusal.

## Screening pre-fault thrust splits

The [offline search](../engineering/control/MotorLossSurvey.cpp) considers symmetric outer, middle and inner pairs with horizontal nacelles. It preserves collective and the three moments. Each candidate faces six independent stops and requires every original participant to support the common command. Among passing candidates, it minimizes the worst normalized residual. The example returns 20%, 37% and 43% per side. This result is specific to the fixture. Search runs outside the 200 Hz control loop.

The normal allocator uses those fractions as a cruise preference only. Power, deflection, travel and moment constraints still apply. A static target may be unreachable. Reassess the actual command. The [single-fault controller](../engineering/control/RecoveryController.cpp) remains separate from normal publication with the original refusal thresholds. The survey does not cover sustained flight, aerodynamic coupling, actuator lag, detection latency, multiple faults or safe landing.

Tests cover [boundaries and rollback](../engineering/control/test_flight_envelope.cpp), [six motor positions and tilt jams](../engineering/control/test_single_fault.cpp) and [sensor input through software publication](../engineering/navigation/test_executive.cpp).
