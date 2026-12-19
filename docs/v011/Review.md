# OpenTriplexFCS v0.11 engineering review

[简体中文](Review.zh-CN.md) · [Offline explorer](Review.html) · [Reproduction](Reproduce.md) · [Partition integration](../../runtime/avionics/README.md) · [Trace records](trace.csv)

## Decision

**Keep the six-tilt concept in simulation. Leave processor, operating system, wiring and flight envelope decisions open.** One reference mission reaches hover, climb, forward conversion, wing-supported cruise, return, descent and low hover. There is no liftoff contact, touchdown, obstacle model, measured wind field or landing route. Nothing here supports crewed flight tests, commercial installation or a compliance finding.

| Priority | Observation | Decision |
|---|---|---|
| Authority after station loss | At 2,400 kg across five CGs and all single station losses, the most demanding static equilibrium needs a uniform remaining station rating of 9,190.232 N. The model assumes 7,000 N. | Obtain measured capability and revisit the configuration. Controller gains cannot supply missing force or moment. |
| Common errors | Estimators and references can agree while drifting together. A coupled error across all local references still escapes detection. | Establish separate measurement, power, clock and calibration paths. Retain ambiguous cases. |
| Endpoint after failure | 265 of 1,939 cases stop, 130 of those with `NO_EXIT`. A further 124 end in continued forward flight. | Define and verify exits as functions of mass, CG, energy, conversion phase and reachable landing sites. |
| Partition platform | Both synthetic interfaces match the direct tilt simulation for every committed frame in the same build. A shared clock error still hides overruns. | Keep both candidates under review. Require the actual SDK, BSP, isolation evidence, independent timing and execution bounds. |

![Nominal speed and tilt with adverse case counts](overview.svg)

The [public JAS4-1 record](https://www.govinfo.gov/content/pkg/FR-2024-03-08/pdf/2024-04690.pdf) provides configuration context and a regulatory precedent. All numbers, algorithms, feeds, faults and thresholds below are synthetic. They cannot be attributed to Joby or an operator. [T10 hover](../../runtime/README.md) and [discrete transition screening](../../runtime/TRANSITION.md) remain separate. The new tilt program has three primary contexts. The T10 pair of backup hover contexts does not cover the entire mission. There are no three physically isolated computers.

## Model and control path

The [driver](../../runtime/tilt.cpp) advances every 5 ms. In a copy of the live state, the [mission](../../runtime/src/mission11.cpp) acquires three sets of observations, estimates motion, checks air data and effectors, screens available exits, generates and selects proposals, checks power and integrates. Success advances the state. A failure records the reason and stops subsequent advancement. Some validity checks see simulated truth directly and receive no onboard monitoring credit.

| Item | Assumptions |
|---|---|
| Rigid body | North-east-down navigation and forward-right-down body axes. Three positions, three velocities, a four-component body-to-navigation quaternion and three rates. Diagonal inertia of 4,800, 6,200 and 8,700 kg·m². |
| Actuators | Six thrusts, six tilt angles and four surfaces give 29 integrated states including the body. Time constants are 45, 180 and 50 ms respectively. Tilt and surface rate bounds are 0.45 and 2.5 rad/s. |
| Geometry | LO, LI, LT, RO, RI, RT. Longitudinal arms are 0.7, 0.7, −1.4, 0.7, 0.7, −1.4 m. Lateral arms are −4, −1.7, −1.1, 4, 1.7, 1.1 m. Reaction torque arms alternate ±0.08 m. |
| Reference | 2,400 kg, 1.225 kg/m³ and 14 m². Static calculations reuse stations, CGs and gravity from the [older geometry](../../engineering/config/geometry.json). The 2,500 kg mass in that file belongs to a different study. |
| Integration | [Six-degree-of-freedom plant](../../runtime/src/tilt_plant11.cpp) using fourth-order Runge–Kutta, two substeps by default. The nominal case also runs with one, four and eight. Numerical consistency cannot establish model fidelity. |

For positive forward body airspeed `u`, the model uses `q = ρ max(u,0)² / 2` and `α = atan2(w,u)`. The separation factor `s` ramps smoothly as absolute angle of attack increases from 0.245 to 0.60 rad. Example lift and drag coefficients are `clip(0.22 + 4α, −0.9, 1.2) × (1 − 0.63s) × lift_scale` and `(0.04 + 0.065 CL² + 0.34s) × drag_scale`. A station contributes `(T sin θ, 0, −T cos θ)` in body axes. Moments include CG-relative arms and reaction torque. Missing physics include propeller-wing interaction, stall hysteresis, unsteady wake, structural flexibility, ground effect, pitch mechanisms and real inverters.

### Measurements through selection

1. The [frontend](../../runtime/src/observe10.cpp) synthesizes SPI, I²C and UBX data for the [device drivers](../../engineering/sensors/drivers), calibration and [15-state error filter](../../engineering/sensors/frontend/nav15.cpp). Contexts store separate states but share code, plant and process. Wind, density, thrust and angle feedback still use idealized information.
2. Air monitoring compares differential pressure, a ground velocity minus wind estimate and a vertical support estimate. At low dynamic pressure retain the raw signal for detection and blend its control weight smoothly from 3 to 8 m/s of reference airspeed. Loss of a pressure majority or conflicting data may latch an abort. Deceleration still depends on credible ground speed and wind.
3. The [control law](../../runtime/src/tilt_law11.cpp) uses along-track speed, altitude, climb, cross-track error and course to generate attitude and force requests. Equivalent speed, estimated support and angle feedback schedule wing and rotor loading. Integrators are bounded and receive constraint feedback. Attitude, angular rate and inertial cross terms set moments. The turning reference rotates its tangent smoothly between 37 and 76 s.
4. The [allocator](../../runtime/src/tilt_alloc11.cpp) solves regularized bounded least squares for six thrusts and four surfaces to follow collective and roll, pitch and yaw moments. Measured tilt angles enter the effectiveness matrix. Tilt references come from the outer schedule. Error scales are 12 N, 10, 10 and 2 N·m. Preference scales are 1,800 N and 0.32 rad. A Givens QR solver allows up to 64 iterations. A [second calculation](../../runtime/src/tilt_recheck11.cpp) reconstructs loads with shared physics. A corrupted demand and matching command may still agree.
5. After per-lane checks, compare complete proposals in pairs. If all three pairs agree, choose the lane with the smallest summed distance. Otherwise take one complete proposal from the nearest compatible pair. No compatible pair stops the simulation. Re-entry requires consecutive successful checks. Common source, compiler and processor remain dependencies.
6. The [power proxy](../../runtime/src/supply11.cpp) divides a static thrust power term and forward work among remaining winding paths. Four zones use 900 kW continuous and 1,000 kW peak with a cumulative counter. The mission estimate is limited to 65 kWh. The separate `bus*` observations recompute delivered power from injected connectivity and clipped thrust. Battery charge, temperatures, bus transients, protective trips and regeneration need physical models.

The seeded [numerical comparison](../../tools/allocation_oracle11.py) found a maximum normalized difference of 5.25×10⁻¹⁰ against 10,000 SciPy BVLS problems with up to 20 iterations. Of 2,500 collective intervals constrained by fixed moments, HiGHS agreed on 1,364 feasible and 1,136 infeasible cases. The maximum endpoint difference was 6.91×10⁻¹¹ N. Solver accuracy, model fidelity and reachability after a failure are separate questions.

## Conversion results

The [reference](../../runtime/src/reference11.cpp) starts at a local hover origin. Hover from 0–2 s, climb to 12 m over 2–14 s, settle until 18 s, accelerate until 56 s, cruise at 62 m/s until 65 s, decelerate and convert back until 113 s, settle until 119 s, descend to 2 m by 132 s and hold to 138 s. The nominal run commits 27,600 frames. Mean tilt reaches 90°. Peak height error is 0.2467284 m, final height 2.0664002 m, northward displacement 3,224.00868 m and estimated energy 35.947714 kWh. The origin is unrelated to landing gear contact.

The [1,939 records](data/tilt.csv) include 88 specified regression cases and 1,851 exploratory combinations. The [matrix](../../tools/tilt11.py) varies mass, CG, density, speed, wind, aerodynamic error, surface and tilt jams, station and supply loss, turns and onset. It excludes selected duplicate points. These unweighted counts cannot estimate failure probability, reliability or dispatch availability.

| Outcome | Count | Meaning |
|---|---:|---|
| `TRACK` | 885 | Met internal tracking criteria without a higher-priority classification |
| `MISS` | 97 | Reached the horizon and missed at least one tracking criterion |
| `ABORT` | 340 | Cancelled conversion and followed a decelerating reference until the horizon |
| `FIXED` | 98 | Synchronized and held after a tilt jam without demonstrating a landing |
| `FORWARD` | 124 | Continued forward flight for a finite horizon |
| `RETAIN` | 97 | Limited collective after low-speed station loss and attempted a nearby hold |
| `LATENT` | 33 | Specified actuator or supply failure was not identified in time |
| `STOP` | 265 | Calculation stopped. Subsequent safe behavior is unproven. |

Precedence is `STOP → LATENT → ABORT → FORWARD → FIXED → RETAIN → MISS → TRACK`. Only the final two classes use the tracking screen of 0.75 m peak height error, 2 m/s speed error, 85° minimum cruise tilt, 5 m cross-track error, final height within 0.25 m of 2 m and final speed magnitude within 0.25 m/s. `code=OK` only records completion.

Stops comprise `NO_EXIT` 130, `LIMIT` 81, `QUORUM` 23, `EFFECTOR` 17, `CONTROL` 10, `VERTICAL` 2, `AIRDATA` 1 and `POWER` 1. The [driver](../../runtime/tilt.cpp) copies the last accepted state and separately holds the last command under continuing faults for up to 400 open-loop frames. In 29 cases the integrator leaves its valid domain within two seconds. The counterfactual branch cannot change the original run or demonstrate safe hold, landing or shutdown.

### Start with these counterexamples

| Pair | Observation | Open question |
|---|---|---|
| `adc-raw` and `adc-blend` | Raw low-pressure conversion loses agreement at frame 4,544. Blending gives `TRACK`. | What are the bounds for resolution, temperature, wash and shared wind error? |
| `crosswind` and `no-crab` | In a −25° turn with 4 m/s east wind, peak cross-track errors are 0.096869 and 21.779045 m. | Can measured sideslip and lateral force support correction with actual calibration? |
| `pitot-high` and `creep` | A common jump at 38 s triggers an abort. Slow coherent drift needs the load comparison. | Could installation, gust, icing and load-reference errors cause shared mistakes? |
| `jam0` and `jam-base` | A jam at 48 s is identified at frame 9,608. Keeping the original schedule stops calculation. | Is output-side position observed independently and is asymmetric structural margin adequate? |
| `loss-hover` and `retain0` | The same station loss at 5 s stops at frame 1,003 for 2,400 kg. At 2,100 kg the model enters a nearby hold. | How do sustainable authority, duration and reachable landing areas vary? |
| `loss0` and `return0` | After station loss the model maintains about 31 m/s. Forcing conversion back causes a stop. | Is there a viable descent route, energy reserve and suitable landing area? |

## Common causes and single dependencies

**Vertical errors.** Eight of [125 trials](data/height.csv) intentionally stop. With both backups unavailable, add a shared 1 m downward error to two primary estimates. The historical climb is 1.08002559 m. The new monitored run peaks at 0.00221531 m. The [cross-check](../../runtime/src/vertical11.cpp) compares local position, integrated vertical velocity and staggered inertial increments. `coherent` and `blind` detect disagreement at frame 383 and stop. A coupled height, velocity and inertial drift in `datum` remains consistent and causes a 1.03675394 m climb.

**Local reference.** The [pad trials](data/pad.csv) assume a surveyed plane 3 m below the initial origin and both backups unavailable. Projected slant range and static pressure difference share one simulation, captured at 25 Hz and delayed by 5 and 15 ms respectively. The two 20-byte synthetic packets use CRC-16. Tests detect all 320 single-bit corruptions. The [observer](../../runtime/src/pad11.cpp) pairs samples at capture time and propagates corrections to the current instant. There are 59 stops among 258 cases.

| Case | Observation |
|---|---|
| `baseline_datum` | Peak displacement 1.036754 m |
| `monitor_datum` | Conflict at frame 507, then a stop. Peak in the accepted segment is about 0.042 m. |
| `locked_datum` | Local reference selected before startup. Alert at frame 507. Peak 0.000190054 m. |
| `locked_pad-only` | Both local inputs drift. The alert does not prevent following the wrong reference. Peak about 1.032 m. |
| `locked_coupled` | All references drift with no alert. Peak about 1.032 m. |

The locked mode is preselected for the experiment. There is no automatic handover or validated model of slopes, moving pads, ground effect, false reflections or survey faults. **Detection, alerting and safe recovery need separate evidence.**

**Outages and cuts.** [832 logical source outages](data/outages.csv) combine P0–P2, B0–B1, position Z and speed V in hover, backup and five tilt snapshots. Each policy covers 416 cases over 25 frames or 125 ms. The strict policy completes 48 cases. A trial policy conditionally tolerating one unambiguous reference outage completes 128. Silent errors are outside that explicit outage model. [141 minimal cuts](data/cuts.csv) relate to a particular state, policy and simulation stop event. `injected` refers to actual logical input interruptions. `projection` maps hypothetical shared images, clocks and wiring to the tested combinations without injecting a hardware failure. Neither class estimates aircraft accident rates.

## Power and station authority

The [static screen](../../tools/common_power11.py) assumes four zones serving three windings each with two distinct zones per station. Of 1,860 balanced configurations, 720 have six distinct feed pairs. Rank by worst single-zone capability across five CGs, then worst dual-zone capability, then fewer assignments changed. For the four designs below, five CGs and 16 masks, retain [320 rational solutions and dual bounds](data/power.csv). They maximize total supported weight with vertical axes, zero airspeed and zero roll, pitch and yaw moments. Real control, transient and thermal margins are outstanding.

| Feed pairs in station order | Changed assignments | Worst single-zone supported mass | Worst dual-zone supported mass |
|---|---:|---:|---:|
| Original `01-02-03-23-13-12` | 0 | 1,976.42 kg | 986.17 kg |
| Six distinct pairs `01-23-03-02-13-12` | 2 | 2,141.40 kg | 1,427.60 kg |
| Balanced candidate `01-23-03-03-12-12` | 3 | 2,742.04 kg | 1,427.60 kg |
| Split comparison `01-23-23-23-01-01` | 4 | 2,742.04 kg | 0 kg |

`--alternate-feeds` selects the balanced candidate. Four zones, three onset times and five CGs give 60 single-zone dynamic cases per design. The original produces 15 `TRACK`, 30 `FORWARD` and 15 `STOP`. The candidate produces 60 `TRACK`. Repeated feed pairs may share routing hazards or introduce isolation and identification ambiguities. Selection remains open. Two indicated zone losses cause immediate `NO_EXIT` in the dynamic model.

[Derating sensitivity](data/authority.csv) gives a minimum surviving single-winding fraction of 60.716% for the original and 37.626% for the candidate at 7,000 N per intact station and single-zone loss. Even 37.7% in `rating-low` reaches a dynamic limit. Of 480 winding comparisons, matching actual and estimated 40% produces 60 `TRACK`. Keeping the same actual 40% while assuming 50% produces 40 `STOP` and 20 `TRACK`. Static thresholds cannot serve as flight limitations.

With false normal voltage indications, the 50 Hz synthetic current check identifies loss after 40 ms in the selected trial. Masking both voltage and current delays recognition until shortfalls develop, 58.825 and 59.335 s for the two designs respectively. Complete station loss requires [separate sizing](../../tools/authority11.py). At longitudinal CG −0.12 m, losing station 2 (zero-based) with the 7,000 N cap leaves only 1,828.03 kg supported. **Reassigning feeds cannot remove the moment constraint after complete station loss.**

## Partition and numerical checks

- **Host integration.** The fixtures ran 92 and 93 scenarios. In 19 tilt cases, all 53 fields agreed with direct execution on every one of 332,429 committed frames per fixture. All three paths share control and dynamics code. See [supplier questions](../../runtime/avionics/README.md).
- **Timing.** Two Windows builds each captured 1,656,000 frames. In the second, 722 callbacks took at least 3.5 ms. The longest took 48.2413 ms. The [7,720 injected delays](portability/delays.csv) include post-commit reports and undetected common clock pauses. A measured peak cannot establish a worst-case bound.
- **Portability.** With system math on Windows and Linux, 25 frames selected different lanes. The largest component difference in requested thrust was 14.40113 N. With optional bounded replay enabled on both builds, all 49,224,461 accepted frames matched byte for byte. See the [timing and numerical study](Portability.md) for both paths and their limitations.

## Evidence boundaries

[50 supplemental records](trace.csv) link [53 proposed requirements](../../runtime/trace.csv) to [13 physical tests](../../assurance/hil_cases.csv). `HOST`, `SIL` and `ANALYSIS` denote host interfaces, simulation and mathematical analysis. `ADVERSE` marks a retained counterexample, `PROJECTION` a dependency hypothesis and `UNTESTED` a gap without current evidence. All remain `OPEN`. A link grants no compliance, verification independence or development assurance level.

| Decision | Inputs and work still needed |
|---|---|
| Configuration | Controlled mass, CG and inertia, aerodynamic and propeller interaction data, real thrust, tilt response, geometry, control effectiveness, thermal and electrical derating and wiring zones. Identify, trim, allocate and regress each new configuration separately. |
| Control and common causes | Independent truth and raw observations, time uncertainty, allocated detection delays, incorrect isolation and re-entry, long-term drift, full approach and landing after faults and pilot workload. |
| Platform | Review the supplier version, partition, stack and monitoring per the [interface guide](../../runtime/avionics/README.md). Measure interrupts, resets, communication, DMA, thermal and multicore interference on actual equipment. |
| Certification | Agree a basis, applicability, means of compliance and independence with CAAC, FAA and EASA separately. Complete safety allocation, common mode, zonal safety and particular risks analyses and implementation verification. |

The [jurisdiction review and primary sources](../../assurance/Basis.md) address powered-lift applicability in China, project-specific performance categories in the US and applicability of Enhanced continued safe flight and landing objectives for European commercial passenger operations. Agree versions, levels and use of DO-178C, DO-254, DO-160 and systems and safety guidance per project. Supplier RTOS evidence cannot stand in for application, hardware, installation and aircraft evidence. All [12 assurance gates](../../assurance/gates.csv) remain open.
