+# v0.18 Can a 2,400 kg aircraft land vertically after losing propulsion stations?

[简体中文](Assisted.zh-CN.md) · [Home](../../README.md) · [Original six-tilt experiment](Terminal.md) · [Run the experiment](assisted.cpp)

**Software-in-the-loop research only.** At 2,400 kg the original six-tilt model fails hover trim after any single motor loss. The separate `AssistedTilt` configuration keeps the 7,000 N limit on each main station and adds two counter-rotating coaxial lift rotors at the CG. All six individual main motor losses reached simulated rest. Of 15 pairs of main motors, six allow trim and nine block vertical landing.

The model assumes 2,400 kg total mass, zero CG offset and unchanged inertia after installation. Mass budget, disk clearance, physical integration, wake interference, structure and cooling remain unverified. The two auxiliary rotors share thrust equally with opposite reaction torques. Double-loss counts cover only the six main stations. The model has no installation, crewed flight or airworthiness approval.

## From measurements to thrust

~~~mermaid
flowchart LR
  S[200 Hz] --> W[LaneWindow] --> F[FaultIsolation]
  F --> T[TerminalRecovery]
  T --> A[RateRecovery / DynamicRecovery]
  T --> L[Central pair]
  A --> P[RK4 + Pad]
  L --> P
  P --> S
  P --> B[HighVoltage] --> H[ThermalNetwork]
  B --> T
  H --> T
~~~

1. [Lane timing](../../engineering/control/LaneWindow.cpp) models three start and finish times after one common acquisition epoch. The deadline is 4 ms within each 5 ms frame. Late or mismatched frames cannot be retimestamped. After whole-lane observation checks, duplicated clock domains block acceptance. Domain assignments are configuration inputs and cannot establish physical independence. The experiment does not run on three separate processors or a real RTOS.
2. [Isolation](../../engineering/control/FaultIsolation.cpp) compares predicted command response with observed thrust. At least two common lanes must witness both losses. Agreement by A and B on one loss and B and C on another is insufficient. The original configuration still rejects double faults. The assisted model only accepts cumulative motor losses and rejects mixed or third faults.
3. [Hover screening](../../engineering/control/LiftAssist.cpp) subtracts the planned 6,600 N auxiliary hover thrust from weight. Single-loss trim scales the previous minimax solution. With two losses, four equations balance lift, roll, pitch and yaw across four remaining thrusts. Singular systems, negative thrust, excess residuals, inadequate station capacity and insufficient bus power block continuation.
4. [Terminal control](../../engineering/control/TerminalRecovery.cpp) uses the highest eligible axial speed. Auxiliary demand ramps smoothly from zero to 6,600 N as airspeed falls from 48 to 21 m/s. In flight the command changes by at most 15 N per frame with an 80 ms actuator time constant. Guidance credits measured support only. The support review takes the lesser of command and measurement. The main stations retain [five-axis allocation and voting](../../engineering/control/DynamicRecovery.cpp) with failed commands at zero. The auxiliary command is a shared scalar without separate drive-level voting.
5. [Pad dynamics](Pad.hpp) compute individual leg compression, damping, friction, moments and contact switches. The nose leg is 1.8 m forward and rear legs are 0.9 m aft at ±1.55 m lateral offset. Each leg uses 150 kN/m stiffness and 18 kN·s/m damping with an 80 N switch threshold. Synthetic ground effect adds 0.04 exp(−height/1.5) times collective vertical thrust. External loads update every 5 ms with four RK4 substeps per frame. Ground contact never resets position or velocity. The driver requires contact, rundown, rest and all three switches at completion.

## Battery and high-voltage distribution

The [pack model](../../engineering/control/HighVoltage.hpp) has four identical parallel strings. Each has 45 Ah, 44 mΩ and an 800 A limit. Open-circuit voltage varies linearly with SOC from 680 to 840 V. Terminal voltage must remain at least 625 V. The low-current solution of P = I(Voc − IR) updates charge each frame. Voltage, current and remaining charge constrain power. Opening a string latches it out and removes its remaining energy from the accessible total. All ratings are illustrative.

The [thermal network](../../engineering/control/ThermalNetwork.cpp) applies I²R battery heat. Symmetric auxiliary drives each receive half the power and share representative temperatures. The auxiliary power estimate includes a 15% interference penalty. Battery, winding and inverter temperatures limit power or thrust. The driver injects string disconnections. Arcing, switching transients and cell imbalance are outside scope.

## Pairs eligible for further simulation

Zero-based station IDs. Static solutions use still air, zero CG offset and 6,600 N auxiliary thrust. Power includes auxiliary drives and excludes battery ohmic losses.

| Failed main stations | Peak surviving main thrust (N) | Propulsion power (kW) |
|---|---:|---:|
| 0 + 3 | 5645.32 | 1252.47 |
| 0 + 5 | 5694.84 | 1253.79 |
| 1 + 2 | 5645.32 | 1251.20 |
| 1 + 4 | 5645.32 | 1252.47 |
| 2 + 3 | 5694.84 | 1253.79 |
| 4 + 5 | 5645.32 | 1251.20 |

Pairs 0+1, 0+2, 0+4, 1+3, 1+5, 2+4, 2+5, 3+4 and 3+5 return `NoHoverTrim`. Stopping a trial provides no alternate landing path.

## Host results and limits

Start at 45 m and 60 m/s with the surveyed site 2,650 m ahead. The first main motor loses power at 0.05 s. Navigation and readbacks are synthetic. The detector has no access to the injected plant failure mask.

| Case | Observation |
|---|---|
| Six single losses | All six reached rest around 124.5 s. Contact speed 0.097 m/s down. Peak main station command up to 6,113.2 N. Energy used approximately 30.00–30.33 kWh. |
| Balanced double losses | For each pair, one simultaneous loss and both orders with the next loss at 1, 42.5, 95 or 118 s. All 54 reached rest across sampled high-speed, back-transition, descent and flare points. |
| Saturation | Orders 5→0 and 2→3 at 95 and 118 s reached 7,000 N for 2 or 5 frames. The four repeats capped at 6,650 N reached contact with 5–12 limited frames. This cannot establish 5% safety margin. |
| Combined disturbances | 0→3 with second loss at 42.5 s. A 2 m/s headwind pulse, approximately 2 m/s crosswind, vertical gusts, bounded synthetic turbulence and 0.4% cross-slope. One late channel from 31 s and one string disconnected at 55 s. Contact at 0.098 m/s down, peak compression 52.8 mm, lowest terminal voltage 756.93 V, final SOC about 62.35%. |
| Additional stops | Three strings disconnected, auxiliary thrust loss and a shared timing domain stop separate trials. [Unit tests](../../engineering/control/test_assistance.cpp) also cover clock wrap, same-frame retry, independent witnesses, undervoltage and derating. |

**A completed trajectory can still include transient violations.** The driver propagates transient trials independently of normal publication. Ramping the sink reference at 0.33 m/s² raised the lowest conservative support ratio of the six single losses from about 0.82 to 0.963. The minimum across 54 double losses was about 0.919, temporarily below 0.95. Contact speed depends on assumed ground effect. These trials do not establish aircraft performance, takeoff coverage, complete route coverage or full wind and fault envelopes.

## Reproduce

Run from the repository root. See the [Windows guide](../../runtime/CMAKE.md) for Zig configuration and append `.exe` to executable names on Windows. Keep generated files outside the repository.

~~~sh
b=../ot18
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build "$b" --target test_assistance recovery_assisted recovery_terminal test_terminal --parallel 4
ctest --test-dir "$b" -R '^(test_assistance|recovery_assisted|test_terminal|recovery_terminal)$' --output-on-failure
"$b/test_assistance"
"$b/recovery_assisted" --extended 2> "$b/extended.txt"
"$b/recovery_assisted" --csv > "$b/weather.csv"
~~~

The default run is a shorter regression set. `--extended` covers 65 trajectories to rest and 12 expected stops, with summaries on stderr. `--csv` runs the combined challenge, normally sampling every 100 ms with denser observations near the second failure and contact. The mask, votes and wheels columns encode failed main stations, voting lanes and strut switches. Phase 0 through 7 denotes approach, capture, descent, flare, go-around, escape hold, unload and rest. Allocation 5 and 6 denote transient and settled trials.
