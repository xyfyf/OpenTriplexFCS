<h1 align="center"><img src="docs/assets/opentriplex.svg" width="100%" alt="OpenTriplexFCS"></h1>

<p align="center">
  <b>English</b> · <a href="README.zh-CN.md">简体中文</a> ｜
  <a href="docs/Flight-Control.md#triplex-voting-in-two-frames">Get started</a> ·
  <a href="simulation/distributed/README.md">Simulation cases</a> ·
  <a href="docs/v012/Flow.svg">Control flow</a> ·
  <a href="docs/Envelope.md">Flight envelope and motor loss</a> ·
  <a href="docs/DynamicRecovery.md">Dynamic recovery</a> ·
  <a href="hardware/README.md">Hardware</a> ·
  <a href="docs/v012/Results.md">Results</a> ·
  <a href="CONTRIBUTING.md">Contribute</a>
</p>

**OpenTriplexFCS is an open-source research platform for triplex flight control in crewed electric vertical takeoff and landing aircraft (eVTOLs).** It brings flight computer design, embedded software, simulation and airworthiness research into one project. Follow a measurement from a sensor driver through three control lanes to the response of a simulated aircraft.

Each lane estimates motion and computes a complete command. If one lane diverges, two compatible proposals can still support a decision. A shared height error can mislead all three. The project includes examples of both failures.

> **For research and software development.** The project has no airworthiness, installation or crewed flight approval. The example programs use fixed inputs and do not drive hardware.

**Which motor losses still permit a vertical landing?** [Explore v0.18](simulation/recovery/Assisted.md) at 2,400 kg. A simulated pair of central lift rotors helps the six tilting stations balance after each single loss and six of fifteen double losses. Compare the [original six-station aircraft](simulation/recovery/Terminal.md), trace [fault isolation](simulation/recovery/README.md) or inspect [the first 100 ms](docs/DynamicRecovery.md). Emergency commands stay in simulation.

## Start with one control frame

Flight software uses C++20 and `.cpp` implementations. The `.h` files expose C-compatible interfaces and `.hpp` files provide C++ types and algorithms. Each of the four examples below returns six thrust demands, six tilt angles and four surface deflections.

| Available input | Working example | Where the decisions happen |
|---|---|---|
| Three navigation estimates, air data and measured actuator states | [One frame](engineering/control/client/main.cpp) | [FlightController](engineering/control/FlightController.cpp) |
| Calibrated inertial, pressure, magnetic and GNSS measurements plus independent feedback | [Sensor to command](engineering/control/client/computer.cpp) | [FlightComputer](engineering/navigation/FlightComputer.cpp) |
| Calibrated measurements, actuator readback, an external permit and four available power limits | [Supervised publication](engineering/control/client/executive.cpp) | [FlightExecutive](engineering/navigation/FlightExecutive.cpp) |
| Supply limits and a reduced thrust rating on one motor | [Redistribute thrust](engineering/control/client/power.cpp) | [Power allocation](engineering/control/PowerAllocation.cpp) |

Start with the [two-frame voting walkthrough](docs/Flight-Control.md#triplex-voting-in-two-frames). Build one example, see which lane wins each frame, and change one setting to check the predicted output. The [tailwind example](engineering/control/client/changing_wind.cpp) shows how a growing tailwind can delay wing takeover at the same indicated axial speed.

Follow the published vector in the [two-path example](engineering/control/client/link.cpp). It sends the same command over in-memory paths A and B and collects three separately supplied readbacks for the next frame.

Follow the [control flow and operating limits](docs/Flight-Control.md) from the three estimates through [wing handover](engineering/control/conversion.cpp), [fixed-wing modes](engineering/control/FixedWingModes.cpp) and [voting](runtime/src/pilot11.cpp). The [build guide](runtime/CMAKE.md) covers Windows and Linux. The commands below build just the two libraries and test fixed inputs.

```sh
git clone https://github.com/xyfyf/OpenTriplexFCS.git
cd OpenTriplexFCS
b=../triplex-flight
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_FLIGHT_ONLY=ON
cmake --build "$b" --parallel 4
ctest --test-dir "$b" -L controller --output-on-failure
```

**To read the control laws, start with [five fixed-input examples](engineering/control/client/transition.cpp).** Why would the controller pause braking when measured wing and rotor support add up to the aircraft's weight? The [tilt and fixed-wing guide](docs/Transition.md) starts with that frame and covers departure, turns in wind, airspeed protection and the return to hover.

**How much room does a turn need?** In the [fly-by example](engineering/control/client/turn.cpp), the route turns from north to east. Slowing from 60 to 57 m/s takes 263.25 m. The controller reserves 391.20 m for the manoeuvre, including response, discrete updates and roll-in. Change two wind components to see why checking the entry and exit alone can miss excess airspeed halfway around the bend.

**What if the six nacelles move at different speeds?** The [thrust example](engineering/control/client/vector.cpp) calls the triplex controller, then uses an extreme angle split to explain the forward tilt limit. Upward force starts at 3,000 N and ends at 4,200 N, yet can fall to 2,100 N partway through the movement.

**Which command feeds the three PID loops after a vote?** The [one-frame example](engineering/control/client/feedback.cpp) prints three different roll residuals. Only the winning command goes to the output. Each lane keeps its own measurements and integral history. The [climb example](engineering/control/client/climb.cpp) shows how reducing a motor rating changes a wing-borne climb request.

**How much yaw authority remains after supporting the aircraft?** In the [single-axis example](engineering/control/client/moments.cpp), yaw torque can decrease by 53.14 N·m or increase by 84.46 N·m. The [combined example](engineering/control/client/coupled.cpp) shows why a simultaneous roll, pitch and yaw correction can exceed travel even when every axis passes on its own.

## Optional aircraft simulation

The reference aircraft has six tilting propulsors, a wing and four control surfaces. Watch it climb from hover, transfer lift to the wing, cruise, convert back, descend and hold a low hover. The simulation ends before touchdown.

- **Compare flight algorithms** in the [navigation, PID and output experiments](docs/Algorithms.md). The current host build uses a 24-state error covariance and a rate PID in each lane. Published v0.12 trajectories retain their original 15-state configuration.
- **Explore the results** from [42 simulated bench scenarios](docs/v012/Results.md) and the [tilt and common-cause study](docs/v011/Review.md).
- **Combine faults** with the [public scenario runner](simulation/README.md). Declare events and expectations in JSON and retain the frame-level trace.
- **Investigate latency** in the [cutoff and recovery trials](simulation/distributed/Timing.md). At frame 203, one receiver resumes voting even with a shared height error.
- **Investigate common drift** in the [height and vertical speed experiment](simulation/distributed/Height.md). At frame 282 the longer window detects an inconsistency. Both aircraft still follow the same path.
- **Study motion after a failure** with [nine post-refusal branches](simulation/continuation/README.md) and [paired feedforward trials at 13 loss times](simulation/sensitivity/README.md). None of those station-loss pairs maintain altitude. Check the [remaining thrust and three-axis control reserve](simulation/authority/README.md) to see why a hover can become infeasible.
- **Compare responses to a failed propulsor** in the [descent study](simulation/descent/README.md). See why isolating it alone can increase the crossing speed and why a thrust step limit must also account for changes of source. [Inspect the adverse cases](assurance/simulation/Descent.md).
- **On Windows** follow the [PowerShell guide](runtime/CMAKE.md) or build the [offline tilt lab](tools/winlab11/README.md).
- **On Linux** install Git, GCC, G++, CMake 3.20+, Ninja and Python 3.10+. No flight computer or commercial SDK is needed.

```sh
b=../triplex-build
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=g++
cmake --build "$b" --parallel 4
"$b/triplex_tilt" nominal --summary
"$b/triplex_tilt" nominal --stride 10 > "$b/nominal.csv"
"$b/triplex_bench" spi --details --frames 225 > "$b/spi.csv"
```

The nominal mission lasts 138 seconds. Compare `pitot_mps`, `tilt_deg` and `votes` in `nominal.csv`. Then try `"$b/triplex_tilt" loss0 --onset 5 --summary` to lose propulsion station 0 five seconds into the climb. Expect `STOP / NO_EXIT` and exit code `3`. The model cannot find a feasible exit under those conditions. [Reproduce the failure](docs/v011/Reproduce.md).

## How the flight control system works

`triplex_tilt` and `triplex_bench` share an aircraft model, three navigation contexts and the control algorithms. The bench adds time gates, two communication paths and ten receivers so you can track a fault across the system. [Read the code frame by frame](runtime/CMAKE.md) · [Flight computer architecture](docs/references/Architecture.md)

| Subsystem | Where to start |
|---|---|
| Sensing and navigation | [Seven device drivers](engineering/sensors/drivers) cover inertial, static pressure, pitot, magnetic, GNSS, temperature/humidity and range measurements. The [24-state error filter](engineering/navigation/eskf.cpp) estimates motion, terrain and horizontal wind. [Air-data checks](engineering/control/AirDataMonitor.cpp) compare complete observations before control. |
| Redundancy management | Every 5 ms the [triplex mission loop](runtime/src/mission11.cpp) compares candidate commands, isolates disagreements and checks conditions for re-entry. A [separate hover experiment](runtime/README.md) adds two backup lanes. |
| Control and aircraft dynamics | The [attitude loop](runtime/src/tilt_law11.cpp), [rate PID](engineering/control/rate.cpp) and [allocator](runtime/src/tilt_alloc11.cpp) command thrust, tilt and surface deflections. A [six-degree-of-freedom model](runtime/src/tilt_plant11.cpp) advances the aircraft and feeds the next sensor cycle. |
| Computers and real-time software | The [computer architecture](docs/references/Architecture.md) examines power, clock, network and monitor independence. [VxWorks 653 and INTEGRITY-178 integration studies](runtime/avionics/README.md) test partition interfaces with host doubles. Neither commercial kernel has run. |
| Bench hardware | [Four KiCad schematics, a sensor adapter PCB and parts lists](hardware/README.md) accompany the [supervision logic](hardware/logic/guard12.v) and [C++ model](hardware/logic/guard12.cpp). Electrical performance and channel independence still require hardware tests. |
| Virtual processor | Check [startup, timer and watchdog behavior](simulation/peripheral/README.md) on a big-endian Cortex-R5 instruction model. Inspect [synthetic IRQ and DMA races](simulation/peripheral/IRQ.md) that let samples expire before publication. Execute the receiver’s C++ code and compare the resulting votes, source changes and thrust requests with an independent calculation. |
| Hazard analysis | The [scenario review](assurance/simulation/README.md) connects seven hazard hypotheses to requirements, counterexamples and open gates. Reproducing an expected failure can pass regression. |
| System safety and verification | [Common-cause experiments](docs/v011/Review.md), [requirements traceability](runtime/TRACE.md) and the [hardware-in-the-loop test plan](assurance/Bench.md) connect failure hypotheses to evidence and open questions. |

## Aircraft and airworthiness research

The configuration draws on [public Joby JAS4-1 certification criteria](https://www.govinfo.gov/content/pkg/FR-2024-03-08/pdf/2024-04690.pdf). Aircraft geometry, aerodynamics, propulsion, control laws and failure data are project assumptions. Other configurations require new models and control authority studies. TMS570LC4357 and NXP QorIQ P3041 remain processor candidates. [Hardware and software assurance gaps](docs/v012/Assurance.md).

[CAAC, FAA and EASA research](assurance/Basis.md) · [Commercial flight computers](docs/references/Commercial-FCC.md) · [Processors and algorithms](docs/references/Regional-Review.md) · [Assurance gaps](assurance/gates.csv) · [Continuous integration](https://github.com/xyfyf/OpenTriplexFCS/actions/workflows/verify.yml)

## Build an open ecosystem for crewed flight control

Developers, test engineers, pilots and airworthiness specialists in China, the US and around the world are welcome. Work in English or Chinese. Start with a reproducible counterexample, a sensor boundary test or an independent review of one safety requirement. Share only material you have the right to publish.

Research groups can contribute independent dynamics or sensor error models. Industry teams can review interface assumptions and submit minimal reproductions free of proprietary material. See [open priorities and acceptance checks](docs/references/Simulation-Ecosystem.md).

[Report an issue](https://github.com/xyfyf/OpenTriplexFCS/issues) · [Contribution guide](CONTRIBUTING.md) · [Pull requests](https://github.com/xyfyf/OpenTriplexFCS/pulls) · [Private reports](SECURITY.md)

Original code and documentation are available under [GPL-3.0-or-later](LICENSE), without warranty. Commercial use is permitted under its terms. Distribution of covered works carries source and licensing obligations. See [licensing and provenance](NOTICE.md) for third-party rights.
