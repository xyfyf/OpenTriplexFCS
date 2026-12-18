<h1 align="center"><img src="docs/assets/opentriplex.svg" width="100%" alt="OpenTriplexFCS"></h1>

<p align="center">
  <b>English</b> · <a href="README.zh-CN.md">简体中文</a> ｜
  <a href="simulation/README.md">Get started</a> ·
  <a href="simulation/distributed/README.md">Simulation cases</a> ·
  <a href="docs/v012/Flow.svg">Control flow</a> ·
  <a href="hardware/README.md">Hardware</a> ·
  <a href="docs/v012/Results.md">Results</a> ·
  <a href="CONTRIBUTING.md">Contribute</a>
</p>

**OpenTriplexFCS is an open-source research platform for triplex flight control in crewed electric vertical takeoff and landing aircraft (eVTOLs).** It brings flight computer design, embedded software, simulation and airworthiness research into one project. Follow a measurement from a sensor driver through three control lanes to the response of a simulated aircraft.

Why three lanes? When one controller produces a bad command, the other two may still agree on a useful one. When all three height references develop the same error, a vote can be unanimous and wrong. Replay both faults on the same route and investigate what the system can detect and what it misses.

> **Development and verification run in offline simulation.** Aircraft and installation evidence remains open. The project has no airworthiness, installation or crewed flight approval.

## Ten receivers have a quorum. Whose command does the aircraft follow?

At frame 200 of the [distributed simulation](simulation/distributed/README.md), propulsion station 4 misses P1 and selects P2. The other nine receivers select P1. The combined request differs from every complete command proposed by the three lanes. This happens in 17 of 225 frames.

Run [this case](simulation/distributed/cases/station-split.json) locally. Inspect sources, votes, allocation residuals and aircraft response in the [offline viewer](simulation/viewer/README.md). [Recompute the moment from the assembled requests](simulation/reference/README.md) to see how much the choice matters.

With Python 3.10+, CMake 3.20+, Ninja and a C11 compiler installed, run one command from the repository root. It builds the simulator, runs 38 cases and checks the results before writing a [bilingual lab](simulation/lab.py).

```sh
python3 -B simulation/lab.py --out ../triplex-lab
```

Open `../triplex-lab/review/english.html`. Select **One microsecond late** to see how a missed deadline affects a vote, or **Compare two runs in sync** for nine navigation comparisons. Add `--full` for four 138 s missions. On Windows use `py -3` in place of `python3` and add `--zig zig` for a Zig installation on the command path. Choose a fresh output directory for each run.

### Explore an existing bench replay

Download the repository and open the [bilingual replay](docs/v012/Replay.html) locally. Pick `spi` for lane withdrawal and re-entry, or `split` for a disagreement at receiver 9. Compare `i2c-common` and `branch-air` to see how the bus layout changes what remains available during an aborted transition.

[![P2 misses a read at frame 200 and rejoins the vote at 220 after 20 matching frames](docs/v012/SPI.svg)](docs/v012/Guide.md)

[See the complete sensor-to-control diagram](docs/v012/Flow.svg) · [Trace frame 200 through the code](docs/v012/Guide.md)

## Run your first simulation

The reference aircraft has six tilting propulsors, a wing and four control surfaces. Watch it climb from hover, transfer lift to the wing, cruise, convert back, descend and hold a low hover. The simulation ends before touchdown.

- **Explore the results** from [42 simulated bench scenarios](docs/v012/Results.md) and the [tilt and common-cause study](docs/v011/Review.md).
- **Combine faults** with the [public scenario runner](simulation/README.md). Declare events and expectations in JSON and retain the frame-level trace.
- **Investigate latency** in the [cutoff and recovery trials](simulation/distributed/Timing.md). At frame 203, one receiver resumes voting even with a shared height error.
- **Investigate common drift** in the [height and vertical speed experiment](simulation/distributed/Height.md). At frame 282 the longer window detects an inconsistency. Both aircraft still follow the same path.
- **Study motion after a failure** with [nine post-refusal branches](simulation/continuation/README.md) and [paired feedforward trials at 13 loss times](simulation/sensitivity/README.md). None of those station-loss pairs maintain altitude. Check the [remaining thrust and three-axis control reserve](simulation/authority/README.md) to see why a hover can become infeasible.
- **Compare responses to a failed propulsor** in the [descent study](simulation/descent/README.md). See why isolating it alone can increase the crossing speed and why a thrust step limit must also account for changes of source. [Inspect the adverse cases](assurance/simulation/Descent.md).
- **On Windows** follow the [PowerShell guide](docs/v012/Guide.md) or build the [offline tilt lab](tools/winlab11/README.md).
- **On Linux** install Git, GCC, CMake 3.20+, Ninja and Python 3.10+. No flight computer or commercial SDK is needed.

```sh
git clone https://github.com/xyfyf/OpenTriplexFCS.git
cd OpenTriplexFCS
b=../triplex-build
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=gcc
cmake --build "$b" --parallel 4
"$b/triplex_tilt" nominal --summary
"$b/triplex_tilt" nominal --stride 10 > "$b/nominal.csv"
"$b/triplex_bench" spi --details --frames 225 > "$b/spi.csv"
ctest --test-dir "$b" --output-on-failure -j 2
```

The nominal mission lasts 138 seconds. Compare `pitot_mps`, `tilt_deg` and `votes` in `nominal.csv`. Then try `"$b/triplex_tilt" loss0 --onset 5 --summary` to lose propulsion station 0 five seconds into the climb. Expect `STOP / NO_EXIT` and exit code `3`. The model cannot find a feasible exit under those conditions. [Reproduce the failure](docs/v011/Reproduce.md).

## How the flight control system works

`triplex_tilt` and `triplex_bench` share an aircraft model, three navigation contexts and the control algorithms. The bench adds time gates, two communication paths and ten receivers so you can track a fault across the system. [Read the code frame by frame](docs/v012/Guide.md) · [Flight computer architecture](docs/references/Architecture.md)

| Subsystem | Where to start |
|---|---|
| Sensing and navigation | [Five device drivers](engineering/sensors/drivers) read inertial, pressure, airspeed, magnetic and GNSS data over simulated interfaces. A [15-state error-state Kalman filter](engineering/sensors/frontend/nav15.c) estimates motion. |
| Redundancy management | Every 5 ms the [triplex mission loop](runtime/src/mission11.c) compares candidate commands, isolates disagreements and checks conditions for re-entry. A [separate hover experiment](runtime/README.md) adds two backup lanes. |
| Control and aircraft dynamics | The [control laws](runtime/src/tilt_law11.c) and [allocator](runtime/src/tilt_alloc11.c) command thrust, tilt and surface deflections. A [six-degree-of-freedom model](runtime/src/tilt_plant11.c) advances the aircraft and feeds the next sensor cycle. |
| Computers and real-time software | The [computer architecture](docs/references/Architecture.md) examines power, clock, network and monitor independence. [VxWorks 653 and INTEGRITY-178 integration studies](runtime/avionics/README.md) test partition interfaces with host doubles. Neither commercial kernel has run. |
| Bench hardware | [Four KiCad schematics, a sensor adapter PCB and parts lists](hardware/README.md) accompany the [supervision logic](hardware/logic/guard12.v) and [C model](hardware/logic/guard12.c). Electrical performance and channel independence still require hardware tests. |
| Virtual processor | Check [startup, timer and watchdog behavior](simulation/peripheral/README.md) on a big-endian Cortex-R5 instruction model. Inspect [synthetic IRQ and DMA races](simulation/peripheral/IRQ.md) that let samples expire before publication. Execute the receiver’s C code and compare the resulting votes, source changes and thrust requests with an independent calculation. |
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
