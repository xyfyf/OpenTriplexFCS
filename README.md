# OpenTriplexFCS

**Open-source triplex flight control research for crewed eVTOL aircraft**<br>
面向载人 eVTOL、以适航标准为设计目标的开源三余度飞控研究平台

[简体中文](README.zh-CN.md) · [Build](runtime/CMAKE.md) · [Run a scenario](runtime/README.md) · [Requirements](runtime/TRACE.md) · [Contribute](CONTRIBUTING.md) · [GPL-3.0-or-later](LICENSE)

**v0.10 · Software-in-the-loop research**<br>
Can three channels agree on a command that takes the aircraft away from its target? Yes. This repository lets you reproduce the failure, try a second source of height information and inspect the remaining risk when those backups are lost.

We welcome engineers, researchers and students working in English or Chinese. Help develop an open ecosystem for crewed flight controls by contributing a test, a negative result, a review of a requirement or a code change. [Start with the first contributions](CONTRIBUTING.md).

> **Safety and scope**<br>
> All commands terminate in a synthetic near-hover model with six vertical thrust stations. Three primary and two backup instances share one host. There is no physical isolation, aircraft interface, certified RTOS integration or authorization for flight. [53 proposed requirements](runtime/trace.csv) and [12 assurance gates](assurance/gates.csv) remain open. None of the [13 hardware and installation tests](assurance/hil_cases.csv) has run.

## Reproduce the shared-bias case

Use CMake 3.20+, Ninja and Clang on Linux. See the [Windows and Linux build guide](runtime/CMAKE.md) for Zig 0.13.0 and toolchain options. The C code requires no downloaded packages.

```sh
git clone https://github.com/xyfyf/OpenTriplexFCS.git
cd OpenTriplexFCS
cmake -S . -B ../triplex-build -G Ninja -DCMAKE_C_COMPILER=clang -DCMAKE_BUILD_TYPE=Release
cmake --build ../triplex-build --parallel 4
ctest --test-dir ../triplex-build --output-on-failure
../triplex-build/triplex_sil bias > ../backup-available.csv
../triplex-build/triplex_sil common > ../backup-lost.csv
```

At 1 s, two navigation positions and the height monitor shift 1 m down. In `bias`, the two backup estimates agree with each other and the virtual authority transfers to backup hover. In `common`, both backups are also lost. Two incorrect primary estimates still agree. The aircraft model climbs about **1.08 m** above its target. These are paired synthetic trials. The CSV uses **down positive** and the chart plots height positive up.

![Simulated altitude change with a shared 1 m bias, with and without backup estimates](docs/bias.svg)

[Scenario definitions](runtime/cli.c) · [CSV checks](tools/scenarios.py) · [Chart source](tools/plot.py) · [Results and limitations](runtime/RESULTS.md)

## What runs

| Area | Implementation | What to inspect |
|---|---|---|
| Raw sensors and navigation | [Five device paths](engineering/sensors/drivers) · [Register simulation](runtime/src/observe10.c) · [15-state error filter](engineering/sensors/frontend/nav15.c) | SPI, I²C and UBX framing, calibration, covariance, delayed updates and dropout |
| Command generation | [Position, velocity, quaternion and body-rate control](runtime/src/control10.c) · [Allocator](engineering/flight/allocator.c) | Command limiting, anti-windup, six thrust values, residuals and saturation |
| P1…P3 and B1/B2 | [Selection and transfer](runtime/src/triplex10.c) · [Backup observer and law](runtime/src/backup10.c) | Whole-vector agreement, quarantine, monitored re-entry and latched backup |
| Monitoring and endpoints | [Power, tilt and ground guards](runtime/src/guards10.c) · [Six virtual endpoints](runtime/src/endpoint10.c) | Failure injection, permissions, freshness, rollback and synthetic readback |
| Timing and startup | [Static cyclic executive](runtime/CYCLIC.md) · [APEX contract](runtime/avionics/README.md) · [Two-slot parameters](runtime/LOAD.md) | 5 ms slots, 100 ms major frames, scripted timing faults and configuration recovery |
| Flight envelope | [C rigid-body model](runtime/src/plant10.c) · [Transition screening](runtime/TRANSITION.md) | Dynamic tilt and landing are outside the model. The example rejects transition because aerodynamic evidence is missing. |

The initial research configuration draws on public six-propulsor aircraft descriptions. Geometry, dynamics, sensor errors and power assumptions are synthetic. No manufacturer affiliation, proprietary access or performance equivalence is claimed.

## Verification and design history

- [Current runtime](runtime/README.md) and [53-row traceability review](runtime/TRACE.md). The aim is to make design assumptions, tests and gaps inspectable against aircraft-specific assurance objectives.
- [China, US and European applicability](assurance/Basis.md), [board and HIL plan](assurance/Bench.md) and [official source register](assurance/sources.csv). VxWorks 653 and INTEGRITY-178 are platform candidates. No vendor SDK or board package is distributed.
- [V0.9 regression archive](engineering/README.md), [offline data viewer](Demo.html) and [bench record checker](bench/README.md). Open the HTML locally. Its 810 trials belong to the earlier controller and must be counted separately.
- [Concept architecture](docs/references/Architecture.md) · [Hardware survey](docs/references/Commercial-FCC.md) · [Regional review](docs/references/Regional-Review.md). Citation numbers are local to each report. No production processor is frozen.

## License and collaboration

The project’s original code and documentation are licensed under the [GNU GPL version 3 or any later version](LICENSE), without warranty. Commercial use is permitted under its terms. Distribution of covered works brings source and licensing obligations. External dependencies and referenced material retain their own licenses. See [third-party notes](NOTICE.md) and [private reporting guidance](SECURITY.md).
