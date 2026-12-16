# OpenTriplexFCS

**Open-source triplex flight control research for crewed eVTOL aircraft**<br>
面向载人 eVTOL、以适航标准为设计目标的开源三余度飞控研究平台

[简体中文](README.zh-CN.md) · [Reproduce the study](docs/v011/Reproduce.md) · [Engineering review](docs/v011/Review.md) · [Commercial RTOS interfaces](runtime/avionics/README.md) · [Contribute](CONTRIBUTING.md) · [GPL-3.0-or-later](LICENSE)

**v0.11 · Offline software in the loop**<br>
Run a 138-second mission in C11 with six tilting propulsors. Start in hover, climb, convert to wing-supported cruise, then convert back, descend and hold low hover. Inject a station loss, common airspeed drift or clock pause. Inspect how three lanes vote and find the frame where the model runs out of feasible exits.

![Along-track speed and tilt during the nominal simulation. Of 1,939 cases, 265 stop and 130 of those have no modeled exit](docs/v011/overview.svg)

**[Download the bilingual review](https://raw.githubusercontent.com/xyfyf/OpenTriplexFCS/main/docs/v011/Review.html)** and open the saved HTML in a browser, or open [Review.html](docs/v011/Review.html) from a checkout. Compare 33 representative trajectories, inspect common causes, power and two RTOS interfaces, and search [1,939 cases](docs/v011/data/tilt.csv) by identifier or stop code. Everything runs locally.

> **Simulation research only.** The configuration draws on [public Joby JAS4-1 material](https://www.govinfo.gov/content/pkg/FR-2024-03-08/pdf/2024-04690.pdf). Geometry, aerodynamics, propulsion, control laws and fault data are synthetic project assumptions. No commercial kernel has run. Physical isolation, touchdown and a complete safe flight envelope remain unverified. There is no approval for crewed flight, commercial installation or airworthiness.

## Reproduce a failure

[OpenTriplex Lab for Windows x64](tools/winlab11/README.md) builds a bilingual offline runner from the same C programs. Start with 32 demo calls or run all 9,725 partition checks without a Python installation on the review PC. The complete catalog covers 12,048 invocations. Matching a retained failure only confirms its reproduction.

On Linux use CMake 3.20+, Ninja and GCC. On Windows follow the [PowerShell and Zig instructions](docs/v011/Reproduce.md). No vendor SDK is required for the host tests.

```sh
git clone https://github.com/xyfyf/OpenTriplexFCS.git
cd OpenTriplexFCS
b=../triplex-build
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=gcc
cmake --build "$b" --parallel 4
ctest --test-dir "$b" --output-on-failure -j 2
"$b/triplex_tilt" nominal --stride 10 > "$b/nominal.csv"
"$b/host_vxworks653" tilt_checked_pre
"$b/host_integrity178" tilt_checked_post
"$b/triplex_tilt" loss0 --onset 5 --summary
```

The nominal flight commits 27,600 frames. Mean tilt reaches 90°, cruise demand is 62 m/s and peak height error is about 0.247 m. The last command **intentionally returns 3**. The 2,400 kg model loses station 0 in the climb and ends with `STOP / NO_EXIT` after 1,003 frames. Add `--mass 2100` to reproduce a local hold. Safe landing from hold or continued forward flight remains unresolved.

## What the experiments cover

| Area | Implementation | Finding to investigate |
|---|---|---|
| Commercial RTOS interfaces | [Synthetic VxWorks 653 and INTEGRITY-178 bindings](runtime/avionics/README.md) with 12 APEX services, staged state, epochs, sampling ports, health monitoring and two clocks | 92 + 93 host scenarios and [110 startup trials](docs/v011/portability/launch.csv). A late candidate can be discarded before commit. A late commit can only be reported. Supplier SDKs, BSPs, real scheduling and isolation evidence are missing. |
| Navigation and control | [Five device drivers](engineering/sensors/drivers), [15-state error filter](engineering/sensors/frontend/nav15.c), [tilt control](runtime/src/tilt_law11.c), [bounded allocation](runtime/src/tilt_alloc11.c) and [six-degree-of-freedom model](runtime/src/tilt_plant11.c) | All three primary lanes share code and a simulated environment. The [earlier dual-backup hover](runtime/README.md) capability has yet to cover the full conversion mission. |
| Common causes and power | [Local height references](runtime/src/pad11.c), [832 logical outages](docs/v011/data/outages.csv) and [1,860 wiring patterns](tools/common_power11.py) | All height sources drifting together can produce about 1.032 m of unannounced displacement. The 7,000 N station cap falls short in the five-CG static station-loss study. |
| Timing and numerics | [7,720 delay injections and cross-platform replay](docs/v011/Portability.md) | System math produced 25 frames with differing lane selections. With bounded replay enabled, all 49,224,461 accepted frames agreed byte for byte on the two compared hosts. |

## Help build an open crewed flight control ecosystem

Developers, test engineers, safety practitioners and researchers in China, the US and around the world are welcome. File an [issue](https://github.com/xyfyf/OpenTriplexFCS/issues) or submit a [pull request](https://github.com/xyfyf/OpenTriplexFCS/pulls) in English or Chinese. Start with a counterexample, a boundary test, a requirement review or a bilingual documentation improvement. Include commands, compiler and expected behavior. Share only synthetic data and original material you may publish. [How to contribute](CONTRIBUTING.md) · [Private reports](SECURITY.md)

- [50 supplemental records](docs/v011/trace.csv) connect to [53 proposed requirements](runtime/TRACE.md). All [12 assurance gates](assurance/gates.csv) are open. None of the [13 board and installation tests](assurance/hil_cases.csv) has run.
- [China, US and European certification basis review](assurance/Basis.md) · [Board and HIL plan](assurance/Bench.md) · [Official sources](assurance/sources.csv).
- [Concept architecture](docs/references/Architecture.md) · [Commercial hardware survey](docs/references/Commercial-FCC.md) · [Processors and algorithms by region](docs/references/Regional-Review.md). TMS570LC4357 and QorIQ P3041 remain candidates.
- [v0.9 regression archive](engineering/README.md) · [Earlier viewer](Demo.html) · [Bench record checker](bench/README.md). The 810 historical trials are counted separately.

Original code and documentation are published under [GNU GPL version 3 or any later version](LICENSE), without warranty. Commercial use is permitted under its terms. Distribution of covered works carries source and licensing obligations. Third-party components retain their own terms. See [licensing and provenance](NOTICE.md).
