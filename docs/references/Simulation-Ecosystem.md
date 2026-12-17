# Triplex flight control simulation and open-source roadmap

[简体中文](Simulation-Ecosystem.zh-CN.md) · [Run the public cases](../../simulation/README.md)

OpenTriplexFCS aims to be an open simulation reference for redundant flight control in crewed eVTOL aircraft. Development, replay and review can continue without physical equipment. If another program adopts the work for a crewed aircraft, that aircraft program builds its own installation, compliance and flight-test evidence.

## What to learn from established projects

| Reference | Established foundation | Implication for this project |
| --- | --- | --- |
| PX4 | Flight control modules, device drivers and the uORB message bus. Internal simulation and Gazebo offer different levels of fidelity, with lockstep and headless execution. | Define state, coordinates, units and timing at the controller-to-dynamics interface. Keep the fast internal model and add an independent dynamics implementation. |
| ArduPilot | SITL runs the autopilot C++ code with replaceable physics. AutoTest organizes flight behavior and failure regression cases for repeat execution locally and in CI. | Accept new failure cases as data files. Link expectations, frame records, revision and reproduction commands. |
| GitHub | Stars help track and discover repositories. Active projects sustain contribution through code, documentation, issue handling, review and releases. | Track external reproductions, successful first contributions, time to validate reports, regression reliability and independent review. |

[PX4 architecture](https://docs.px4.io/main/en/concept/architecture) · [PX4 simulation](https://docs.px4.io/main/en/simulation/) · [ArduPilot SITL](https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html) · [ArduPilot AutoTest](https://ardupilot.org/dev/docs/the-ardupilot-autotest-framework.html) · [GitHub stars](https://docs.github.com/en/get-started/exploring-projects-on-github/saving-repositories-with-stars)

These references describe engineering practices. Aircraft-level acceptance of a given version and configuration is established by the applicable aircraft and approval documents.

## Foundation and gaps

| Foundation | Available today | Next outcome to verify |
| --- | --- | --- |
| Public simulation | Six-degree-of-freedom closed loop, shared JSON cases, composable synthetic faults, frame-level checks and CI. | Have an independent contributor reproduce a counterexample from a clean checkout and contribute a small case through CI. Maintain the schema, interface versions and reproducible releases. |
| Triplex operation and time | Three logical navigation and control lanes, dual paths, ten receivers, common-cause injection and commit checks. They currently share a simulation process. | Separate the virtual lanes, receivers and clocks. Inject drift, stalls, resets, late delivery and different views. Verify the conditions that each receiver can observe. |
| Dynamics and control | Six-tilt hover, conversion in both directions, cruise, return and final low hover. Low-altitude station loss reproduces `NO_EXIT`. | Define a stable model interface and cross-check the envelope with independent dynamics. Add coverage for slipstream, dynamic stall, ground effect, touchdown, go-around and post-failure reachability. |
| Instructions, partitions and devices | Cortex‑R5/e500mc instruction replay, synthetic APEX services, RTL and electrical models. | Expand selected routines into repeatable startup and virtual peripheral tests. Identify coverage of clocks, timers, MMIO, interrupts, DMA, reset and faults. |
| Evidence and community | Open source, bilingual guides, retained counterexamples, CI and safety reporting guidance. | Publish simulation releases with interface versions and change logs. Publish replayable results, record independent reviews and retain unresolved counterexamples. |

Prioritize two parts of the engineering loop. Separate the execution and fault state of the virtual lanes, then replay the same faults against an independently implemented dynamics model. Use both to investigate available moments, energy and exit paths after low-altitude station loss. Retain the counterexample and state the configuration and operating limits if an exit remains physically infeasible within the supported model.

## Assurance boundary

SITL can reproduce algorithms, interfaces and observable faults. Instruction emulation checks target builds and selected instruction behavior. The conclusions from peripheral, RTOS, logic and circuit simulations depend on model coverage. Simulator elapsed time cannot establish target worst-case execution time. Physical independence, environmental qualification, aircraft flight qualities and compliance review remain open.

[CAAC powered-lift airworthiness standards](https://www.caac.gov.cn/XXGK/XXGK/GFXWJ/202602/P020260226344192407264.pdf) · [FAA AC 20-115D](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_20-115D.pdf) · [EASA SC-VTOL](https://www.easa.europa.eu/en/document-library/product-certification-consultations/special-condition-vtol) · [Project engineering gates](../../assurance/gates.csv)
