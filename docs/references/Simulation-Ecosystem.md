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
| Triplex operation and time | [Three lane processes and ten local receivers](../../simulation/distributed/README.md), dual paths, drift, cold starts, delays and disagreement. They share a simulation scheduler. | Give receivers independent deadlines and model a stopped clock. Test explicit hold expiry, delayed restart and contradictory authority. Keep the mixed-command counterexample. |
| Dynamics and control | Six-tilt hover and conversion, [post-refusal motion](../../simulation/continuation/README.md), [separate numerical integration](../../simulation/reference/README.md) and [13 pairs of loss times](../../simulation/sensitivity/README.md). | Vary geometry, mass, power and CG. Compare asymmetric failures under independently sourced aerodynamic models. Cover slipstream, ground effect, contact and dynamic exit paths. |
| Instructions, partitions and devices | Cortex-R5/e500mc replay, [virtual startup](../../simulation/peripheral/README.md), [synthetic interrupts](../../simulation/peripheral/IRQ.md), DMA, host APEX, RTL and circuits. | Trace a rejected publication back to the producer. Exercise loss of that return path and compare partition restarts with virtual peripheral resets. |
| Evidence and community | [One-command lab](../../simulation/lab.py), bilingual [offline review](../../simulation/viewer/README.md), [hazard links](../../assurance/simulation/README.md), CI and [publication checks](../../tools/publication/README.md). | Record independent reproductions, review counterexamples before changing the baseline and publish interface changes with releases. |

## What would count as progress?

1. **Propulsion and control.** At 2,400 kg the nominal three-axis static trim cannot sustain hover after loss of station 0. An alternative must document its changed assumptions, show force and moment feasibility, then test transient loads, altitude clearance and energy through a defined endpoint. Keep the original failure in CI.
2. **Common causes.** Reproduce a unanimous wrong estimate, then combine a drifting primary source with a plausible erroneous reference. Report missed alerts and false exclusions, the first affected frame and actual motion.
3. **Delivery.** For any new recovery rule compare the worst hold duration, wrong re-entry, delivered moment and loss of available votes. Include two cases that look identical to the receiving endpoint but have different causes.
4. **External review.** Start with a minimal public input, a command and a failing test. Have a second person reproduce the result before changing its interpretation. Report known gaps in either language via the [contribution guide](../../CONTRIBUTING.md).

Academic contributors can compare independent models. Platform engineers can develop virtual device and timing profiles. Organizations evaluating reuse should review GPL obligations, control data rights and keep restricted SDKs and operational information outside public issues and builds.

## Assurance boundary

SITL can reproduce algorithms, interfaces and observable faults. Instruction emulation checks target builds and selected instruction behavior. The conclusions from peripheral, RTOS, logic and circuit simulations depend on model coverage. Simulator elapsed time cannot establish target worst-case execution time. Physical independence, environmental qualification, aircraft flight qualities and compliance review remain open.

[CAAC powered-lift airworthiness standards](https://www.caac.gov.cn/XXGK/XXGK/GFXWJ/202602/P020260226344192407264.pdf) · [FAA AC 20-115D](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_20-115D.pdf) · [EASA SC-VTOL](https://www.easa.europa.eu/en/document-library/product-certification-consultations/special-condition-vtol) · [Project engineering gates](../../assurance/gates.csv)
