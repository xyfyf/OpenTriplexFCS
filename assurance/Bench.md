# Proposed baseline for flight control computers, power and hardware-in-the-loop tests

[简体中文](Bench.zh-CN.md)

[Assurance overview](README.md) · [Test matrix](hil_cases.csv) · [Record template](run_record.csv) · [Safety assumptions](Basis.md)

**Status.** All H-series tests remain at the planning stage. No physical tests have run. Inputs come from earlier T6 software and the V0.3 carrier board design documents. The three logical instances share a host, execution history and initialization logic. One host counts as a single fault domain. The new hardware topology, part numbers, interfaces and environmental categories remain open. Use this document for design review and bench preparation with propulsion disabled.

## 1. Proposed responsibilities and power boundaries

| Area | Proposed scope | Reasons to withhold acceptance |
|---|---|---|
| Computing and monitoring | Compare three physical computing channels with a complete purchased platform. Identify processing, monitoring, I/O, clocks, resets, low-voltage supplies and service ports for each channel. Determine whether independent mechanisms can detect and revoke erroneous outputs. | Treating a lockstep pair as two available computing channels, or overlooking a shared monitor, scheduler, reference clock, network endpoint or authorization function for the complete command vector |
| Essential loads | Map high-voltage propulsion power and low-voltage avionics power separately. For each flight control computer (FCC), sensor, network node, crew display, actuator endpoint and monitor, identify sources, protection, conversion, return paths, wiring zones, common cooling and backup endurance. | A common component failure can remove power from all essential loads, or the review omits possible backfeed through service connectors, shields, test instruments or grounds. |
| Communications and control authority | Each path carries verifiable source, session, isolation epoch, sequence, validity window, coordinate frame, units and configuration information. Record physical transmit and receive readback separately from application logs. Define requirements for no decision, restart, late data and rejoining. | Checking the sender alone, assuming all receivers see the same data, or treating a freeze, indefinite hold of previous commands or zeroing every output as universally safe |
| Hardware lifecycle | Require exact orderable part numbers, silicon revisions, errata and dispositions, traceable manufacturing lots and substitution impact assessments for processors, monitors, memory, isolation, power and transceivers. | Inferring airborne suitability solely from automotive or industrial grade, device self-tests, instruction emulation or marketing claims for existing modules |

**Known V0.3 limits.** T6_IO takes a current-limited 24 V laboratory input. Aircraft bus transient and environmental qualification remain outstanding. The nominal TPS3431 supervision interval of 200 ms spans 40 study cycles of 5 ms. Tolerances and reset release behavior also matter. This interval cannot establish detection of one missed frame. Paths A and B share a logical source. Record physical transmission and authorization readback. Keep the earlier carrier board disconnected from aircraft buses, high-voltage propulsion supplies and real actuators. Schematics alone provide no physical board verification.

### Essential load budget

Evaluate each branch along its actual power path for every flight phase and combination of lost sources. Record power and simultaneous peaks at the load first. Refer them back to the source using minimum demonstrated conversion efficiency, wiring losses and auxiliary consumption. Distinguish continuous, pulsed and intermittent essential loads. Use lower bounds on available energy under cold conditions, hot soak, aging and low state of charge.

```text
Source power required(t) = sum[branch load power(t) / minimum path efficiency(t)]
                         + losses outside the efficiency calculation(t)
Phase energy required (Wh) = integral of source power required (W) over time (s) / 3600
Energy margin = minimum available energy under the same fault and environmental conditions
              - phase energy required - allocated reserve
```

Count a shared battery once and avoid double-counting losses along the same path. For each segment, verify transient voltage drop, transfer interruptions, surges, protection selectivity, thermal stability, storage source switching, backfeed and repeated power cycling. A positive energy margin alone says little about instantaneous load capability. Leave voltage tolerances, backup endurance and rated consumption unspecified until aircraft-specific data are available.

## 2. Initial processor candidates

| Candidate | Verified supplier information | Recommendation and board evidence needed |
|---|---|---|
| [TI TMS570LC4357](https://www.ti.com/product/TMS570LC4357) | TI describes dual Cortex-R5F cores in lockstep, error-correcting code (ECC) and self-tests. | Consider for the first in-house bench channel. Check startup self-test duration, memory initialization, ECC diagnostics and latent fault coverage, peripheral errors, compiler ABI, thermal conditions and worst-case execution time. Lockstep produces a single external result. |
| [NXP QorIQ P3041](https://www.nxp.com/products/P3041) | NXP marks the device End of Life and advises against new designs. | Retain e500mc instruction regression and assessment of established platforms. Exclude existing boards from the new production baseline if provenance, spares or rights to certification evidence cannot be secured. Evaluate T208x separately before any substitution. |
| Purchased computing or fly-by-wire platform | The supplier identifies the configuration and limits of applicability. | Obtain reviewable information on processor and partitioning constraints, I/O timing, fault observability, interface tools, development assurance and environmental evidence. Compare all candidates using the same bench fault set. |

[FAA AC 20-193, section 2](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_20-193.pdf) addresses configurations with two or more active cores and at least one hosted application or associated hardware item at item development assurance level (IDAL) A, B or C. Clarify applicability for active cores, lockstep, disabled cores and shared resources in each configuration. Address interference from caches, shared memory, direct memory access (DMA), interrupts and bus contention. Verify the core-disable configuration after selecting a method. Running software on one core alone does not rule out shared-resource interference.

## 3. Interfaces and test articles

| Logical interface | Responsible teams | Inputs to baseline | Main tests |
|---|---|---|---|
| PWR — essential power | Aircraft electrical and FCC hardware | Input envelope, source priority, transfer interruption, startup, undervoltage recovery, fault current and loads to retain | H01 H02 H11 |
| NAV — timing and sensing | Navigation supplier and flight controls | Sampling and arrival times, clock domains, units, frames, latency, accuracy, integrity and loss-of-lock strategy | H04 H05 |
| CAP — propulsion and energy capability | Propulsion and chief engineer | Thrust rate, upper and lower bounds, duration, reaction torque, residual force, tilt state, combined energy limits and revision | H06 H07 H10 |
| CMD — authority and feedback | Flight controls and actuator endpoints | Command epoch, timeout, session reset, readback, limits on mixed execution, rejoin conditions and rejection reasons | H03 H08 H09 |
| HMI — crew interface | Aircraft manufacturer and handling qualities | Mode, failure state, remaining control authority, alert priority, latency and assumptions about crew response | H10 H12 |
| MNT — maintenance | Quality and continuing airworthiness | Approved version list, loading rights, concurrency restrictions, calibration identity, rollback, maintenance domain isolation and record retention | H09 H13 |

Baseline requirements and test plans before board delivery. In the first board-level HIL phase, use an isolated simulator and dummy loads only, with no powered actuation. Use an independent recorder to capture real-time model inputs, physical computer processing and receiver results. In the second phase, add multiple physical computing units, real networks and endpoint simulators, followed by a representative cockpit and crew. Propulsion and environmental qualification require separately qualified facilities, risk assessments, authorized procedures and witness arrangements.

### End-to-end latency and acceptance

Start timing when independent truth data first meet the fault condition. Record sampling, data arrival, diagnosis, authorization, transmission, reception and the simulated load's specified response separately. Determine maximum elapsed latency from the actual event chain, including clock offset, sampling phase and measurement uncertainty. Count the critical path across parallel branches and avoid counting overlapping intervals twice. Allocate limits from aircraft hazards, available clearance, dynamic margins and the risk of incorrect isolation. The V0.8 tests injected 50, 140 and 250 ms delays. The 5 ms cycle is a software study assumption. None of these values establishes a product deadline.

1. Complete the [record template](run_record.csv) before testing. Keep separate records for each test configuration, severe scenario or lot. Mark a test **BLOCKED** if the applicable requirements revision, limits, conditions, timing uncertainty, calibration or approved procedure is missing. Set criteria before seeing the measurements.
2. For complete runs, compare the measured bounds with the allocations. For latency, the corrected worst value plus measurement uncertainty must stay within the upper limit. Subtract uncertainty when checking a minimum capability. The largest sample across repeated normal runs alone cannot establish worst-case execution time. Analyze execution paths and resource interference as well.
3. Stop the acceptance run for an unknown mix of commands, unauthorized reentry, loss of time reference, saturated measurements or unexplained resets. Preserve the complete raw record and follow the bench safety procedure. Document the anomaly ID, affected scope, corrected configuration and regression evidence. Engineering and independent verification teams review these together. Accept a test only when all predefined criteria are met. Airborne release remains subject to a separate product review.
