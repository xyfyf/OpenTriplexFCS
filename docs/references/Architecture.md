# Hardware and software architecture for a passenger eVTOL flight control computer

[Project home](../../README.md) · [简体中文](Architecture.zh-CN.md)

> Background study. Citation IDs are local to this document. Design proposals here do not establish the implementation or validation status of V0.9.

**FCC-ARCH-001 | Concept design review, version 0.1 | 2026-12-15**<br>
**Initial configuration** — Piloted aircraft with six tilting electric propulsion units, wing-borne cruise, 1 pilot and 4 passengers<br>
**Target authorities** — CAAC (China), FAA (United States) and EASA (Europe) | **Intended use** — Aircraft concept selection, supplier requests for quotation, system requirements reviews and preliminary certification discussions

> **Recommended development concept** — Develop three physically separated primary flight control computers, each with a command channel and an independent monitor. Add two backup control channels with a design dissimilar to the primary channels. House each backup in a separate unit for the first prototypes. Distribute command arbitration among the effectors and verify command consistency across the aircraft. The first decision is whether the aircraft retains enough control moment and power, with a viable path to landing, after a failure at the most critical tilt condition. Keep the propulsion layout, tilt mechanisms and power distribution open to change until this is demonstrated.
>
> **Scope of review** — This candidate design supports requirements decomposition and bench testing. Aircraft-specific aerodynamic, structural, load and failure data are unavailable. Safety assessments, physical tests and regulatory reviews remain incomplete. This document provides no basis for release to manufacture or flight, setting flight limitations or claiming compliance in any of the three jurisdictions. References to Joby cover only the publicly documented aircraft configuration. The design makes no assumptions about Joby's internal redundancy architecture.

**Contents** — [Product and certification scope](#scope) · [Certification criteria](#basis) · [Safety objectives](#safety) · [Architecture and arbitration](#arch) · [Hardware](#hw) · [Software and control laws](#sw) · [Real-time budgets](#time) · [Configurations](#variants) · [Development assurance](#da) · [Verification matrix](#test) · [Implementation plan](#plan) · [Primary sources](#sources)

<a id="scope"></a>
## 1 Product definition and initial decisions

### 1.1 Define the mission and the scope of flight control

The FAA's published airworthiness criteria for the Joby JAS4-1 describe an aircraft with 1 pilot, 4 passengers, 6 tilting electric engines, five-bladed propellers, a wing and a V-tail [US2]. The project uses this layout as a reference. The following values and design choices are engineering assumptions that require confirmation against aircraft data.

| Decision | Initial engineering assumption | Work to revisit if the assumption changes |
|---|---|---|
| Mission | Commercial passenger transport within and between cities, including over densely populated areas. Single pilot, initially limited to daylight visual flight. No approval for flight into known icing. | Instrument flight requires additional evidence on navigation, displays, attitude sources, workload and operation after failures. Assess FAA provisions including PL.2701 separately. |
| Mass and speed | Use 2,500 kg as an initial modeling point. The full mass and center-of-gravity envelope remains open. Assume an unpressurized aircraft with VNO and VMO each at or below 250 KCAS. | Reassess performance, diversion after failures, structural design and the scope of certification. The modeling point leaves the maximum takeoff weight open. |
| Propulsion and lift | All-electric propulsion with 6 variable-pitch units, provisionally 3 per side. Measure the tilt angle of each unit. Wing surfaces provide lateral control. The V-tail combines pitch and yaw control. | Mechanical coupling in pairs, shared pitch-control power or shared controllers change the largest set of effectors that could be lost simultaneously. |
| Flight control authority | Full-authority fly-by-wire with no direct mechanical path. The pilot remains in the loop. Functions include stability augmentation, envelope protection, transition management and limited automatic guidance. | Uncrewed or remotely piloted operations require a new concept of operations and safety assessments of the links, ground station and autonomous decision-making. |
| Certification strategy | Provisionally pursue design approval in China while initiating technical discussions with the FAA and EASA. | Confirm the application route, level of involvement, test witnessing and data rights against the State of Design, applicant, bilateral arrangements and products covered by those arrangements. |

**Prepare three aircraft-level diagrams first.** The first locates each propulsor, tilt mechanism and control surface and records its axis, sign convention, dynamic limits and failure positions. The second maps batteries, contactors, DC converters, low-voltage buses and wiring harnesses onto the aircraft zones. The third shows reachable safe landing sites as functions of airspeed, tilt angle, altitude and remaining battery charge. Without all three, computer channel count alone cannot establish controllability after a single failure.

### 1.2 System responsibilities

| Responsible party | Functions and commitments | Evidence required from interfacing systems |
|---|---|---|
| Aircraft and safety teams | Define continued safe flight and landing (CSFL), controlled emergency landing (CEL), critical change of thrust, flight phases and limitations. | Thrust under failure conditions, aerodynamic and structural models, pilot tasks, takeoff and landing sites, routes and energy reserves. |
| Flight control computer (FCC) | Estimate state, interpret pilot intent, compute target forces and moments, allocate commands to effectors and monitor response and control authority. | Estimated actual thrust and its uncertainty, measured tilt and blade pitch, local protection status, available power and how long it can be sustained. |
| Motor and blade-pitch controllers | Accept a single thrust request for each propulsor. Coordinate speed, torque and blade pitch. Handle local protection against overspeed, overcurrent and similar conditions independently. | Thrust request, applicable mode and data age. Define protection entry, exit and response times so two control loops cannot compete for the same variable. |
| Tilt and control surface actuator control electronics (ACE) | Select valid commands, close position and rate loops, and detect jams, disconnection, backdriving and uncommanded motion. | Permitted trajectories, differential limits for adjacent mechanisms, structural loads, mechanical stops and independent feedback of actual output position. |
| Energy management and power distribution | Report instantaneous and continuous power limits by zone, thermal derating, remaining usable energy and advance warning of disconnection. | Battery temperature, degradation, minimum voltage, contactor status, shared cooling dependencies and peak power duration. |
| Cockpit, avionics and recording | Display the active control mode, remaining capability, approaching limits and available actions. Retain records that allow reconstruction of the event sequence. | Independent alert path after display failure, data priorities and time correlation, and evidence that external guidance cannot drive actuators directly. |

<a id="basis"></a>
## 2 Certification bases and differences across jurisdictions

A **criterion** is a requirement in the proposed certification basis. A **means of compliance** is a proposed method that needs acceptance. A **recommendation** is a project engineering decision. Maintain separate applicability and compliance lists for the three authorities, recording revision status, deviations, owners and review findings for each.

### 2.1 Certification routes and applicability

| Jurisdiction | Public references | Project choices and limits |
|---|---|---|
| China | CCAR-21 §21.17(2), AC-21-AA-2026-45, *Airworthiness Standards for Powered-Lift Aircraft*, main text and Annex 1, effective 2026-02-12 [CN1–CN3] | Piloted, all-electric distributed propulsion, vertical takeoff and landing, fixed-wing cruise, unpressurized, maximum takeoff weight ≤5,700 kg, ≤9 passenger seats, VNO and VMO each ≤250 KCAS. Use Section 5 of the main text to assess coverage of novel design features. Agree on special conditions with the authority for any gaps. CPL.2010 requires acceptance of the means of compliance by the authority. |
| United States | Special class under 14 CFR §21.17(b), FAA AC 21.17-4 Section 5.2 and Appendix A [US1] | Battery-powered aircraft with propellers driven by electric engines, maximum gross weight ≤12,500 lb (about 5,670 kg) and ≤6 passenger seats. Target Increased performance under PL.2000. The AC offers one acceptable route. Use Joby's JS4 criteria only as a precedent [US2]. |
| Europe | Project certification basis under EU Part 21, SC-VTOL-02 Issue 2, VTOL.2000, .2005 and applicable MOC [EU1–EU4] | Small, crewed VTOL-capable aircraft (VCA), maximum certified takeoff mass ≤5,700 kg, ≤9 passenger seats, unpressurized, VNO ≤250 KCAS. Planned commercial passenger operations or flights over congested areas call for Category Enhanced, including CSFL. |

**Change of revision in China.** As of the date of this document, CCAR-21-R5 is in force. CCAR-21-R6 has been published and takes effect on **2027-01-01**. At project launch, track differences between the revisions and agree on the applicable revision with CAAC based on the application date and transition provisions [CN1–CN2]. Standards for uncrewed aircraft carrying no people and special conditions issued for other types cannot substitute for this aircraft's certification basis.

**Product limits.** To retain all three routes, aim for a maximum gross weight within 12,500 lb, allowing margin for weighing uncertainty and modifications, and limit passenger seating to 6. An increase to 7–9 passengers requires separate discussion of criteria with the FAA even if the aircraft remains within the Chinese and European seating limits. A pure multicopter lacks fixed-wing cruise and requires reassessment of its classification in China and the United States.

### 2.2 Initial cross-reference for the certification team

Apply the prefixes CPL., PL. and VTOL. to the CAAC, FAA and EASA columns, respectively. Matching numbers identify subjects suitable for joint review. Check each provision and its test conditions separately.

| Subject | CAAC | FAA | EASA | Shared evidence and differences to document separately |
|---|---|---|---|---|
| Critical change of thrust, takeoff and landing | 2000, 2105, 2115, 2120, 2130 | 2000, 2105, 2115, 2120, 2130 | 2005, 2105, 2115, 2120, 2130 | Compute the post-failure trajectory at each evaluation point. For China, demonstrate obstacle clearance in the climb and level flight to the destination or alternate under 2105(e). Cover the requirements before and after the decision point. The United States distinguishes two performance levels. For Europe, demonstrate the ability to reach a vertiport under Enhanced. |
| Controllability, stability and transition | 2135, 2140, 2145 | 2135, 2140, 2145 | 2135, 2140, 2145 | Use six-degree-of-freedom simulation, piloted simulators and flight tests. For China, cover zero wind through the maximum wind limit in multicopter configuration. For the United States, cover winds from any direction from zero to at least 17 kt in thrust-borne flight. For Europe, distinguish operational and limit envelopes and verify conditions from zero wind to the applicable wind limit. |
| Flight controls, trim and awareness of control authority | 2300, 2600, 2605 | 2300, 2600, 2605 | 2300, 2600, 2605 | Evaluate simultaneous limiting conditions, unintended trim operation and pilot awareness. For Europe, also address the MOC for control law validation, common-mode failures and latent failures. |
| Interaction of systems and structures | 2205 | 2205 | 2205 | Analyze thrust steps, asynchronous tilt, surface rates, elastic modes and failure loads. Check structural limits against the control laws. |
| Thrust control and installation | 2400, 2405, 2410, 2425, 2430 | 2400, 2405, 2410, 2425, 2430 | 2400, 2425, 2430, 2445, 2510 | In China and the United States, 2405(b) requires that a single failure or likely combination of failures must not prevent CSFL. Europe reserves 2405 and 2410. Allocate requirements separately under the lift/thrust system and system safety provisions. |
| Equipment, installation and system safety | 2500, 2505, 2510 | 2500, 2505, 2510 | 2500, 2505, 2510 | Provide safety assessments by failure condition. In Europe, 2510(a) explicitly precludes a catastrophic outcome from a single failure, and 2510(c) requires in-service monitoring for Enhanced. |
| Lightning, wiring, HIRF and power | 2515, 2517, 2520, 2525 | 2515, 2520, 2525 | 2515, 2517, 2520, 2525, 2510 | China and Europe address electrical wiring interconnection systems (EWIS) separately in 2517. In China and the United States, 2525(b)(c) cover single-point power loss and continued supply to essential loads after primary power failure. Europe reserves 2525(b)(c) and requires a separate system safety justification. |
| Recording, manuals and continued airworthiness | 2555, 2620, 2625 | 1457, 1459, 2620, 1529 | 2555, 2620, 2625 | Confirm recorder applicability, parameters and power supply separately. Include fault detection intervals, loading procedures and configuration checks in the instructions for continued airworthiness. |

**Two outcomes require separate demonstrations.** Plan for continued flight after a critical change of thrust under CPL.2105(e) and Increased performance. Where the aircraft can no longer provide the required power or thrust, separately demonstrate a controlled emergency landing by glide, autorotation or an equivalent means under CPL.2105(f) and PL.2105(f). Low-altitude hover leaves little potential energy. First analyze independently available residual lift, power and landing areas. High-altitude glide results cannot be extrapolated to all phases of takeoff and landing. CEL cannot satisfy the CSFL requirement for Enhanced.

**Certification boundaries across systems.** Determine whether electric engines and propellers will receive approval with the aircraft or separate certification. For approval with the aircraft, extend the relevant requirements, including 3328 and 3523 in China's Annex 1, Chapters H and I, and the US Appendix A, Subparts I and J, to shared software, power and input signals. In Europe, establish the boundary under VTOL.2400(b) and the specifications accepted for the project. Under either approval route, the aircraft integrator retains responsibility for closed-loop thrust response, erroneous commands, loss of thrust, power allocation and command arbitration.

<a id="safety"></a>
## 3 Allocate safety objectives from aircraft-level failure conditions

### 3.1 Determine consequences before assigning development assurance levels

Use the aircraft functional hazard assessment (AFHA) to establish consequences by flight phase. Follow it with the system FHA, preliminary aircraft and system safety assessments (PASA/PSSA), and final aircraft and system safety assessments (ASA/SSA). In the PSSA, allocate maximum allowable response times, independence requirements, quantitative budgets, fault detection coverage and maintenance intervals together. Include normal operation, incorrect operation, environmental disturbances, maintenance errors and latent failures.

**Planning objectives** follow EASA Enhanced MOC VTOL.2510 §8, Table 1, incorporating the 2026 revisions in MOC-5 Issue 2 [EU3–EU4]. Submit classifications, mission profiles, units and probability methods separately in China and the United States. The table gives planning values for this project. Each authority's actual provisions require separate review.

| Aircraft-level failure condition | Planning ceiling for average probability per flight hour | Function development assurance level (FDAL) | Project action |
|---|---:|---|---|
| Catastrophic | 10⁻⁹ | A | Exclude single failures that could cause this outcome. Address common causes and combinations of failures separately. |
| Hazardous | 10⁻⁷ | B | Assess alerts, pilot reaction time, post-failure handling and workload. |
| Major | 10⁻⁵ | C | Verify degraded functionality, crew actions and conditions for diversion. |

Allocate the ceiling for each catastrophic failure condition among all contributing paths. Assigning 10⁻⁹ to each FCC individually would misallocate this budget. Avoid assigning fictitious random failure rates to systematic software errors. For primary control, monitoring, backup control, output arbitration and their critical dependencies, plan resources on the basis of **functions associated with FDAL A, candidate IDAL A items, Level A software and Level A complex hardware**. Record each final allocation and its rationale. EASA MOC-5's revision to Note A of Table 1 generally rules out reducing assurance levels on the strength of architecture alone. The limited exceptions for Basic do not apply to this Enhanced design.

### 3.2 Preliminary hazards and aircraft-level success criteria

| ID | Failure condition and worst-case scenario | Preliminary classification | Design constraints and success criteria |
|---|---|---|---|
| H01 | Total loss of attitude control in hover or erroneous commands in the same direction to multiple propulsors | Catastrophic | Both the normal and independent backup paths must support physical testing. Exclude all single points that could cause this outcome, including low-voltage buses, clocks and the same erroneous load across multiple units. |
| H02 | Uncommanded tilt of one nacelle during transition induces unrecoverable asymmetric roll | Catastrophic | Independently monitor measured angle and rate. Limit unintended motion. The remaining effectors must restore a controllable trajectory before the aircraft reaches a hazardous boundary. |
| H03 | Loss of one power or cooling group derates multiple propulsors simultaneously, preventing obstacle clearance | Potentially catastrophic | Assess critical change of thrust and remaining range against the worst actual set of losses. Revise physical grouping until the aircraft meets applicable performance requirements. |
| H04 | All three primary computers overestimate airspeed and reduce vertical thrust prematurely | Potentially catastrophic | Provide an independent consistency check on lift and acceleration. Prohibit transition to wing-borne flight based solely on airspeed or a timer. |
| H05 | A network partition causes different control modes or unsynchronized switching on the two sides | Potentially catastrophic | Demonstrate bounds on the maximum discrepancy between endpoints and its duration. Verify net moments and loads while endpoints disagree. |
| H06 | The crew receives no warning as control margins approach exhaustion | Hazardous to catastrophic | Assess each case against the time available to intervene. Automatic protection must handle conditions that develop too quickly for manual intervention. |
| H07 | Correct isolation of one primary computer with all functions and performance retained | Provisionally minor to major | Distinguish the equipment fault from its aircraft-level consequences. Assess reduced redundancy, crew workload and exposure time to a further failure. |
| H08 | Maintenance introduces an incorrect direction, effector identity or configuration package and startup checks incorrectly permit operation | Potentially catastrophic | Independently verify configuration compatibility, physical identity and installation orientation. Perform controlled end-to-end checks after maintenance. |

**Example fault tree.** Analyze H01 separately for total loss of control and for commands that remain present but are erroneous. For loss of control, enumerate shared power failures, common sensor failures, rejection by all arbiters, and simultaneous unavailability of primary and backup control. For erroneous commands, include incorrect requirements, shared models, a common error in the aircraft coordinate transformation, valid but stale data on a link, and incorrect local execution of valid commands. Combine random basic events as independent only where a common-cause analysis supports independence. Simply cubing a failure probability for three identical designs is invalid.

**Latent failure review.** First seek to eliminate combinations where one latent and one evident failure can cause a catastrophic outcome. For unavoidable dual failures where a fault remains latent for more than one flight, submit an individual justification for each deviation under MOC 5 VTOL.2300, pages 10–11 of EASA MOC-5. For Enhanced, the probability of the relevant failure condition given one latent failure must be ≤10⁻⁵/FH. For each evident failure, the sum of the probabilities of the latent failures that combine with it must be ≤1/1000. Use exposure on the last flight of the worst-case inspection interval and also meet the overall safety objective. These conditions apply only to the specific combinations addressed in that passage.

<a id="arch"></a>
## 4 Candidate architecture and decisions at the effectors

### 4.1 Rationale for three primary and two backup channels

| Option | Advantages | Main costs and decision |
|---|---|---|
| Three identical FCCs, each with COM/MON | The three channels support cross-comparison. Individual units are easy to maintain. | A shared control law, erroneous lookup table or common input could cause all three computers to agree on the same error. Retain as a comparison case only. |
| **Three primary FCCs and two dissimilar backup flight controllers (BFCs)** | Allows separate verification of single-unit faults, common-mode failure of the primary system and the minimum functions for safe flight. | Adds two potential units, a second set of control laws and a safety case for transfer of control. Use for the first iron bird. |
| Two groups of dual-channel primary controllers | May reduce aircraft weight and wiring. | No inherent way to settle disagreement between groups. Demonstrate fault localization, treatment of latent failures and protection against incorrect isolation. Retain as an option for weight reduction. |

The three-primary, two-backup arrangement still requires verification. **Five units alone cannot establish five independent paths.** Take redundancy credit in the safety analysis only after demonstrating complete paths through measurement, computation, arbitration and power supply to the generation of forces and moments.

```text
 Redundant pilot inputs        Zoned inertial, air data        Power zone status and
                               and altitude sources            effector measurements
          │                              │                                │
          ├────────────── Independent acquisition and distribution ───────┤
          ▼                              ▼                                ▼
    FCC-A COM/MON                  FCC-B COM/MON                    FCC-C COM/MON
          └──────────── Two physically separate control networks A / B ───┘
                                         │ Primary command vectors and channel health
 Independent inputs → BFC-L ── Link L ───┤
 Independent inputs → BFC-R ── Link R ───┤ Each endpoint receives independently.
                                         ▼ No single central voter.
       Propulsion controllers 1…6  │  Tilt ACE 1…6  │  Control surface ACE 1…N
                    ↓                       ↓                       ↓
           Speed and blade pitch      Actual tilt angle      Actual deflection
                    └── Measured response, protection, margins and selected source ──┘
```

Junctions represent logical interfaces. Place the primary computers in separate compartments. Networks A and B must have no shared switch, power supply or mandatory gateway. The backup links bypass the primary networks, master clock and primary state estimators. BFC-L and BFC-R each obtain independent attitude, pilot input, tilt, energy and necessary airspeed data. Each backup link must reach the full set of effectors needed to maintain safe flight. Assigning L to the left side alone and R to the right side alone would violate that requirement.

### 4.2 Authority to drive the actuators

1. **Primary computation.** Each of the three primary computers produces a complete command vector, including a control cycle number, configuration identifier, mode, source identity, validity period, health bits and vector digest. Copies from one source arriving over A and B count as one vote. Check the plausibility of state data from any other primary computer before using it for synchronization.
2. **Local monitoring.** COM executes the full control laws. MON uses independent samples and a simplified physics model to check timing, moment direction, power, loads, attitude response and differential tilt. An independent hardware gate can inhibit only its own unit's output. It cannot block another primary computer. Detect failures with the gate stuck open or closed.
3. **Normal selection.** Each effector endpoint first checks source, freshness, configuration, status and integrity, then compares vectors for the same cycle. When at least two primary channels agree within tolerance, all endpoints use the same deterministic rule to select the same complete vector from the agreeing set. Taking separate axis medians could assemble an unverified command and is prohibited.
4. **Degraded selection.** If one primary computer is lost and the remaining two agree, continue operating and alert the crew. If only two remain and disagree, a fixed priority cannot establish which one is correct. When the primary channels lack a credible agreeing set or independent monitoring confirms a common error, use the verified mode transition protocol to transfer control to backup.
5. **Backup takeover.** Both backup controllers continuously compute commands in hot standby and track actual state independently. When both are valid and agree, use a deterministic source selection rule. If one has been reliably identified as failed, the remaining channel may take authority only where independent output monitoring and the safety assessment permit it. If both report healthy but disagree, prohibit arbitrary selection. Demonstrate that an additional independent criterion can resolve the disagreement or change the architecture to eliminate this hazardous combination.
6. **Mode consistency.** Endpoints exchange received source sets, selected source, vector digest and mode epoch. Commands take effect within a common window. The protocol must address asymmetric packet loss, a source sending different content to different endpoints, clock drift and reappearance of old frames. For every assumed failure, demonstrate that endpoints execute the same vector or that the magnitude and duration of differences during mixed execution remain safe. A CRC or digest alone cannot establish consistency.
7. **Loss of updates.** Permit brief holds or prediction only where dynamic analysis demonstrates bounded behavior. Then apply the verified response for that effector and flight phase. Setting every output to zero, holding indefinitely or centering every surface cannot serve as a universal safe state. Reject the architecture at review if any foreseeable single failure can leave it without a safe output.

**Detecting common errors.** Each BFC uses independent measurements to predict the motion and safety margins that would result from the primary commands. Each publishes its own evidence of a limit violation, tagged with an epoch number. While the primary channels agree, suspicion from one BFC triggers a recheck only. It cannot inhibit all primary computers. If both independent reports confirm the violation and backup is valid, the endpoints coordinate the transfer under the verified protocol. Include simultaneous false detections by both backups, monitoring blind spots and a latent failure of one backup combined with a common-mode primary failure in T07. Revise the architecture if the recheck exceeds Q01 or cannot discriminate reliably.

**Transfer principles.** Initialize the backup controller's integrator states from measured actuator positions, achieved moments and its own state estimates to limit the transfer transient. As a rule, latch an in-flight transfer until landing. A restarted channel must first observe with its outputs bypassed and cannot automatically reclaim control. Treat transfer of authority and changes in propulsion power as separate logical events to prevent repeated execution of incremental commands at transfer.

**Outstanding risk.** Backup capability must cover every normal mission state where takeover could be required, including intermediate tilt, crosswind, low battery charge and go-around. If the aircraft cannot complete the required safe flight and landing after takeover, expand backup functions, change the mechanical design or narrow the approved envelope. A hover-only backup law cannot cover the proposed operation.


<a id="hw"></a>
## 5 Hardware design and procurement specifications

### 5.1 Proposed implementation of one primary FCC

Design the first generation as a dedicated, conduction-cooled line-replaceable unit (LRU). Each unit contains power conditioning and protection, COM processing, MON monitoring, dual-network interfaces and an independent output inhibit. Use separate prototype boards to verify isolation before deciding whether to consolidate them. The following constraints apply to quotations and prototypes. Component selection remains open.

| Module | Preferred implementation | Design review and procurement acceptance criteria |
|---|---|---|
| COM primary processing | One deterministic execution stream. Prefer a real-time processor with lockstep cores, ECC memory, a memory protection unit (MPU), a floating-point unit and on-chip tightly coupled memory. Use deterministic on-chip memory for critical loops. | Count lockstep cores as one computational channel. Require supplier data on failure modes, errata, startup configuration, memory timing, disabling unused peripherals and revision traceability. |
| MON independent monitoring | A different processor family or independent logic, with its own oscillator, reset and monitored power supply. Use a simple statically scheduled program. Read essential sensors and output feedback independently. | A separate process on the same SoC cannot by itself earn hardware independence credit. Assess common causes arising from shared power, references, requirements and tools. |
| BFC backup | Two separate compact controllers using a processor, compiler toolchain and algorithm implementation different from the primary COM. Use a small cyclic executive, independent watchdog and output limits. | Review each physical law, calibration source and interface shared with the primary system. Identical software in the two backups remains a common-mode concern. |
| Storage and boot | Protected boot region, error-correcting program and data memory, atomic dual-image updates, signed configuration manifests and runtime checks. | Verify recovery from power loss, bit flips, incorrect rollback and mixed hardware revisions. Prohibit erasure or writing of critical regions and automatic upgrade initiation in flight. |
| Input and output | 2 independent primary network ports, each with separate transceivers, current limiting and port isolation. Include direct sensor interfaces, isolated discrete signals and a maintenance interface. | Bound the effects of shared DMA, common reset, common clocks and a single controller saturating both networks. An external short circuit must leave healthy channels operational. |
| FPGA and output gating | Prefer simple hardware amenable to exhaustive verification for final output enable. Where programmable logic is needed, separate acquisition, bus timing enforcement and fault containment. | Justify complexity. Include custom devices, third-party IP, board interfaces, clock domain crossings, timing closure and power-up outputs in the assurance plan. |
| Environment and structure | Conduction cooling, zoned connectors, connector keying, shield terminations, corrosion and condensation protection, and identifiable installation orientation. | Check vibration across the tilt sweep, blade passage frequencies, shock, combined temperature and altitude, and loss of cooling. Automotive qualifications cannot replace evidence for the aircraft installation. |

**Device selection.** Bench-test one path using a Cortex-R-class lockstep processor and another using a safety MCU of a different architecture. Compare them with identical control law workloads, worst-case interrupts, ECC correction and fully loaded networks. Before freezing a part number, obtain technical data for that exact part and silicon revision, lifecycle commitments and review access rights. Exclude suppliers that offer only peak processing figures or a functional safety rating from the final shortlist.

### 5.2 Power domains and installation zones

| Candidate power domain | Normal loads | Failure isolation to verify |
|---|---|---|
| LV-A | FCC-A, primary network A, sensor group A | A short circuit, overvoltage or loss of high-voltage input on side A must leave network B, the other primary computers and the backups unaffected. |
| LV-B | FCC-B, primary network B, sensor group B | Separate high-voltage source, low-voltage converter, fuses, return paths, wiring harnesses, connectors and cooling dependencies from A. |
| LV-C | FCC-C, sensor group C | Provide an independent essential bus and energy storage. After loss of C, A/B retain the necessary measurement and command paths. |
| ESS-L / ESS-R | Respective BFC, backup network, essential sensors and effector receiver channels | Provide independent energy storage and protection. Where crossfeeds exist, block backfeed and propagation of short circuits across domains. Check common causes in the chargers. |
| Propulsion and actuation power | Motors, blade pitch, tilt, control surfaces and essential cooling | For loss of each battery zone, identify the propulsors and mechanisms that would actually be lost or derated together. Ensure adequate remaining power, control and landing capability. |

Assume a 28 VDC low-voltage system initially. The aircraft electrical interface control document (ICD) will define the final voltage range, surges and brief interruptions. **Backup power must cover the functions required for landing. Powering the computers alone while tilt, blade pitch, control surfaces and essential displays all lose power is unacceptable.** Perform a zonal safety analysis for thermal runaway in one zone, smoke and fire, fluid ingress, a broken shared ground and simultaneous opening of contactors.

Calculate backup energy separately for each independent power domain. Integrate the power of all essential loads over time along the most demanding trajectory, then add transient energy and specified reserves. To obtain rated capacity, divide the required usable energy by the product of conversion efficiency, low-temperature availability, end-of-life capacity fraction and allowable depth of discharge. Separately check peak current, wiring losses and protection selectivity. Derive the required supply duration from the time between a failure at the worst location and safe landing, including completion of necessary ground actions.

### 5.3 Sensors and data links

| Information | Initial configuration | Key hazards and detection measures |
|---|---|---|
| Attitude, angular rate and acceleration | 3 primary inertial measurement sets and an independent inertial source for each backup. Compensate for lever arms at each installation location. | Check vibration rectification at common frequencies, thermal drift, shared calibration scripts and reversed installation axes. Cross-check with an independent attitude reference and measured motion. |
| Airspeed, angle of attack and sideslip | 3 zonally separated air data channels. Investigate independent backup aerodynamic measurements or validated alternative observations. | Low-speed propeller flow, tilt interference, blockage and common icing can corrupt multiple channels together. Define measurement validity by aircraft attitude and tilt angle. Groundspeed cannot directly substitute for airspeed. |
| Height above terrain and vertical speed | Dual independent height measurements combined with barometric and inertial vertical estimates. Assess dissimilar sensing for the intended takeoff and landing sites. | Check slopes, roof edges, water, reflections and simultaneous jumps. If height becomes unreliable, disable dependent automatic functions and assess remaining landing options. |
| Pilot controls | Multiple independent position pickups on the main control axes with independent excitation, feeding primary and backup control channels. | Check mechanical jams, shared grounds and incorrect trim. Failure of a single pickup must not produce a full-scale command. |
| Tilt angle, blade pitch, rotational speed and surface deflection | Propose at least two feedback channels per critical axis. Where practical, measure the final output with at least one channel. | A motor shaft encoder alone cannot establish drivetrain integrity. Resolve disagreement between two channels with independent evidence of motion or apply conservative constraints. |
| Position and time | Confine GNSS and external guidance to the navigation layer. Use a local monotonic clock in the inner loop and check it against an independent time base. | Loss of GNSS, a step in time or an invalid external trajectory must leave basic attitude and manual control available. |

**Primary network recommendation.** Use two independent 100 Mbit/s full-duplex switched Ethernet networks with static flow tables, fixed bandwidth allocations, port policing, fixed frame lengths and analyzable worst-case queuing delays. Assess ARINC 664 Part 7 as an implementation option. Use independent fixed-cycle point-to-point differential serial links for backup, with isolated fan-out sized for the number of receivers. The links must have separate output converters. Select the final protocol based on bandwidth, port count, wiring weight, fault containment and device assurance data.

### 5.4 Example of a minimal interface control document (ICD)

Use a right-handed body frame with X forward, Y right and Z down. Positive moments follow the right-hand rule. Internal units are N, N·m, rad, rad/s, W and J. Thrust is a positive scalar along each propulsor's positive thrust axis. A tilt angle of 0 means thrust points vertically upward, and π/2 means it points forward. Calibrate installation offsets, direction of rotation and axis transformations for each unit. Convert angles to degrees only at the display layer.

| Message | Sender → receiver | Prototype update rate | Required fields | Handling invalid data |
|---|---|---:|---|---|
| INERTIAL | Inertial source → primary and backup controllers | 400 Hz | Sample time, reference frame, angular rate, specific force, range and health | Exclude stale sources and increase estimated uncertainty. |
| EFFECTOR_STATE | Effector endpoint → primary and backup controllers | 200 Hz | Measured angle, rate, blade pitch, rotational speed, available thrust range, selected command epoch and protection bits | Constrain the allocator to a conservative capability set. Assess a possible jam where necessary. |
| ENERGY_LIMIT | Energy management → primary and backup controllers | 50 Hz + events | Upper and lower power limits by zone, available peak duration, energy, temperature and contactor status | Use a verified conservative upper limit. Local hardware provides fast current limiting. |
| CONTROL_VECTOR | Each FCC / BFC → each effector endpoint | 200 Hz | Complete vector for one cycle, mode, compatible version set, execution window, source and digest | Exclude invalid copies from the agreeing set and follow Section 4. |
| AUTHORITY | Each effector endpoint ↔ controllers and related endpoints | 200 Hz | Received source set, selected source, mode epoch, transfer acknowledgment and reason for rejection | Activate disagreement monitoring. Demonstrate safe responses before and after timeout. |
| CREW_STATUS | Flight controls → cockpit and recorder | 20 Hz + events | Active mode, control margin, reason for limiting, remaining capability and recommended action | Explicitly flag stale data as invalid. Provide an independent path for critical warnings. |

All critical frames also carry source and destination identifiers, data type, sequence number, session epoch, timestamp, length, status and an end-to-end integrity check. The ICD must specify quantization, byte order, saturation, default values, timeout and recovery thresholds for each field. For critical responses, monitor receipt of the command and actual physical motion separately.

<a id="sw"></a>
## 6 Software architecture and control laws for tilt propulsion

### 6.1 Software boundaries

Use a high-integrity real-time kernel with assurance evidence for the target hardware, or a static cyclic executive, on each primary computer. In the first release, keep entertainment, mission computing and vision inference off the flight control processors. ARINC 653 can inform partitioning. Verify scheduling overhead and memory protection on the actual hardware. If the design introduces integrated modular avionics, define the responsibilities of the platform provider, application developer and integrator, and establish the scope of DO-297/ED-124 separately.

| Software layer | Responsibilities and main outputs | Design constraints |
|---|---|---|
| Startup, board support and drivers | Power-on self-test, memory checks, clocks, power, I/O, data loading and output enable | Inhibit outputs before running checks. An in-flight reset must never automatically trigger ground control surface sweeps or zero recalibration. |
| Data validity and state estimation | Time alignment, isolation of faulty sources, attitude, velocity, altitude, wind and uncertainty estimates | Ensure that input rejection can never cause all three computers to lose every source at once. Use independent residuals to monitor for slow drift and frozen signals. |
| Flight state and control authority | Distinguish ground operation, lift-off, hover, transition to wing-borne flight, wing-borne flight, transition back to hover, approach and go-around | Track flight phase, control law level and control source as three distinct state variables. Define permitted combinations, guard conditions, timeouts and exit rules. |
| Control laws | Pilot command shaping, stability augmentation, trim, envelope protection, commanded resultant force and moments | Accept only bounded targets from external guidance. Define explicit priorities for simultaneous protections. Check for integrator windup and hazardous pilot–aircraft coupling. |
| Control allocation | Convert required forces and moments into thrust, tilt and control surface commands. Report any shortfall. | Bound execution time and recompute the attainable set after a fault. If the solver cannot find a solution, prevent the unverified last iterate from reaching the actuators. |
| Fault detection, isolation and reconfiguration (FDIR) | Fault evidence, confidence in isolation, degradation, reset management, residual capability and crew alerts | Distinguish a localized fault from an unresolved disagreement. Prevent one erroneous source from causing several healthy units to drop out. |
| Monitoring and maintenance | Independent response checks, event logging, startup and periodic self-tests, in-service trend monitoring | A full log, a failed maintenance port or a diagnostic task timeout must never block the control cycle. |

Use a restricted subset of C or reviewed code generated from models. Exclude runtime dynamic allocation, recursion and unbounded waits from the control path. Fix the floating-point mode and define responses to division by zero, NaNs, overflow, accumulated error and out-of-range table lookups. Place scheduling, drivers, math libraries, startup code, compiler options and parameter loading under configuration control. Exclude online learning and unrestricted in-flight changes to control gains from the first generation.

### 6.2 Recommended control laws

- **Hover and low speed.** Stabilize angular rate and attitude in the inner loop. Generate horizontal motion and vertical speed requests in the outer loop according to the pilot control concept. As positioning quality deteriorates, disengage position hold smoothly and preserve predictable manual control. Verify ground effect, crosswinds, wake effects during descent and thrust saturation separately.
- **Transitions in both directions.** Schedule gains continuously with airspeed, dynamic pressure, actual tilt angle and available thrust. Define a feasible corridor, hysteresis and a return path for each direction of transition. Maintain continuity of trim, reference attitude, integrator states and stick response through each change.
- **Wing-borne cruise.** Use aerodynamic surfaces as the primary source of control moments, with bounded differential thrust as a supplement. Address V-tail mixer saturation, stall protection, gust loads and asymmetric thrust bias. Stop, feather or restart propellers only within the approved envelope.
- **Dissimilar backup.** Use independently implemented piecewise gain schedules, direct state feedback and a finite set of preverified allocation tables for essential attitude, speed, energy and transition functions. Omit nonessential flight path automation. Preserve the basic control directions, cues and behavior pilots expect from the primary system.

### 6.3 Attainable forces and moments after a failure

For every combination of aerodynamic state, mass, center of gravity (CG), power and failure condition, account for each propulsor's actual position, thrust direction and reaction torque, the effects of slipstream on lifting surfaces, control effectiveness and dynamic delays. Develop a nonlinear model first, then linearize it at the current operating point. The local incremental model is

```text
w = [Fx, Fy, Fz, Mx, My, Mz]ᵀ
Δw ≈ B(x, actual tilt angles, health state) · Δu
u = [T1…T6, control surface deflections, permitted slow tilt targets]
Contribution of propulsor i = [Ti · di,  ri × (Ti · di) + reaction torque vector]
```

Here, ri points from the current CG to the propulsor, and di is the measured thrust direction. In hover, independent instantaneous control of all six components is generally infeasible. Identify the controlled subspace for each flight phase. **A slow tilt mechanism cannot supply an immediate attitude control moment.**

For the initial primary control law, consider bounded, constrained allocation that minimizes weighted force and moment errors while penalizing rapid command changes. Apply per-propulsor constraints on thrust, speed, blade pitch and rates, as well as limits on structural loads, differential tilt, power per battery pack and temperature. Retain the fixed bias moment of a jammed mechanism. Simply deleting its column would lose that contribution. Verify a deterministic fallback when the allocator reaches its iteration limit, the matrix is ill-conditioned or the request is infeasible. Return the residual error to the integrators, the protection functions and the cockpit.

**Acceptance criterion.** Determine the attainable boundary in every required control direction. After allowing for model error, gusts, detection delay and dynamic tracking losses, the aircraft must still meet the handling and performance requirements for that state. Full matrix rank gives only local information. If the worst case lacks roll authority or climb power, first revisit propulsor moment arms, sizing, system segregation, control surface effectiveness or the operating envelope. Software cannot restore missing physical capability.

**Order-of-magnitude screening calculation.** Assume a mass of 2,500 kg with six equal vertical thrust contributions in stationary hover. Initially neglect propeller–wing interference, airframe download and trim. Total thrust is about 24.52 kN, or 4.09 kN per propulsor. After one propulsor fails, the remaining five must average at least 4.90 kN each, an increase of 20%. For equal disk areas, ideal induced power in hover scales with thrust to the power of 3/2. Each remaining propulsor would require about 31.5% more induced power. The five together would require about 9.5% more than the original six. If loss of a single power domain stops two propulsors, the remaining four must each average at least 6.13 kN, an increase of about 83.7% in induced power per propulsor.

These averages provide a preliminary lower bound for ideal hover only. They establish neither a motor power rating nor compliance after a failure. Loss of an outboard unit also introduces an unbalanced moment. Counteracting it may drive the demand on some of the remaining units far above the average. For equipment selection, use measured thrust-stand power maps, thermal time limits, CG positions and climb requirements to verify how long the remaining units can sustain the required performance.

### 6.4 Example of a tilt jam on the left outboard propulsor

| Stage | Control system response | Data needed for review |
|---|---|---|
| Before entering transition | Confirm at least one verified recovery trajectory would remain available after a failure during transition. Check sustained power, climb capability and diversion sites. | CG, density altitude, wind, remaining energy, actual tilt angles and margin on each axis |
| Detect failure to track | Cross-check command versus position, independent position feedback, rate of change, current and aircraft response. First limit any further increase in differential tilt. | False alarm rate, test excitation, filter delay, consequences of incorrect isolation and time to isolate |
| Confirm mechanical jam | Hold the failed axis at its measured geometry in the model, estimate available thrust and update aircraft-wide allocation. Use loads and attainability analysis to decide whether the opposite side should hold or continue moving. | Position uncertainty, maximum bias moment, remaining power, attitude error and wing loads |
| Choose a recovery path | Compare the feasibility of returning to low speed, continuing to wing-borne flight or diverting in an intermediate configuration. Execute a previously verified branch. | Minimum altitude, margins, required energy and destination landing site for each branch. A single airspeed threshold is insufficient. |
| Inform the crew and follow up | Indicate the active mode, available actions, restricted directions and diversion requirements. Latch and record the fault. | Pilot comprehension and response time, go-around feasibility, maintenance troubleshooting and conditions for return to service |

<a id="time"></a>
## 7 Prototype budgets and calculations

These values are **initial allocations** for comparing processors, networks and test equipment. Aircraft dynamics, stability margins, system safety assessment and worst-case tests on the target board must determine the final cycle times, filtering, response limits and margins.

### 7.1 Processor timing and data age

| Task | Target rate | First measurements |
|---|---:|---|
| Inertial acquisition and input integrity checks | 400 Hz | Sample alignment, input jitter, peak interrupt load and dropped frames |
| Primary state prediction, rate control, allocation, monitoring and output | 200 Hz | Worst-case path through a 5 ms main frame, including fault reconfiguration, inhibition and output readback |
| Outer attitude and velocity loops | 50–100 Hz | Scheduling phase, hysteresis, age of data exchanged between rates and mode changes |
| Energy, margin and transition planning | 20–50 Hz | Handle rapid power limiting events through a separate, bounded high-priority path |
| Self-tests and logging | 1–20 Hz plus events | Slice the work into bounded intervals and limit bus, storage and CPU use |

**Prototype computing budget.** In each 5 ms main frame, initially allocate 0.50 ms to acquisition and alignment, 0.75 ms to estimation, 0.45 ms to control laws, 0.70 ms to allocation, 0.55 ms to diagnostics and output, and 0.55 ms to system tasks and slices of low-rate work. This totals 3.50 ms and leaves 1.50 ms. Prepare separate budgets for MON and BFC. Analyze worst-case execution time (WCET) and schedulability at peak task coincidence and for all changeover modes. Average CPU utilization cannot establish acceptance.

**End-to-end example.** From an inertial sample to acceptance of the corresponding command at the actuator endpoint, provisionally allow 1.0 ms for acquisition and input transfer, up to 5.0 ms waiting for the scheduled phase, 3.5 ms for processing and 1.5 ms for downstream transfer and selection. This totals 11.0 ms. An external event may wait up to another 2.5 ms for the first sample. Account separately for sensor filtering, actuator time to deliver the required moment and aircraft response. An 11 ms pure delay at 5 Hz adds about 19.8° of phase lag by itself. Include it in the stability analysis of the complete loop.

### 7.2 Fault response and network capacity

Evaluate the following inequality for each hazard and operating point. Use consistent measurement boundaries and count overlapping intervals only once.

```text
T_detection + T_confirmation_and_isolation + T_mode_coordination
    + T_new_command_delivery + T_effector_response + T_uncertainty_margin
    < shortest time from fault onset to the boundary of recoverability
```

Derive the allowable time from worst-case open-loop divergence, attitude excursion and altitude loss, differential tilt, load exceedances, remaining energy and obstacle clearance. Sweep added delays to identify the critical value, then allocate time to individual modules. Set separate detection limits for uncommanded tilt during transition and slow drift of one airspeed source in cruise.

**Network example.** Suppose the bottleneck port on each primary network receives 3 complete primary command frames of 256 B each and 16 actuator status frames of 128 B each per cycle at 200 cycles per second. The load per network is approximately (3×256 + 16×128)×8×200 = 4.5056 Mbit/s. The assumed frame sizes include link overhead. This estimate covers only those two traffic types. Add sensor traffic, arbitration acknowledgments, synchronization, duplicates and event bursts. Each network must carry the full load. Check worst-case latency port by port, including switch queuing, simultaneous bursts and loss of one network.

**Mass and power budgets.** For prototype quotations, specify ≤2.0 kg and ≤35 W per primary computer and ≤1.0 kg and ≤15 W per backup computer. The five computers alone total 8 kg and 135 W at those limits. Budget separately for switches, sensors, connectors, harnesses, mounts, power supplies and thermal management. If the design exceeds its budget, first confirm power consumption, environmental conditions and functional boundaries. Then assess the loss of segregation that equipment consolidation would entail.

<a id="variants"></a>
## 8 A common platform with separate aircraft configurations

**Product strategy.** Share a hardware platform, controlled interfaces and verification tools. Release the software and configuration data separately for each aircraft type. Allow only one approved combination of hardware, software, parameters and installation on any individual aircraft. Keep in-flight transitions on a tilt aircraft separate from changes to the approved aircraft type configuration.

| Capability | Six tilting propulsors (T6), first release | Lift plus cruise (L+C) | Pure multirotor (MR) | Tiltwing (TW) |
|---|---|---|---|---|
| Dominant dynamics | Continuously changing thrust vectors and propeller–wing interaction | Separate lift rotors and cruise propulsion | Powered lift throughout flight with high sustained energy demand | Large changes in projected wing area and hinge moments |
| Distinctive control issues | Single-axis jams, asymmetry and the transition corridor | Lift rotor unloading, shutdown, restart failure and go-around | Attitude margin after thrust loss, descent and landing with low energy | Shared tilt mechanism, loads, flow separation over the wing and stall |
| Candidates for reuse credit | Initial platform evidence | I/O, static scheduling, data validation and some estimation algorithms | Hardware, communications, tools and diagnostic framework | Hardware, communications and some tilt monitoring requirements |
| Matters requiring fresh substantiation | Complete aircraft and installation | Transition conditions, restart envelope, energy, FHA, degradation and flight tests | Category applicability in all three jurisdictions, post-failure performance and the entire control envelope | Aeroelasticity, whole-wing jams, wing loads and transition safety |

**Recommended second configuration.** Develop L+C next. Reuse fixed-wing cruise and transition test methods where appropriate. Demonstrate that common code can accommodate different rotor start and stop sequences, propulsion roles and numbers of effectors. A pure multirotor involves larger changes to product positioning and the certification path, so a separate program would be prudent.

### 8.1 Configuration management rules

- **Common platform.** Manage drivers, scheduling, communications, health monitoring mechanisms, event logging, hardware abstraction and the test framework together. For every reused item, record its assumptions, applicable processor revisions, timing and memory budgets, known issues and available evidence.
- **Aircraft type.** Manage aerodynamic models, pilot control concepts, control laws, allocation, tilt or start and stop management, failure state machines, alerts and limitations separately for each type. Fix the build target and avoid loading aircraft-specific plug-ins dynamically at runtime.
- **Data.** Control geometry, rotation directions, control effectiveness, gain schedules, operating envelopes, fault tables and local limits as parameter data. Manage behavior-affecting airborne data as applicable DO-178C parameter data items or under an agreed process. Verify generation, ranges, relationships among parameters, interpretation on the target and loading results.
- **Installation release.** For each unit, cross-check the aircraft serial number, installation station, hardware part number, bootloader, application, programmable logic image, parameter package and effector firmware. Reject dispatch if the configuration is for the wrong aircraft type, even when the signature is valid. For an in-flight discrepancy, follow the established degradation path and avoid disabling outputs across the entire aircraft.

**Independent verification.** A single geometry table must never be the sole basis for expected responses in the simulator, monitor and FCC. An independent team should check axis directions and moment signs against physical measurements and independent aerodynamic data, then verify each unit on a controlled test bench. Even reversing one rotor's direction requires reassessment of reaction torque, allocation after failure, latency and fault tests.

<a id="da"></a>
## 9 Software and hardware development assurance and compliance data

### 9.1 Proposed standards and differences among jurisdictions

| Workstream | Proposed approach | Review priorities |
|---|---|---|
| Aircraft and system development | SAE ARP4754B / EUROCAE ED-79B, with a separate objective-by-objective mapping to ARP4754A | EASA MOC-5 introduces the newer edition. FAA AC 20-174 explicitly recognizes ARP4754A [US3]. Explain the differences and obtain acceptance for revision B on this project. Agree on each objective in China under CPL.2010. |
| Safety assessment | ARP4761A / ED-135, supplemented by applicable ED-334 provisions for common mode analysis of lift/thrust systems | Distinguish aircraft and system levels, qualitative and quantitative analyses, and random and systematic failures. Assess thrust, energy and flight control together using FTA, FMEA, common cause and zonal analyses. |
| Airborne software | DO-178C / ED-12C, FAA AC 20-115D and the EASA AMC 20-115 series [US4, EU4–EU5] | Cover the entire life cycle, including supplier code, board support packages, runtime libraries, startup code and parameter data. Meet independence objectives for the applicable level. |
| Airborne electronic hardware | DO-254 / ED-80, FAA AC 20-152A and the EASA AMC 20-152 series [US5, EU4–EU5] | Address custom devices and intellectual property (IP) cores, complex commercial devices, board design, installations and interfaces. Document the verification basis for simple and complex classifications. |
| Multicore processors and shared resources | FAA AC 20-193 and EASA AMC 20-193 [US6, EU4] | Assess active cores, lockstep modes and other bus masters as applicable. Identify interference involving caches, interconnects, DMA, memory and I/O. Measure worst-case resource contention. |
| Models and tools | Assess DO-331 and DO-330 according to intended use. Consider DO-333 for formal methods and DO-332 for object-oriented technology. | Determine qualification needs from independent verification of tool outputs and any reduction in other verification activities. Generated code must still satisfy applicable objectives. |
| Environmental compliance | DO-160G / ED-14G as initial candidates, with revisions and section categories confirmed for the project | Derive categories and test levels from the installation environment. Address equipment qualification separately from aircraft-level lightning, HIRF, wiring and power verification. |
| Information security | Consider the DO-326A / ED-202A, DO-356A / ED-203A and DO-355 / ED-204 series. Check applicable revisions at project launch. | Assess risks from external data, loaders, maintenance ports, the supply chain and ongoing updates. Coordinate the security assessment with the flight safety assessment. |

**Revision control.** Use the EASA Easy Access Rules compilation (2024-10) alongside the 2026-11-05 release of MOC-5 SC-VTOL Issue 2. Check in particular the updates to MOC 2 and MOC 5 VTOL.2300 and MOC VTOL.2510 [EU2–EU4]. Obtain controlled full-text copies of all proposed industry standards. Record editions, applicable objectives, deviations and authority feedback in the certification plan.

### 9.2 Software and hardware deliverables

| Phase | Software lead | Hardware lead | Systems and certification leads |
|---|---|---|---|
| Planning | Plan for Software Aspects of Certification (PSAC), development, verification, configuration management and quality plans, requirements, design and coding standards | Plan for Hardware Aspects of Certification (PHAC), design and verification plans, configuration management and process assurance plans, device classification register | Certification plan, lists of provisions for the three jurisdictions, system development and safety plans, supplier responsibility matrix |
| Requirements and design | High- and low-level requirements, architecture, model and code traceability, feedback of derived requirements, runtime and resource constraints | Hardware requirements, schematics, board layout and routing, component data, programmable logic design, fault isolation and tolerance | System requirements, ICD, AFHA, PSSA, common cause analysis, installation and configuration baselines |
| Verification | Requirements-based tests, robustness, target and integration tests, structural coverage, coupling and object code analyses | Requirements verification, tolerance limits, power, timing, reset, fault injection, environmental qualification and production tests | Conformity records for the test configuration, aircraft integration, handling qualities, flight under failure conditions and human factors evidence |
| Completion | Software Configuration Index (SCI), life cycle environment configuration records, Software Accomplishment Summary (SAS) and problem reports | Hardware Configuration Index (HCI), Hardware Accomplishment Summary (HAS), test records and deviation closure records | SSA/ASA, compliance checklist, flight manual, continuing airworthiness data, release limitations and in-service monitoring plan |

**Level A software priorities.** Use requirements-based tests for normal and robustness cases. Analyze statement, decision and modified condition/decision coverage (MC/DC), data coupling and control coupling. Perform applicable additional verification on compiler-generated object code structures that cannot be traced directly to source. Distinguish dead code from deactivated code and resolve every uncovered structure. Independent algorithm validation, piloted simulation and flight evidence are also needed to establish that the control laws perform correctly on actual flight tasks [EU3].

**Hardware priorities.** Marketing literature cannot establish assurance credit for processors or FPGAs. Obtain a list of the functions used in each commercial off-the-shelf (COTS) device, errata and verified workarounds, configuration locking details and endurance data. For custom logic, provide bidirectional traceability and verify boundary values, abnormal timing, clock domain crossings and reset release. During fault injection, demonstrate the behavior of actual output pins and drivers. Internal flags alone are insufficient.

### 9.3 Installation environment, maintenance and in-service monitoring

1. **Environmental matrix.** Select applicable tests for each installation zone. Cover temperature and altitude, temperature variation, humidity, shock, vibration, waterproofness, fluid susceptibility, power input, voltage spikes, conducted susceptibility, induced signals, radio frequency susceptibility and emissions, lightning-induced transients and electrostatic discharge. Pay particular attention to high-voltage inverter switching, simultaneous speed changes on all six propulsors and full travel of the tilt harnesses.
2. **Information security boundaries.** Segregate maintenance and flight control networks. Require authorization, signature, compatibility and readback checks for ground loading. Support recovery after power loss and authorized rollback. Allow maintenance writes only in a verified ground maintenance state. Prevent external guidance and recording ports from writing control variables beyond their authority. Handle key expiration without disabling control functions in flight.
3. **Recording and event reconstruction.** Under VTOL.2555, plan for an approved recorder with at least 5 hours of accurate recording. Check the applicable Chinese and US provisions separately. Include original timestamps, source selection, input quality, mode epochs, allocation residuals, actual response and power status in engineering records. Onboard maintenance logs cannot substitute for a compliant recorder.
4. **Continuing airworthiness.** Link monitoring to hazards. Track primary and backup disagreement, incorrect fault isolation, watchdog events, intermittent frame losses, angle drift, actuator lag and power derating. Define procedures for event reporting, trend review, temporary limitations and modifications. Include the routine checks, intervals and necessary restrictions assumed in the safety analyses in the applicable continuing airworthiness data. The conservative initial assumption prohibits dispatch with a known fault in critical redundancy. Any relaxation requires separate assessment and approval.

<a id="test"></a>
## 10 Verification and requirements traceability

### 10.1 Verification sequence and test configurations

| Phase | Verification scope | Evidence needed to proceed |
|---|---|---|
| Model-in-the-loop (MIL) | Nonlinear six-degree-of-freedom dynamics, propeller–wing coupling, ground effect at takeoff and landing, wind fields, structural modes, energy and thermal models, actuator and sensor faults | Use wind tunnel, bench or independent data to support the model's domain of validity. Identify extrapolation regions and uncertainties. Screen out physically infeasible layouts first. |
| Software-in-the-loop (SIL) | Primary and backup algorithms, mode combinations, parameter limits, fault timing, numerical anomalies, repeatability and comparison with independent reference results | Establish expected results independently from the requirements. Explain each discrepancy and plan coverage for all critical states and transitions. |
| Target boards and hardware-in-the-loop (HIL) | Three physical primary computers and two physical backup computers, actual networks, representative actuator endpoints, clock faults, power loss, corrupt packets, resets and maximum load | Provide traceable records of worst-case latency, changeover histories, fault isolation and unexpected outputs. Account for model and measurement errors in the acceptance criteria. |
| Iron bird and propulsion test stands | Actual wiring harnesses, power distribution, tilt and variable pitch, control surface loads, inverters, energy limits and electromechanical coupling | Demonstrate physical response, power protection selectivity, thermal stability and isolation against common causes. Validate the thrust response model against measurements. |
| Piloted simulation and compliance tests | Crew tasks, alert priorities, aborted transitions, go-arounds and diversions. Expand the flight test envelope progressively under the approved plan. | Demonstrate test article conformity, review risks, obtain the necessary approvals for procedures and abort criteria, and trace results to the applicable provisions. |

Address high-risk failure combinations first through analysis, simulators, HIL and the iron bird. The certification and flight test teams select actual flight test content based on risk and the approved test plan. All fault injections below are **proposals for ground verification**.

### 10.2 Initial compliance traceability examples

All requirements in this table are proposals and await verification. Review and freeze the quantitative values for Q01–Q05 before the corresponding formal tests begin.

| Requirement and source | Verifiable system requirement | Test and injection method | Evidence for acceptance |
|---|---|---|---|
| R01 · H01 · 2510, 2300 in all three jurisdictions | Sustained incorrect output or sudden shutdown of any one primary computer must cause no unacceptable control disturbance. | T01. At different phases, inject loss of communication, frozen data and erroneous commands with valid checksums. | Actuator endpoint source selection, mode, aircraft response and loads remain within Q01/Q02 throughout. |
| R02 · H02 · 2135, 2205, 2300 | Bring jammed and uncommanded tilt under control within the allowable time. Preserve the required flight path capability after the failure. | T02. Inject a mechanical jam, transmission disconnect, angle drift and uncommanded motion on each axis in turn. | Measured time from detection to moment onset meets Q01. Angle difference, loads and attainable paths meet Q02/Q03. |
| R03 · H03 · 2405 in China and the US, 2425/2510 in Europe | The aircraft must retain the required flight and landing capability after loss of any single power domain or shared resource. | T03. Combine zonal power loss, contactor opening or shared cooling derating with worst-case low charge. | Actual available thrust, flight path, remaining energy and continued supply to essential loads meet Q03. |
| R04 · H04 · 2135, 2300 | A consistently high airspeed indication across sources must never be sufficient by itself to trigger premature unloading. | T04. Inject common airspeed bias, slipstream effects, freezing and a sudden reduction in available sources. | The independent lift check operates, holding or exiting transition remains safe and the effects of incorrect isolation have been assessed. |
| R05 · H05 · 2510 in all three jurisdictions | Repeated frames from one source must add no votes. A network partition must cause no hazardous command divergence. | T05. Exercise replay, out-of-order delivery, asymmetric links, clock steps and different vectors from the same source. | Synchronized measurements at all endpoints show that execution discrepancies and their duration meet Q04. Protocol state analysis finds no hazardous deadlock. |
| R06 · H06 · 2300, 2600, 2605 | Inform the crew of control margins and restricted directions while effective action is still possible. | T06. Simulate a crosswind, simultaneous power and control surface saturation, and a concurrent display failure. | Record the distribution of time from cue to action, incorrect actions and task outcomes. Demonstrate compliance with Q05. |
| R07 · H01/H07 · 2510 | During a common failure of the primary system, the backup must retain control throughout the required envelope. | T07. Exercise consistent errors across all three primary computers, false monitor trips, a latent fault on one backup side and an in-flight restart in simulation. | Record independent monitor coverage, consequences of erroneous takeover, the transfer transient and landing results. |
| R08 · H08 · 2500, 2505 | Prevent dispatch with any incompatible installation combination. | T08. Swap left and right stations, mix parameter revisions, interrupt loading and use a valid signature with the wrong part number. | Detect incompatible combinations, control recovery and complete independent direction and actual movement checks. |
| R09 · H01/H03 · 2515, 2520, 2525 | Preserve required aircraft-level functions under external electromagnetic and power disturbances. | T09. Conduct integrated tests covering power, indirect lightning effects, HIRF and inverters according to the installation categories. | Records of functional continuity, recovery times, erroneous outputs and simultaneous resets meet applicable provisions. |
| R10 · H03 · 2105(f) in China and the US | Demonstrate controlled emergency landing capability in applicable scenarios where the required power can no longer be sustained. | T10. Evaluate equivalent landing trajectories and touchdown areas across a grid of altitudes, speeds and tilt angles. | Produce a separate CEL capability map and limitations list. Review them separately from the CSFL mission. |

### 10.3 Five quantitative questions requiring aircraft data

| ID | Criteria to freeze | Estimation and verification method | Responsible teams |
|---|---|---|---|
| Q01 | Allowable fault response time and latency jitter for each hazardous condition | Sweep nonlinear simulations to the boundary of recoverability, account for model error and the slowest actuator, then measure worst-case timing. | Flight dynamics and real-time software |
| Q02 | Attitude, angular rate, altitude loss, loads, differential tilt and minimum control margin | Derive limits from structural constraints, obstacles, handling qualities and pilot tasks. Confirm through integrated simulation and iron bird testing. | Aircraft design, structures and flight controls |
| Q03 | Minimum climb performance, available power, supply endurance and landing reserve for each fault containment region | Cover weight, CG, temperature, altitude, battery life and the least favorable diversion site. Use measured efficiency maps. | Performance and energy |
| Q04 | Allowable command deviation and changeover time skew across actuator endpoints, and maximum data age | Translate asynchronous command application into transient resultant forces and moments. Measure at every port and account for clock errors. | Avionics networks and actuation |
| Q05 | Alert thresholds, minimum time for effective action and task completion criteria | Use representative pilots to complete simulated tasks at worst-case workload, including false alerts and degraded modes. | Human factors and flight test |

**Example trace.** CPL.2135(c) → H02 → R02 → measured tilt angle and differential monitoring requirements → ACE position acquisition, FCC reallocation and independent MON limits → T02 → comparison of measured histories with Q01/Q02/Q03 → updates to the SSA, flight manual and maintenance requirements. Record the revision, owner, reviewer and outstanding issues at every step.

<a id="plan"></a>
## 11 Implementation sequence and architecture review criteria

### 11.1 Proposed first 90 days

This proof-of-concept plan assumes that basic aircraft and propulsion data are already available. Manage supplier lead times, test facilities and authority schedules separately. The plan cannot predict the certification date.

| Period | Responsible teams | Deliverables and decisions |
|---|---|---|
| Days 1–15 | Aircraft design, performance, certification and safety | Concept of operations, draft certification bases for the three jurisdictions, aircraft interface boundaries, mass and CG, propulsor geometry, energy segregation diagram and initial AFHA. List questions for the authorities. |
| Days 16–35 | Aerodynamics, propulsion, structures and flight controls | Six-degree-of-freedom and power models, attainable moment maps, list of critical changes in power or thrust, and transition and diversion corridors. If loss of one zone leaves no feasible solution, revise the aircraft design first. |
| Days 36–60 | Avionics, hardware, software and actuation | Evaluation boards for two processor families, a minimal primary and backup closed loop, a distributed arbitration state machine, network load analysis, ICD, draft PSSA and outlines for the PSAC and PHAC. |
| Days 61–90 | Integration, independent verification, human factors and certification | Demonstrate high-risk scenarios in SIL/HIL. Identify all simulated elements where physical hardware is unavailable. Report worst cases, open issues, gaps in component evidence and recommendations for the preliminary design review. |

### 11.2 Development and procurement priorities

- **Retain design authority.** Prioritize aircraft dynamics, control laws and allocation, mode management, primary and backup arbitration, safety analysis, interface data, independent simulation and the fault test library. When suppliers implement these functions, ensure the type certificate applicant retains review and continuing maintenance rights.
- **Evaluate external suppliers first.** Consider commercial real-time kernels, processors and board support, suitable sensors, switches, power modules, actuators and test facilities. Request target configurations, usage limitations, test evidence, problem reports, change notification arrangements and long-term supply plans in requests for quotation.
- **Initial test assets.** Obtain a multinode real-time simulation platform with a common recording time base, a network fault injector, programmable multichannel power supplies, a load rig for the actual tilt actuator, a propulsor thrust and power test stand, and interchangeable cockpit control and alert interfaces.

### 11.3 Four decisions for management

1. **Focus the first release on T6.** Preserve platform interfaces for multiple configurations and develop the initial compliance evidence for one piloted aircraft type.
2. **Authorize verification of three primary and two backup computers.** Defer the production hardware baseline and final number of flight control channels until the team resolves post-failure moment and energy margins, primary and backup independence, divergent arbitration decisions and worst-case timing.
3. **Define three reasons to reject the architecture.** Return to aircraft design if a foreseeable single failure leads to an unrecoverable state, if the assessment treats common failures of primary and backup systems as independent, or if actuator endpoints can disagree without a safe upper bound on the consequences.
4. **Set priorities for the first certification meeting.** Establish each jurisdiction's applicable provisions, the set of critical changes in power or thrust, CSFL/CEL scenarios, development assurance revisions, treatment of common mode failures across primary and backup systems, distributed arbitration method and potential verification credit for simulation. Maintain decisions and open items separately for each jurisdiction.

<a id="sources"></a>
## 12 Official sources and where to check them

This edition draws on the public sources below. Citations identify documents and provisions. At project launch, retain controlled copies, download dates, file checksums and a register of applicable revisions. References to industry standards identify candidate methods. An objective-by-objective review of their full texts remains outstanding.

### Civil Aviation Administration of China

- **CN1** [CCAR-21-R5, Ministry of Transport decision amending the regulations on certification of civil aviation products and parts](https://www.caac.gov.cn/XXGK/XXGK/MHGZ/202403/t20240313_223201.html).
- **CN2** [CCAR-21-R6 amendment decision and republished text](https://www.caac.gov.cn/XXGK/XXGK/MHGZ/202612/t20261201_232155.html). See the effective date and §21.17.
- **CN3** [AC-21-AA-2026-45, Airworthiness Standards for Powered-Lift Aircraft, publication page](https://www.caac.gov.cn/XXGK/XXGK/GFXWJ/202602/t20260226_230118.html) · [Official PDF](https://www.caac.gov.cn/XXGK/XXGK/GFXWJ/202602/P020260226344192407264.pdf). See sections 1, 5 and 6 of the main text and Attachment 1, particularly CPL.2000, 2005, 2010, 2105, 2135, 2300, 2405, 2510, 2517, 2525, 3328 and 3523.

### US Federal Aviation Administration and Federal Register

- **US1** [FAA AC 21.17-4, Type Certification—Powered-lift](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_21.17-4.pdf). See sections 1, 5 and 6 and Appendix A. For the procedural basis, see [14 CFR §21.17, official annual edition (2025)](https://www.govinfo.gov/content/pkg/CFR-2025-title14-vol1/pdf/CFR-2025-title14-vol1-sec21-17.pdf). Confirm the current revision when applying.
- **US2** [Final special class airworthiness criteria for Joby Aero, Inc. Model JAS4-1 Powered-Lift](https://www.govinfo.gov/content/pkg/FR-2024-03-08/pdf/2024-04690.pdf), 2024-03-08, FR Doc. 2024-04690. Used for public configuration details and the aircraft-specific precedent.
- **US3** [FAA AC 20-174, Development of Civil Aircraft and Systems](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_20-174.pdf). Check the guidance on using ARP4754A.
- **US4** [FAA AC 20-115D, airborne software development assurance](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_20-115D.pdf).
- **US5** [FAA AC 20-152A, airborne electronic hardware development assurance](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_20-152A.pdf).
- **US6** [FAA AC 20-193, Use of Multi-Core Processors](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_20-193.pdf). See section 2 on applicability in particular.

### European Union Aviation Safety Agency

- **EU1** [EASA SC-VTOL-02 Issue 2](https://www.easa.europa.eu/en/downloads/139946/en). Review VTOL.2000, 2005, 2135, 2300, 2400, 2425, 2445, 2510, 2517, 2525 and 2555 in particular.
- **EU2** [EASA Special Condition VTOL and official list of MOC publications](https://www.easa.europa.eu/en/document-library/product-certification-consultations/special-condition-vtol) · [Easy Access Rules for small-category VCA](https://www.easa.europa.eu/en/document-library/easy-access-rules/easy-access-rules-small-category-vca). Distinguish consultation drafts, redlines and final versions in the list.
- **EU3** [MOC SC-VTOL Issue 2](https://www.easa.europa.eu/en/downloads/127717/en), 2021-05-12. See MOC 3 and MOC 4 VTOL.2300 and MOC VTOL.2510 §8, Table 1. Apply subsequent amendments alongside this edition.
- **EU4** [MOC-5 SC-VTOL Issue 2, final edition](https://www.easa.europa.eu/en/downloads/144425/en), 2026-11-05. Pages 10–11 address latent failures in fly-by-wire systems. Page 19 begins the updates to MOC VTOL.2510. Page 22 discusses safety objectives and level allocation.
- **EU5** [EASA AMC-20 compilation](https://www.easa.europa.eu/en/document-library/easy-access-rules/easy-access-rules-acceptable-means-compliance-airworthiness). Cross-check the project-selected AMC 20-115, 20-152 and 20-193 revisions and requirements for managing open problems.

---

**Engineering conclusion.** For a reviewable flight control platform serving multiple aircraft types, equipment boundaries, fault containment, interface specifications and verification evidence offer the greatest potential for reuse. Further investment in the first aircraft depends on whether it can recover control in time after a failure at the most demanding point in transition and reach a suitable landing site with the energy remaining.
