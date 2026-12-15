# Flight control hardware architectures and processor selection for commercial passenger aircraft

[Project home](../../README.md) · [简体中文](Commercial-FCC.zh-CN.md)

> Background study. Citation IDs are local to this document. Design proposals here do not establish the implementation or validation status of V0.9.

**T6 engineering review draft · 2026-12-15**

This review applies to a candidate piloted aircraft with six tilting propulsors and fixed-wing cruise. It draws on public information. Aircraft names identify the sources. The authors claim no access to proprietary schematics, supply chain records or certification data. The findings reflect the evidence available at the date of the review.

## 1. Selection findings

Prioritize the **TMS570LC4357** for an in-house prototype. In parallel, request evidence from suppliers of systems such as **Honeywell Compact Fly-By-Wire** to establish a procurement benchmark. Retain the **P3041** as a reference for existing multicore avionics platforms and the Power architecture. NXP has marked it End of Life and explicitly advises against its use in new designs. Investigate the **T2080** first for a new multicore design. Base the decision to proceed on actual workloads, timing interference, rights to use the evidence and contractual supply commitments. Keep the production command and monitoring processor selections open.

The three most useful benchmarks address different questions. Joby illustrates which aircraft functions need coordinated redundancy. The 777 illustrates how to separate control law computation from local actuation. Airbus illustrates how to detect erroneous outputs and retain basic control after loss of the primary system. The airworthiness assumptions differ across these three examples.

## 2. Public information on aircraft and suppliers

| Aircraft or system and level of evidence | Disclosed hardware organization | Processor evidence and lessons for T6 |
|---|---|---|
| [Joby technology page](https://www.jobyaviation.com/technology/), aircraft in development | Triply redundant flight computers, dual redundancy for critical actuation, six dual-winding propulsion motors and four battery packs | The page does not identify the CPU, enclosure count or internal channel layout. Start by mapping how power faults could propagate from the batteries to propulsors, actuators and computers. Model the loss of one winding separately from loss of the entire propulsor. |
| [Vertical and Honeywell VX4 announcement, p. 1](https://vertical-aerospace.com/wp-content/uploads/2025/05/Vertical-Aerospace-Honeywell-expand-partnership-to-bring-VX4-eVTOL-to-market.pdf), development partnership | The VX4 program plans to use Honeywell's compact fly-by-wire system. The announcement lists it separately from the aircraft management system that includes the Anthem cockpit. | [Honeywell's product announcement](https://www.honeywell.com/us/en/press/2019/06/honeywell-unveils-compact-fly-by-wire-system-for-urban-air-vehic) describes triple redundancy and lockstep processing in each unit. [An earlier Vertical announcement](https://vertical-aerospace.com/news/vertical-aerospace-becomes-honeywells-first-evtol-partner/) also mentions triple redundancy. Neither the specific VX4 processor nor the final approved configuration is disclosed. |
| [EHang EH216-S](https://www.ehang.com/cn/ehang216s/), pilotless passenger aircraft | The manufacturer describes multiple flight control systems, voting and multiple sensors. [CAAC's Central and Southern Regional Administration](https://zn.caac.gov.cn/ZN_DQYW/202404/t20240416_223537.html) records the type certificate and production certificate. | CPU, voting algorithm and independence details remain undisclosed. Control authority and ground support assumptions differ from those of a piloted tilt aircraft. |
| [Boeing 777, Bartley, Ch. 11, §§11.4 and 11.6](https://helitavia.com/avionics/TheAvionicsHandbook_Cap_11.pdf), historical transport aircraft architecture | Three primary flight computers (PFCs), each with three computational lanes, four actuator control electronics (ACE) units and three bidirectional ARINC 629 flight control buses | The PFCs compute control laws. The ACE units acquire pilot inputs and actuator feedback and close the servo loops. Study this division of functions and fault containment. Lane count alone cannot identify processor type. |
| Airbus A320, historical configuration [A] | Two dual-channel ELACs and three dual-channel SECs. ELACs control elevators and ailerons. SECs control spoilers and elevators, among other functions. | The ELAC used the Motorola 68010 and the SEC used the Intel 80186. Examine functional coverage across different computer families. This table omits some stability augmentation and auxiliary equipment. |
| Airbus A330/A340, early configuration [A] | Three dual-channel PRIMs and two dual-channel SECs | The PRIM used the Intel 80386 and the SEC used the Intel 80286. The later A340-500/600 adopted a 3+3 configuration with 486 DX4 and SHARC processors, respectively. |
| Airbus A380, historical configuration [A] | Three dual-channel PRIMs and three dual-channel SECs | The PRIM used a PowerPC 755 and the SEC used a SHARC DSP. Study processor diversity between primary and secondary computers and implementation differences between command and monitoring channels. |
| Airbus A350 [A][B] | Three PRIMs, three SECs and an isolated electrical backup system that includes a backup power supply (BPS) and digital backup control module (BCM) | Source [A] explicitly leaves the updated processor types unconfirmed. Examine the remaining control path after simultaneous loss of primary power and computing. A tilt aircraft still needs continuous stabilization and thrust allocation in hover. |

**Limits of the historical evidence.** Source [A] is [Y. C. Yeh's IEEE CQR 2016 technical report](https://cqr2016.ieee-cqr.org/06-ETR-RT16_Yeh.pdf). Page 3 covers COM/MON, page 5 covers processor generations and pages 9–10 cover backup systems. The findings of this industry report cannot be generalized to every in-service production lot, modification or newer aircraft type. Source [B] is a [third-party archive of A350 Flight Controls training material](https://parlonsaviation.com/wp-content/uploads/2017/12/a350-flight-controls.pdf). The 777 reference is also a third-party archive of a published technical chapter. Before procurement, verify the equipment part number, modification status and aircraft effectivity.

## 3. What the evidence establishes for the P3041

1. The [CMC PU-3000 specification, p. 2](https://cmcelectronics.ca/wp-content/uploads/2023/08/CMC-PU3000-23-009.pdf) explicitly lists a Freescale QorIQ P3041 in the general processing module, Green Hills INTEGRITY-178 tuMP and ARINC 653. The platform supports displays and hosted applications. The highest assurance level in the specification describes its capability range.
2. [CMC's certification announcement](https://cmcelectronics.ca/cmc-electronics-obtains-certification-for-the-worlds-first-multicore-avionics-computer/) identifies the approved function as a flight guidance system meeting TSO-C198 under a Canadian CAN-TSO authorization. This does not establish use of the same processor for full-authority primary flight control on a particular aircraft. The findings for that platform cannot be transferred to an in-house circuit board. Obtain the approved configuration list to tie a particular silicon revision to the authorized equipment.
3. The [NXP product page](https://www.nxp.com/products/P3041) and [product brief](https://www.nxp.com/docs/en/product-brief/P3041PB.pdf) establish the quad-core e500mc architecture and lifecycle risk. NXP points to the T208x, LS1046 and LS2080 families. These suggestions carry no assurance of pin, binary, timing or compliance data compatibility.
4. A [Collins Aerospace / Wind River paper](https://www.windriver.com/sites/default/files/2022-06/Collins%20Aerospace%20paper.pdf) describes the selection process for migrating from the P3041 to the T2080 and verification of shared resources. Its conclusion reports project progress at the time of writing. It does not establish installation in any specific primary flight control system.

| Candidate | Manufacturer status at the time of the review | T6 experimental use | Evidence needed for the next phase |
|---|---|---|---|
| [TI TMS570LC4357](https://www.ti.com/product/TMS570LC4357) | ACTIVE, dual Cortex-R5F cores in lockstep, ECC and self-test | First choice for an in-house single-channel bench. Count the lockstep pair as one computational result at the interface. | Aviation program support, resolution of errata for the silicon revision, diagnostic coverage and latent fault testing, memory and bus timing margins |
| [NXP P3041](https://www.nxp.com/products/P3041) | End of Life | Retain for mature module comparisons and instruction set replay. | For existing platforms only, review inventory, traceability, long-term repair, configuration and data rights. Exclude from new production board designs for now. |
| [NXP T2080](https://www.nxp.com/products/T2080) | Active, Power architecture | If the MCU lacks timing or memory margin, first seek evidence for available boards and software support. | Physical core and hardware thread configurations, interference involving DDR, cache and DMA, worst-case timing and lifecycle supply |
| [LS1046A](https://www.nxp.com/products/LS1046A) / [LS2088A](https://www.nxp.com/products/LS2088A) | Both listed as Active, Arm application processors | Evaluate NXP's alternative families, starting with workloads outside primary control. | Toolchain and board support package migration, shared resource analysis, fault containment, aviation data and support duration |

**Confidence in these findings.** These sources identify processors in some historical airliners and one specific P3041 avionics platform. This review found no verifiable evidence that Joby, the VX4, the EH216-S or the A350 uses the TMS570LC4357 or the P3041 for primary flight control. Active reflects the website listing only. Procurement still needs to check the exact ordering code and discontinuation notices.

## 4. Proposed T6 hardware architecture

The diagram shows a candidate allocation of functions. The quantities are design assumptions. The earlier concept used three primary computers, each with a command channel (COM) and a monitoring channel (MON), plus two simplified backups. The final counts need support from a functional hazard assessment, preliminary system safety assessment and common cause analysis.

```text
 Pilot inputs, inertial and air data,                      Independent backup
 tilt and propulsion status                                inputs and energy
             | Separate acquisition and time checks                |
   +---------+---------+                                     +-----+-----+
 FCC 1     FCC 2     FCC 3                                 BFC 1       BFC 2
 COM/MON   COM/MON   COM/MON                               Simplified estimation
   +---------+---------+                                   and control
             |                                               +-----+-----+
 Primary networks A and B, transmit permission                Backup path
             +-------------------------+---------------------------+
                        Endpoint authorization checks
                              and local loops
             +-------------------------+---------------------------+
    Propulsion controllers    Tilt actuator controllers    Surface controllers
             +------ Available capability, position, rate and health feedback
```

| Hardware boundary | Prototype design decision | Tests for the next review |
|---|---|---|
| Individual FCC | COM handles estimation, control laws and command sets. MON uses independent inputs and simplified checks to determine whether the unit may transmit. Provide independent supervision, clock, reset and transmit-enable readback. Count the initial MCU lockstep pair as one logical lane. | Inject correctly formatted but physically incorrect COM outputs, loss of lockstep, monitor reset and a stuck transmit-enable signal. Determine whether other computers continue operating and record fault exposure time. |
| Power and installation | Assign separate feeds to the three primary computers and trace dependencies through contactors, low-voltage converters, grounds and upstream power distribution. Perform a separate zonal review of backup energy sources and wiring. | For each loss of a battery branch, shared DC/DC converter, ground point, cooling provision or harness zone, identify the computing, sensing and actuation capabilities lost. |
| Dual networks and actuator endpoints | Follow the 777 example in closing local loops at the endpoints. Define source, sequence number, effective time, validity period, configuration identifier and consistency of the complete command set for each decision cycle. | Apply asymmetric delays, packet loss and restarts across endpoints for the same frame. Verify the worst combination of thrust and moments and the duration without a valid command. Endpoints can select different sources even when CRCs pass. |
| Independent backup | Draw on the A350 approach to isolation. Specify minimum capability, available feedback and takeover continuity separately for hover, transition and cruise. | Starting with loss of primary power, examine the entire backup chain of sensing, computing, communications, actuation and energy supply. Separately substantiate how disagreements between the two backups will be resolved. |
| Configuration management | Retain common scheduling, time checks, logging and fault management. Maintain separate geometry, actuator capability, allocator, monitoring model, protection envelope and test vectors for each configuration. | Test mixed configurations, mismatched calibration and version rollback. Editing JSON cannot automatically update geometry and control laws hard-coded in C. |

**Avoid double-counting redundancy.** Lockstep cores, COM/MON and voting between computers address different failure mechanisms. Lockstep cores share the chip, power and some logic. MON can reject a bad command without establishing that the remaining channels have sufficient control authority. Dual networks require common failure analysis if they share a switch, clock or power supply. A majority result computed centrally cannot establish that all actuators execute the same command set.

### Two constraints exposed by the existing prototype

- **Calculate remaining control authority first.** The synthetic model weighs about 24.52 kN. The longitudinal moment arms are 0.7 m for the front row and 1.4 m for the aft row. In vertical hover at nominal center of gravity, neglecting other pitching moments, the front row must deliver twice the total thrust of the aft row. The aft row must provide at least 8.17 kN. After loss of the entire left aft propulsor, the right aft unit can deliver only 7.00 kN. The five remaining units have a combined limit of 35 kN, yet cannot satisfy vertical force and pitch equilibrium simultaneously. Repeat the calculation with actual center of gravity, thrust derating, aerodynamics and available tilt range. This result applies only to the synthetic layout.
- **Verify consistency and availability separately.** Of 1,323 states in the limited V0.2 enumeration, 64 produced divergent source selections under tolerance-based voting. Even strict majority voting left one side without a decision in 432 cases. These counts do not give probabilities. V0.4 selects a complete command set from a shared snapshot in one process. Network partitions between endpoints remain unresolved. Start bench testing by recording and comparing every frame each endpoint receives and adopts.

### Implications for schematics and software

The V0.3 T6_CARRIER and T6_IO are validation carrier boards for external modules. In the next revision, retain separate connector areas for the command and monitoring modules with independently switchable power, isolated observation points, transmit-enable readback and replaceable network modules. P3041 or T2080 modules need dedicated power, reset, memory and bus designs. They cannot plug directly into the MCU interface as substitutes. V0.4 e500mc and R5F instruction replay compares software behavior. Physical boards still require verification of reset vectors, memory initialization, ECC, exceptions, clocks, I/O, watchdogs and worst-case execution time.

## 5. Review criteria for in-house development and procurement

| Review topic | Records required from the supplier or project team | Reasons to defer design freeze |
|---|---|---|
| Actual aviation experience | Equipment part number, software version, processor stepping, approved function, limitations and a list of evidence the project may review and submit to authorities | Marketing claims alone, automotive safety ratings or a “DAL A” claim without the associated function |
| Resources and timing | Use the same task set, peak I/O and fault loads to measure worst-case sample-to-actuation latency, jitter, stack use, power and temperature rise. For multicore systems, list all active bus masters and shared resources. | Only average CPU utilization, nominal clock speed or instruction simulation results available |
| Fault containment | Dependency matrix covering inputs, clocks, resets, shared software, power, partitions, wiring, local actuation and final backup, with fault injection and issue closure records | A single failure could compromise primary and backup systems together, or the response to failure conflicts with aircraft safety objectives. |
| Long-term support | Ordering codes, change and discontinuation notices, last-time buys, repair spares, toolchain maintenance and responsibility for revalidating replacements | Only distributor stock is available or configuration change records cannot be obtained. |
| Airworthiness path | Confirm the certification basis, assurance levels, means of compliance, independent verification and scope of reuse separately with the authorities in all three regions. | Compliance inferred solely from another aircraft's certificate or the CPU model |

For China, consult the [CAAC airworthiness standards for powered-lift aircraft](https://www.caac.gov.cn/XXGK/XXGK/GFXWJ/202602/t20260226_230118.html). For the United States, consult [FAA AC 21.17-4](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_21.17-4.pdf). For Europe, consult [EASA material on small category VCA](https://www.easa.europa.eu/en/document-library/easy-access-rules/easy-access-rules-small-category-vca). Development assurance plans should define the applicable revisions and scope of DO-178C, DO-254 and DO-160, including the relevant environmental categories. Check multicore applicability against the actual enabled configuration using [FAA AC 20-193 §2](https://www.faa.gov/documentLibrary/media/Advisory_Circular/AC_20-193.pdf) and [EASA AMC 20-193](https://www.easa.europa.eu/en/document-library/easy-access-rules/easy-access-rules-acceptable-means-compliance-airworthiness). Record lockstep operation, disabled cores and concurrent multicore operation separately. Single-core operation still requires evaluation of resource contention from DMA and other sources.

**First review recommendation.** Run three activities in parallel. Build the single-channel MCU bench, seek evidence for mature fly-by-wire systems and recalculate post-failure control authority. Resolve aft thrust limitations and inconsistent source selection across endpoints before deciding whether to increase processing performance, change channel count or revise the propulsion layout.

## 6. Additional test record · Can the backup cover derated states handled by the primary system?

The V0.4 `limit_pair` scenario examines whether the two simplified backups can take over from an operating primary system. The synthetic T6 hover model runs at 200 Hz, starting at frame 0.

| Time | Injection and observation | Engineering interpretation |
|---|---|---|
| 0.495 s, frame 99 | Three primary sources and both backups are eligible. | Initial operating condition only. |
| 0.500 s, frame 100 | The command limit for the left outboard propulsor drops to 3,700 N. The primary system reallocates. Both B1 and B2 return `NO_ALLOCATION`. | The mode remains `PRIMARY` while the eligibility mask changes from 31 to 7. Monitoring only the mode would miss the loss of backup capability. |
| 0.750 s, frame 150 | P2 and P3 become unavailable simultaneously. Only P1 remains eligible. Arbitration returns `STOP_NO_VOTE`. | Simulation stops. Continued flight under these conditions remains unproven. |

**Implications for hardware acceptance.** Require propulsion controllers to provide both primary and backup systems with the available thrust limit and reason for derating, with verifiable data freshness. Log backup availability and exposure time following its loss separately. For every derated state in which continued operation is permitted, verify takeover capability or substantiate a restricted operating strategy. This test exposes a known limitation of the simplified backup's fixed mixer. It cannot establish the capabilities of any commercial aircraft or the probability of this combination of failures.
