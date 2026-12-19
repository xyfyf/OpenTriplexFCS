# System safety review of triplex simulations

[简体中文](README.zh-CN.md) · [Run scenarios](../../simulation/README.md) · [Hazard hypotheses](../Basis.md) · [Requirements register](../../runtime/TRACE.md) · [Partition reentry and three-lane fallback](Interfaces.md)

## Descent after an outer station loss

The [descent safety review](Descent.md) reconstructs 70 report fields for each of 29 fixed cases, including two numerical stops. Compare a wrong diagnosis hidden by two other lanes, a thrust jump on a source change and a yaw penalty under a common height error. [Run the comparison](../../simulation/descent/README.md).

The [recovery and common-source review](Recovery.md) recomputes 94 fields for each of 62 or 290 additional cases. It separates local diagnosis from selection and subsequent thrust, and checks why two cases deliver identical packets through frame 935.

**All ten receivers can have a local quorum and still choose different sources.** At frame 200 of `combined-split`, receivers 0–8 select P1 and receiver 9 selects P2. The centralized bench refuses the frame and stops the aircraft model. A distributed experiment removes the global veto and checks local outputs and subsequent motion. Both retain separate evidence and refer to [seven hazard hypotheses](allocation.csv).

## Reproduce the review

Run from the repository root with C++20, CMake, Ninja and Python 3.10 or newer. Choose a fresh output directory. If you already have all six cases from the same build, start with the verification steps.

```sh
cmake -S . -B ../ot-sim -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-sim --target triplex_scenario
python -B simulation/run.py --build ../ot-sim --out ../ot-sim-run
python -B assurance/verify.py
python -B assurance/simulation/verify.py --build ../ot-sim --run ../ot-sim-run
python -B assurance/simulation/test_verify.py --build ../ot-sim --run ../ot-sim-run
python -B assurance/simulation/cutsets.py
```

The read-only [checker](verify.py) runs independently of the scenario runner and never executes the arguments in a receipt. Expect **2,093 commits in 2,096 attempted frames**. The three refusals must remain visible. A pass means that the host results were reproduced. All 53 requirements and 12 gates stay `OPEN`. All 13 physical trials stay `NOT_RUN`. This analysis assigns no failure probabilities, severities, assurance levels, compliance findings or release authority.

## 42 comparisons with local decisions

```sh
cmake --build ../ot-sim --target triplex_node
python -B simulation/distributed/run.py --build ../ot-sim --out ../ot-local --full
python -B simulation/distributed/run.py --build ../ot-sim --verify ../ot-local --full
python -B simulation/distributed/replay_lanes.py --build ../ot-sim --run ../ot-local --full
python -B simulation/feedback/run.py --run ../ot-local
python -B simulation/authority/run.py
python -B assurance/simulation/distributed.py --run ../ot-local --full
python -B assurance/simulation/test_distributed.py --run ../ot-local --full
python -B simulation/reference/effects.py --review ../ot-local
```

Omit every `--full` for the 38 short cases. The [review catalog](distributed.csv) lists input hashes, hazard IDs, terminal outcomes and frame counts. New cases can first run in [distributed simulation](../../simulation/distributed/README.md) before separate review for inclusion. The [independent checker](distributed.py) inspects raw traces, 104 summary columns, tool hashes, receipts and contrasts across 141,178 frames. It requires a consistent engine hash within the batch. Run `--verify` above to check the actual binary, CRC, clocks, allocation arithmetic and integration. [Lane replay](../../simulation/distributed/replay_lanes.py) executes only the original trusted local build to compare silent lanes, raw estimates and wire bytes. It shares the C++ code and cannot establish algorithm correctness. See [mutation and boundary tests](test_distributed.py).

The [latch experiments](../../simulation/distributed/Timing.md) compare a common physical cutoff with applying the new vector for a full frame. Hold duration, residuals and time of crossing change. An alternative recovery can also accept a common bias. The [observability study](../../simulation/observability/README.md) checks when the available measurements cannot identify a bad source.

| Hazard | Observation | Remaining question |
|---|---|---|
| F01 Propulsion | When station 0 fails at 5 s both control profiles cross the assumed plane. With zero CG offset, zero tilt and all moments balanced the [static bound](../../docs/v011/data/authority.csv) is 21,000 N. A 2,400 kg mass needs 23,535.96 N. | This trim cannot sustain hover. Other dynamic exits, turns, contact and remaining energy are unproven. |
| F02 Control | Feedforward improves nominal level-off and increases down speed at the crossing for loss at 5 s. The sign changes across [13 pairs](../../simulation/sensitivity/README.md). | Separate allocator residuals, near-bound requests and motion limits. There is no full-envelope conclusion. |
| F03 Navigation | A 0.5 m common bias can win all votes. Reference aiding reduces the effect. Losing the tracker first restores the erroneous climb. | Independence of estimate, reference and truth, detection and recovery when the aids are wrong too. |
| F04 Delivery | [One-step moment comparisons](../../simulation/reference/README.md) show a peak difference near 5.165 N·m for divergent station selection. A 600-frame local hold reaches 120.795 N·m of one-step difference. | No hold expiry is defined. Fast recovery cannot diagnose the missed quorum. See also [post-refusal motion](../../simulation/continuation/README.md). |
| F05 Dependencies | Receiver drift and common tracker loss illustrate reliance on shared services. | These are synthetic proxies. Power, wiring and physical isolation remain open. |

Three further checks separate the observations that drive a design decision.

- **F01 and F02**. The [static reserve study](../../simulation/authority/README.md) has an example where all six signed single-axis demands are feasible at 2,000 kg and one combined demand falls short by 34.996429 N. The [readback study](../../simulation/feedback/README.md) shows how pairing an old measurement with the newest local proposal produces false station alarms. Aligned timestamps help only if their timing is trustworthy. The offline detector has no control authority.
- **F03 and F05**. In the [vertical drift cases](../../simulation/distributed/Height.md), a one-second window detects a mismatch while all 16 requested values and 36 plant values remain identical to the short-window run. Check a missed slow drift, a healthy reference rejected by the rate rule and a second fault after a previous substitution expires. A lower peak trajectory error can coexist with a worse estimate.
- **F04**. After a missed IMU sample at frame 320, P2 rejoins the vote at frame 340 without the auxiliary source. At frame 691 all ten receivers exclude it again. Re-entry cannot establish lasting agreement.

F06 configuration and F07 crew response have no new closed-loop evidence. The [interrupt expiry experiment](../../simulation/peripheral/IRQ.md) runs separately. A task requesting a write, the sink accepting it and the actuator responding are three distinct observations. Evidence for one does not establish the others.

### Why the other five stations cannot sustain this hover trim

Take moment arms and reaction coefficients from the [six-station geometry](../../engineering/config/geometry.json) and the 2,400 kg mass from the [current simulation](../../runtime/src/tilt_plant11.cpp). The older 2,500 kg example in the geometry file is unused here. Assume station 0 thrust has decayed to zero, remaining thrusts are nonnegative and capped at 7,000 N each, level attitude, zero airspeed, zero CG offset, vertical axes and no external moment. Let `S` denote total thrust and `Ti` each station's thrust in N. Balancing roll, pitch and yaw gives

```text
17 T1 + 11 T2 - 40 T3 - 17 T4 - 11 T5 = 0
S = 3 (T2 + T5)
T2 + T4 = T1 + T3 + T5
S = 3 T1 - 3 T3 / 56 <= 21,000 N
```

The vector `(0, 7000, 3500, 0, 7000, 3500)` in station order attains the bound. This leaves a 2,535.96 N deficit. An equal rating of 7,845.32 N for each working station would just balance the weight with no margin. This is a necessary condition from the [static screening](../../tools/authority11.py). Permitting yaw moment or varying CG, airspeed or tilt changes the constraints. This bound cannot describe the initial transient with residual thrust, specify a motor or establish landing capability.

## Six criteria for the original centralized bench

Frames start at 0 and each represents 5 ms of synthetic time. P1, P2 and P3 have masks 1, 2 and 4. Their winner indices are 0, 1 and 2, with 3 for no selection. The mask for all ten receivers is 1023. The attempted count includes a final refusal where applicable.

| Scenario | Committed / attempted | Required observation and limit |
|---|---:|---|
| `nominal` | 225 / 225 | Each frame accepts 60 copies. All receivers see three sources and vote mask 7. Initial hover only. |
| `both-paths-one-source` | 200 / 201 | At 200 both paths lose P1 and P2. Each receiver gets two copies of P3. There are 20 accepted copies, 40 lost and `no_pair=1023`. `NO_PAIR / DELIVERY` preserves the distinction between copies and voters. |
| `combined-split` | 200 / 201 | B alone permits commits at 198–199. At 200 receiver 9 also loses P1 on B. Its source mask is 6 while peers see 7. `ready=1023` and `split=512` with 29 received and 31 lost. Expect `SPLIT / DELIVERY`. |
| `reentry-second-fault` | 240 / 240 | P2 misses IMU reads at 200 and 210. The second miss resets the count. The vote mask stays 5 at 200–229 and returns to 7 at 230. This checks the visible effect of 20 matching frames in this case. |
| `veto-on-backup-path` | 225 / 225 | Path A is down at 199–201. A monitor vetoes P2 at 200. At 200 and 220 the proposal mask is 7 while both grant masks and the vote mask are 5. The inhibit stays latched through the run despite restored eligibility to propose. |
| `low-altitude-station-loss` | 1,003 / 1,004 | Station 0 fails at 1,000. `FLIGHT / NO_EXIT` occurs before network exchange at 1,003 with zero proposals, receptions and missing-pair mask. The three-frame interval describes simulation behavior. The real recovery window is unknown. |

## From hazards to design choices

The [preliminary allocation](allocation.csv) links seven hazard hypotheses to all 53 original requirements, [gates](../gates.csv), [trial plans](../hil_cases.csv) and relevant cases. It assigns review topics by function. A requirement can span several domains. A dash means that the six cases do not directly address this topic. The `plans` column uses physical trial IDs, a separate namespace from `Hxx` hazard codes in the original register. A01 applies across the program. A link does not imply that a requirement's acceptance criterion ran.

| Hazard and function | Rationale, assumptions and counterevidence | Evidence still needed |
|---|---|---|
| F01 Propulsion and energy | Maintain clearance during liftoff, climb and go-around. The [exit check](../../runtime/src/mission11.cpp) screens remaining authority. Unanimous voting cannot restore missing thrust. Retain the low-altitude `NO_EXIT`. | Separate thrust loss, single-winding derating, jamming and erroneous isolation. Combine mass, CG, thermal limits, energy and continuous clearance with go-around, diversion and landing paths. |
| F02 Control and allocation | Transition and approach require achievable moments and exits. A [transition graph](../../runtime/TRANSITION.md) can reject unreachable nodes while missing loss of control between nodes. | Inject asymmetric tilt jams, residual moments, aerodynamic errors and structural coupling. Check abort trajectories, loads and recovery from saturation. |
| F03 Navigation integrity | Temporarily exclude a lane after an IMU read failure. Re-entry here only exercises missed reads. In a [separate hover test](../../runtime/tests/test_triplex10.cpp), `shared_error` shows an unintended climb when two estimates and the height reference share a bias with both backups lost. | Separate truth, time, pressure and reference sources. Measure false and missed alerts, command error and aircraft response under common bias, timing loss and recovery error. |
| F04 Command authority and delivery | [Receivers](../../hardware/sil/transport12.cpp) deduplicate by source. The [simulation barrier](../../hardware/sil/bench12.cpp) compares ten decisions. [Supervision](../../hardware/logic/guard12.cpp) can latch a veto independently of proposal eligibility. Missing decisions or disagreement stop this experiment. | Allow decisions on local clocks and continue the plant. Compare retained commands, partial updates, expiry and recovery. Check effective commands, epochs, mixed duration and net moments at each endpoint. |
| F05 Shared dependencies | Three logical lanes on one host share code, aircraft model and time base. A [separate clock study](../../docs/v012/Results.md) preserves a stale grant in `freeze-all` when both clocks stop and readback is unavailable. | Map shared power, returns, reset, clocks, wiring zones and cooling from sources to loads. Combine a latent fault with a second loss and check remaining isolation and power. |
| F06 Configuration and maintenance | Wrong calibration can deceive controller and monitor together. The [dual-slot study](../../runtime/LOAD.md) tests interrupted updates. A file hash cannot authenticate the loader or establish aircraft applicability. | Independently verify geometry, rotation, signatures, applicability, rollback after power interruption and isolation from in-flight maintenance. |
| F07 Crew response | False or delayed indications may consume the recovery window. `NO_EXIT` is a model result. No pilot participates in the six cases. | Establish phase-specific recovery boundaries. Test recognition, decisions, actions, errors and workload with representative crews. |

### Minimal cuts for loss of a local quorum in one frame

The [fault tree](cutsets.py) covers omissions only. Assume three initially compatible fresh proposals and count any surviving copy once per source. `Ai` and `Bi` lose source i on the named path. `Gi` removes its grants on both paths. `A` and `B` remove entire paths. `C` is a hypothetical shared trigger that withdraws P1 and P2 grants together.

```text
missing(i) = Gi OR (C AND i in {1,2}) OR ((A OR Ai) AND (B OR Bi))
top = (missing(1) AND missing(2)) OR (missing(1) AND missing(3)) OR (missing(2) AND missing(3))
```

| Model | Boolean assignments | Minimal cut sets by order |
|---|---:|---|
| Six copies only | 64 | 3 of order 4 |
| Add path and grant losses | 2,048 | 4 of order 2, 24 of order 3, 3 of order 4 |
| Add shared trigger C | 4,096 | 1 of order 1 plus the previous 31 |

The program expands the tree, removes strict supersets and cross-checks all 6,208 assignments by counting delivered sources. `{A1,A2,B1,B2}` leaves only P3. If path A has already failed undetected, losing B suffices. `{A,B1}` leaves P2 and P3 at receiver 9, showing how a split escapes the local quorum tree. Common bias, wrong values, timing and post-failure flight dynamics are also outside this tree. Cut order depends on the event definitions and gives no probability or independence credit.

## Evidence limits and changes

The [reviewed cases](cases.csv) pin public JSON bytes by SHA-256, expected results and LF-normalized trace hashes. The checker hashes the supplied executable and raw CSV, compares receipt arguments, exit status and observations, then checks phase, proposals, both grants, receiver sources, votes, winner consistency and commit accounting across every frame. It assumes compatible available proposals only in these six short runs. The traces omit command vectors, so the three-way medoid cannot be independently recomputed. The full trace digest catches a winner change relative to the reference. `NO_EXIT` is likewise a retained observation. We do not independently solve aircraft reachability here.

[Mutation tests](test_verify.py) change in-memory copies, including cases with recomputed receipt hashes. Hashes depend on a trusted checkout, reference and build. They cannot authenticate a publisher or rule out replacement of the environment and references together. Investigate input, compiler settings and the first differing frame before revising a reference. Document the disposition of adverse cases and review baseline changes separately. The [original checker](../verify.py) still protects historical extracts.
