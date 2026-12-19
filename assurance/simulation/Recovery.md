# Safety review of the recovery experiments

[简体中文](Recovery.zh-CN.md) · [Run the experiments](../../simulation/descent/Recovery.md) · [Hazards and requirements](allocation.csv) · [Descent review](Descent.md)

**Can a receiver distinguish two faults at frame 917?** In this pair it must wait until frame 936 for different OT12 data, even if it retains every packet since startup. Until that point both cases have identical requests, decisions at all ten endpoints and aircraft states. This limits what a change to voting alone can achieve.

## Review local records

Generate and verify `../recovery` using the [recovery study](../../simulation/descent/Recovery.md). Run the following commands from a trusted checkout. They read records and project files without executing any program in the record directory.

```sh
python3 -I -B -S assurance/simulation/recovery.py --study ../recovery
python3 -I -B -S assurance/simulation/test_recovery.py --study ../recovery
python3 -I -B -S assurance/simulation/prefix.py --study ../recovery
python3 -I -B -S assurance/simulation/test_prefix.py --study ../recovery
```

The [study review](recovery.py) checks every report row for the standard 62 or full 290 cases. The [input comparison](prefix.py) reviews the two named traces in either study or in a dedicated two-case directory. It recomputes evidence for that pair only. Use the study review for complete coverage.

## What the packets reveal

Both cases permanently lose station 0 at frame 917 and apply a +0.9 m/s primary rate bias to lanes 0 and 1. In `split-sources-rate` only lane 0 has the same Doppler bias. In `paired-sources-rate` both lanes 0 and 1 have it. Only the Doppler input to lane 1 changes between cases.

| Interval | Local observations | All ten receivers |
|---|---|---|
| 0–916 | Same initial route | Identical packet bytes, decisions, requests and motion |
| 917–935 | Lane 1 already differs in height source and backup age at frame 917 | All 114 packets across three lanes and two paths remain byte-identical. Lanes 0 and 1 form a compatible pair. Lane 2 is blocked |
| 936–955 | Lane 1 selects the reference in the first case and still reports unavailability in the second | Only lane 1 packets differ at frame 936. In the first case lanes 1 and 2 now agree, but lane 2 is blocked. All ten hold for the entire 20-frame observation window. Lanes 0 and 1 continue voting in the second case |
| Through each terminal | A lane may publish a proposal using a backup that no receiver selects | The first case has 357 held frames and 158 outside limits. The second has zero of each |

The first 936 frames contain 5,616 packets and 1,527,552 bytes. The 19 identical frames after onset contain 31,008 bytes. The check includes both headers, payloads and CRCs. It also checks both full traces and digests through their unequal lengths. A receiver cannot uniquely infer different physical causes from the same input history. Relaxing isolation could reintroduce a faulty source. The passive comparison preserves the existing eligibility and readmission rules.

## Evidence for 94 report fields

- **14 scenario fields** come from fixed synthetic stimuli. They include event type, station, interval, thrust cap, feedback noise, response time, policy choices and physical latch time. A catalog digest binds the ordered inputs and discrete expectations.
- **58 motion and descent fields** are reconstructed by the [independent calculation](descent.py). It decodes published proposals, checks receiver holds and clipping, and recomputes residuals, limit violations and crossing speeds. A piecewise exponential solution checks actuator thrust with the current ceiling on both phases. A numerical stop must retain the previous motion state.
- **22 recovery fields** comprise nine first occurrences, twelve counts and one peak rate error. Missing events remain blank. The rate error compares the backup at sampling time with the previous committed aircraft state. The peak stays blank if the backup was never used.

`rate_used_lane_frames` counts published proposals using the backup. `rate_used_frames` counts physical frames with at least one such proposal. `rate_selected_frames` additionally requires a propulsion endpoint to select such a lane. Selection does not establish that actuator thrust equals the original request after clipping. In `split-sources-rate` a lane publishes a backup-based proposal in 221 frames. A propulsion receiver selects it in only 13.

`derated_steps` counts completed steps in which the ceiling actually affects a request. `post_clear_zero_frames` counts zero requests to the affected station after the event ends. A lingering latch on that station is separate from a wrong diagnosis of the opposite station. A partial derating can leave the station producing thrust.

## Compare both runs over their shared observation time

`common-rate` crosses the synthetic plane on its 1,555th committed step. The first hold in `common-base` occurs at frame 2,390. The entire runs contain 0 and 690 held frames, but **neither has a hold in their first 1,555 steps**. The model provides no evidence about subsequent flight or ground contact.

The [review](recovery.py) pairs each candidate with the `base` run in its group. It verifies matching events, time horizon, noise and plant inputs. The standard selection has 45 comparisons across 17 groups. The full selection has 198 across 92 groups. Some baselines appear in several pairs. Each shared interval starts at frame 0 and ends at the last committed step of the shorter run. The tool reports first events on a rejected attempt separately.

For the full study each hold or limit column counts pairs in this order **baseline only, candidate only, both, neither**. Late first holds count the baseline and candidate separately when a first hold occurred after the shared interval. These cases already appear in the shared counts. The down speed difference is candidate minus baseline at their respective plane crossings, positive down. It is defined only when both cross.

| Candidate | Pairs | Hold | Limit | Late first holds | Different terminal | Both cross | Down speed difference (m/s) |
|---|---:|---|---|---|---:|---:|---:|
| `tail` | 74 | 2 / 3 / 6 / 63 | 1 / 1 / 5 / 67 | 3 / 0 | 9 | 55 | −0.2506 … +7.2513 |
| `rate` | 26 | 0 / 0 / 8 / 18 | 0 / 0 / 8 / 18 | 9 / 0 | 0 | 20 | −0.8392 … +0.7732 |
| `both` | 12 | 0 / 0 / 1 / 11 | 0 / 0 / 1 / 11 | 7 / 0 | 0 | 8 | 0 … +2.0623 |
| `comp` | 74 | 3 / 1 / 8 / 62 | 1 / 1 / 8 / 64 | 0 / 0 | 9 | 55 | −1.6894 … +1.7496 |
| `combined` | 12 | 0 / 0 / 1 / 11 | 0 / 0 / 1 / 11 | 7 / 0 | 0 | 8 | 0 … +0.7732 |

With `tail`, two pairs lose a baseline hold while three gain a hold. Down speed at crossing increases by about 7.25 m/s in `anchor-95`. In nine `rate` pairs the candidate ends before the baseline's first hold. Coverage varies by suffix. These counts do not support ranking the policies or estimating failure probabilities.

## Why the final attempt did not commit

The [stop review](stops.py) checks the case list and termination counts, then inspects every frame of every `NUMERIC` case. Supply a standard or full recovery study. To check the [descent study](Descent.md), replace `../recovery` with its directory. Review one study per invocation.

```sh
python3 -I -B -S assurance/simulation/stops.py --study ../recovery
python3 -I -B -S assurance/simulation/test_stops.py --study ../recovery
```

Six of 290 recovery cases cross the roll rate boundary during the second substep of attempted frame 1,160. Frame numbers start at zero. Each row covers both `base` and `rate`.

| Case | First ten-receiver hold | First roll alert | Last committed frame | Hold attempts / committed | Alert attempts / committed |
|---|---:|---:|---:|---:|---:|
| `imu-onset` | 917 | 1,022 | 1,159 | 244 / 243 | 139 / 138 |
| `restart-onset` | 917 | 1,022 | 1,159 | 244 / 243 | 139 / 138 |
| `veto-before` | 915 | 1,022 | 1,159 | 246 / 245 | 139 / 138 |

The [plant](../../runtime/src/tilt_plant11.cpp) checks its state after every substep. **Roll magnitude above 0.40 rad triggers an alert. Roll rate magnitude above 4 rad/s rejects the attempted step.** These events happen at different times. The last trial values are finite in all six cases. The [commit logic](../../simulation/continuation/motion12.cpp) preserves the last valid sample and changes only its status. Counting that sample as another motion step would count an alert twice. No crossing speed or touchdown state is available.

The tool starts from the last committed body and actuator state and the original request. It advances the [independent dynamics](../../simulation/reference/dynamics.py) with 2, 16 and 256 substeps per 5 ms. The predicted intervals for the first domain exit must overlap, with roll rate alone outside bounds. `refined_substep` is the first failing substep on the 256-part grid, numbered from one. It gives neither a measured physical time nor a model error bound. [Mutation tests](test_stops.py) challenge the status and commit counts.

## Evidence limits

| Hazard | Counterexample | Evidence still needed |
|---|---|---|
| F01 Propulsion | A short pulse, a persistent ceiling and a complete loss may give similar local feedback | Independent actuator status, effectiveness estimation and justified recovery criteria |
| F02 Control | Backup can reduce holds while increasing crossing speed. `high-mirror-rate` crosses at about 2.51 m/s versus about 2.09 m/s originally | Validated attitude, yaw and lift margins, ground contact and load models |
| F03 Navigation | Shared drift across all three sources, early anchor loss or tracker interruption | Independent error bounds, timing assumptions and integrity monitoring |
| F04 Authority | The same early packets precede a change to a compatible but blocked pair in one case | Independently justified readmission and timing guarantees |
| F05 Dependencies | One common missing inertial sample still causes a numerical stop | Physical fault domains, independent time bases and recoverability analysis |

The [report mutation tests](test_recovery.py) and [packet mutation tests](test_prefix.py) reject suppressed failures, altered digests and shifted timing. Hashes cannot authenticate origin. This study provides no physical isolation, RTOS timing, occupant protection or pilot response validation. All 53 parent requirements, seven hazards and twelve gates remain `OPEN`. All 13 physical tests remain `NOT_RUN`.
