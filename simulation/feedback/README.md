# Time alignment of thrust feedback after station loss

[简体中文](README.zh-CN.md) · [Distributed SIL](../distributed/README.md) · [Timing sensitivity](../sensitivity/README.md) · [Static limits](../authority/README.md)

**A 15 ms feedback delay can make three healthy stations look failed.** In the baseline climb record, station 0 loses thrust at frame 1000. Comparing a delayed measurement with the most recent local proposal makes every lane flag stations 2, 4 and 5 as well. Using the sample timestamp removes those nine false lane–station alerts in this record. A stale value carrying a fresh timestamp defeats that protection.

This offline experiment reads existing records. It does not alter the simulation, issue commands, exclude stations or prove that the aircraft can recover.

## Reproduce

Use Python 3.10+ and the standard library from the repository root. If the current [distributed runner](../distributed/run.py) has already produced a local D307 run, start at the fourth command. Keep all generated evidence outside the repository.

```sh
cmake -S . -B ../ot-host -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-host --target triplex_node
python -B simulation/distributed/run.py --build ../ot-host --out ../ot-records
python -B -m unittest discover -s simulation/feedback -v
python -B simulation/feedback/run.py --run ../ot-records
python -B simulation/feedback/run.py --run ../ot-records --json
```

The last two commands are alternative displays of the same full check. Both read seven fixed cases, 5,358 recorded intervals and 34 feedback trials, each evaluated with both timing rules. A zero exit code means that the recorded contrasts, including the missed detections, reproduced. A mismatch returns 1. Invalid arguments return 2.

In three fresh Python processes, median wall time for the JSON check was 5.806 s on Windows with Python 3.12.14 and 7.485 s on Linux under WSL with Python 3.12.3. The 14 tests passed on both hosts. Parsed JSON matched across hosts. These times include interpreter startup and exclude record generation.

## What the diagnostic can see

Each [shadow monitor](monitor.py) gets only its own previously transmitted six thrust proposals, generation, local clock and a simulated six-station readback with quality and time information. The [reader](evidence.py) converts recorded actuator thrusts into half-newton counts, rounding ties up as in [lane.cpp](../distributed/lane.cpp). The three monitors share the same underlying sensor model. A unanimous result can reflect a common readback error.

An input frame lasts 5 ms. Proposal `u[k]` acts over interval `k` in this discrete model. The resulting readback is stamped `s = k + 1`. If it reaches the monitor at boundary `t = s + d`, the **recent** rule compares against `u[t−1]` and the **aligned** rule against `u[s−1]`. The terminal plant sample is never presented to a fictitious extra lane tick. The transport experiment delays only the readback sent to these offline observers. The original control loop and packet timing remain unchanged.

Both rules require consecutive valid samples, a trusted timestamp and an age of zero through five frames. Five is the study's chosen history depth. Expired, duplicate, reordered, future or invalid samples break the evidence sequence. A missing proposal or sender restart also clears proposal history. Skipped comparisons are unassessed. They provide no evidence that a station is healthy.

The loss screens adapt [M11's actuator checks](../../runtime/src/mission11.cpp). Here the local proposal can differ from what a receiver adopted. Both screens use quantized thrust. Let `p` and `q` be the preceding and current readings in N and `u` the chosen local proposal. Both screens require `u > 300 N`.

- Compute `b = p + c × (u − p)` with `c = 0.222` for a decrease in request relative to the reading and `0.019` otherwise. After three consecutive comparisons with `q < b − 4 N` and `q < p − 3 N`, flag a suspicion if `q < 0.90u` and `q < 3400 N`.
- A second screen flags 18 consecutive comparisons with `q < 0.25u`.

Only the [scoring stage](run.py) uses the injected station-loss interval, actual receiver selection and delivered thrust for diagnostics. The upstream evidence audit independently checks the complete record. Neither the applied command nor a failure mask enters the monitor.

## Observed results

Each number of false alerts counts distinct **lane–station pairs**, once per trial. A repeated alert for the same pair does not increase the count. A true hit first becomes possible at boundary 1001. Detection time is the receiving boundary, measured from the beginning of interval 1000. All three lanes detected station 0 at the boundary shown for the ordinary delay cases.

| Record | Delay | Recent false pairs | Aligned false pairs | Aligned first detection |
| --- | ---: | ---: | ---: | --- |
| `loss-during-climb` | 0 ms | 0 | 0 | 1003 · 15 ms |
| `loss-during-climb` | 15 ms | 9 | 0 | 1006 · 30 ms |
| `loss-during-climb` | 25 ms | 9 | 0 | 1008 · 40 ms |
| `loss-feedforward` | 0 ms | 0 | 0 | 1003 · 15 ms |
| `loss-feedforward` | 15 ms | 8 | 0 | 1006 · 30 ms |
| `loss-feedforward` | 25 ms | 9 | 0 | 1008 · 40 ms |

In the baseline 15 ms test, the recent rule first flagged healthy stations 4 and 5 at boundary 1045 and station 2 at 1052 or 1053. The following controls probe different failure modes using fixed observation boundaries.

| Trial | Readback change | Aligned outcome |
| --- | --- | --- |
| `swap3` | Exchange samples 1001 and 1002 in the 15 ms stream | Detection at 1009 on all lanes, no false alerts |
| `frozen_stamp` | Repeat sample 1000 and its timestamp | All three miss the loss. Later samples are unusable |
| `frozen_value` | Repeat just the station 0 value from sample 1000 with advancing timestamps | All three miss the loss despite continued comparisons |
| `untrusted` | Mark timestamps after 1000 as untrusted | All three miss the loss. The monitor declines comparison |
| `misstamped3` | Give each 15 ms old measurement its arrival time and mark it trusted | False alerts return, 9 baseline and 8 with feedforward |
| `expired6` | Deliver all samples six frames late | Zero valid comparisons and three missed detections |
| `false_decay` | On `gap-strict`, let only the station 0 readback decay after sample 400 with a 45 ms time constant | All lanes falsely flag station 0 at 403 without a physical loss |

The five controls with no physical station loss produced no alerts with fresh or correctly aligned 15 and 25 ms feedback. In `gap-strict` a thrust endpoint held for 600 frames, versus one in `gap-revalidate`. In `station-split` different thrust endpoints selected different lanes for 17 frames, versus zero in `isolated-view`. In `late-task` a lane stopped sending and restarted. These cases exercise a local proposal's uncertain adoption. They cannot rule out future false alarms when another lane wins. The [isolation test](test_feedback.py) gives the monitor identical local data under different physical labels and receiver choices. The alerts stay identical while their scores change.

## Evidence and limitations

The JSON schema is `opentriplex-feedback-shadow-1`. Under each trial, `hits` and `false` contain the first `[lane, station, boundary]` in each category. `missed` lists `[lane, station]` pairs with no correct alert. `comparisons` and `unassessed` count lane boundaries. The separate `adoption` fields count all recorded intervals, including the last. `not_selected` counts individual sent station thrusts where the endpoint held or chose another lane. `different_thrust` counts numeric differences from the applied request. A different source can still send the same value.

The reader uses [record layout checks](../records.py) before and after reading, compares the trusted scenarios and tool hashes, requires one common engine digest, reconstructs the summary from the trace, and repeats [independent numerical integration](../reference/README.md). It neither loads code from a result directory nor launches a recorded binary. Receipts are unsigned. These checks cannot authenticate the producer or prevent a concurrent writer. Use stable, local records and the original tool versions.

Readbacks are quantized from synthetic plant state. The injected faults affect only the diagnostic copy. Real sensor independence, trustworthy timestamping, the identity of the applied proposal, physical actuation delay and closed-loop consequences remain unverified. Treat these outcomes as evidence about this observer's limitations, without flight or isolation credit.
