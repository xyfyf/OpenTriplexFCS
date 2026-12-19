# Synthetic IRQ and DMA races on the Cortex-R5 instruction model

[简体中文](IRQ.zh-CN.md) · [Original polling experiment](README.md) · [Simulation overview](../README.md)

**A sample can expire while the consumer waits.** In the `service-only` negative control the DMA record is 26 virtual ticks old at interrupt service, 158 at the task decision and 179 at the publication write. Checking its age again in the task prevents that publication. A second adverse case remains. A record accepted exactly at the 96-tick decision limit reaches the publication register at age 117.

## Run offline

Use the repository root and Python 3.10+. The first command needs only the standard library. The instruction run uses Zig 0.13.0, Unicorn 2.1.4 and pyelftools 0.33 on the Python import path. Use a fresh directory outside the checkout for the optional receipt.

```sh
python3 -B simulation/peripheral/test_irq.py
python3 -B simulation/peripheral/irq.py --zig zig --out ../peripheral-irq
python3 -B simulation/peripheral/irq.py --zig zig --readback --out ../peripheral-readback
```

Omit `--out` for console output only. Each instruction run builds one freestanding big-endian ARM ELF in temporary storage outside the checkout, uses a fresh CPU per case, then removes the temporary copy. The default command runs the original 22 cases including two expected `ADVERSE` expired publications. The final command builds a [separate readback image](#sink-readback) for 17 cases including one expected false report. The optional `receipt.json` records source and image hashes, compiler flags, versions, stimuli, tick positions and decisions. Console ages are in service, decision and write-attempt order. A missing observation appears as `None` on screen and `null` in JSON. An unexpected outcome, lost context or a 2,048-hook budget overrun fails the run.

## What the processor executes

1. [irq.cpp](irq.cpp) installs an eight-slot vector table at the ELF entry, sets separate IRQ and supervisor stacks and clears the initially dirty BSS. The task starts DMA request 23 with IRQs masked. It sets and clears the ARM CPSR I bit with `cpsid i` and `cpsie i`.
2. [irq_model.py](irq_model.py) writes three big-endian words to the ELF buffer in one transfer. These are the wrapping timestamp, sample value and request ID. Completion raises a pending level. A mask or line delay can defer service.
3. **Interrupt entry is synthetic.** [irq.py](irq.py) stops Unicorn at an eligible instruction boundary. It selects IRQ mode, sets the I bit, supplies SPSR and banked LR, and resumes at `0x10018`. The ARM code executes the vector branch, stack save, mailbox copy, acknowledgement, restore and `subs pc, lr, #4`. The harness checks the resumed PC, CPSR, r0–r12, supervisor SP and LR. A dropped acknowledgement keeps the level asserted. The next entry acknowledges again without recopying the record.
4. The foreground task reads its mailbox and timer. It does not poll DMA status. Timeout takes priority at elapsed time ≥320, followed by the request ID check and the unsigned age check. The default policy checks age at a final timer read with IRQs masked. The weaker experimental branch uses the service read. Cancellation clears pending events and prevents a future transfer.

Each instruction hook advances one synthetic tick, including a preempted attempt. A delayed invocation and interrupt service both consume this budget. DMA is processed before dispatch and before a same-tick MMIO instruction. All registers are synthetic 32-bit words at `0x40000000`. This ELF has its own register meanings.

| Offsets | Operation |
|---|---|
| `0x00`, `0x04` | Read wrapping timer and timer value captured at DMA start. |
| `0x08`, `0x0c` | Write buffer address and request ID. Write 0 to control to cancel. |
| `0x10`, `0x14` | Read pending in IRQ context and write 1 to acknowledge. |
| `0x18`, `0x1c` | Write sample and terminal result. |
| `0x20`, `0x24`, `0x28` | Read earliest unmask and consumption ticks relative to start, then service-only policy flag. |

## Default image observations with the stated versions

DMA starts at tick 56. Ticks in the table are absolute unless identified as ages or elapsed time. Timer wrap affects firmware arithmetic while harness event positions remain monotonic.

| Cases | Observed behavior |
|---|---|
| `nominal`, `timer-wrap` | Service / decision / publication ages 26 / 50 / 71 in both runs. |
| `masked-pending`, `masked-timeout` | DMA completes at 88. Unmasking at 104 delivers the pending event. Keeping IRQs masked gives no entry and cancellation at 387. |
| `line-delay`, `ack-retry` | A 60-tick line delay gives decision age 106 and rejection. Losing the first ACK gives entries at 88 and 124, a single service sample and one publication. |
| `old-request` | The fresh record for request 22 is rejected. |
| `age-limit`, `age-over`, `future-stamp` | Decision age 96 is accepted but age at publication is 117. Ages 97 and 4,294,967,295 (one tick ahead) are rejected. |
| `service-only`, `consumer-recheck` | The same delay yields ages 26 / 158. Only the weak branch publishes. |
| `no-dma`, `before-deadline`, `deadline` | No DMA gives a timeout read at 376. Completions at 375 and 376 both take an IRQ and miss the task deadline. |
| `after-timeout-read` | The task reads elapsed 320 at 376. IRQ entry at 377 precedes cancellation at 420. No publication. |
| `cancel-collision`, `after-cancel` | Completion at 384 is cleared by a same-tick masked cancel. A transfer due at 385 never writes. |
| `sink-limit`, `sink-over` | The optional receiver accepts write age 96 and rejects 97. The task attempts both writes. |
| `sink-recheck`, `sink-service-only` | The receiver rejects the same writes at ages 117 and 179 that the two adverse controls accepted. |

## Additional hardware assumption in the default image

Only the last four cases enable `sink_guard`. The synthetic receiver retains the timestamp associated with the single outstanding transfer. It uses the same clock domain and compares unsigned age against 96 atomically at the write. The ARM task and its timing are unchanged. The firmware still reports `task_result=1` because this interface has no rejection feedback. Inspect `write_attempt`, `age_at_write`, `sink_rejected` and `published` separately. The test assumes trustworthy sample identity, timestamp retention, clock behavior and atomic gating. It leaves the physical implementation, the response to a missing update and the remaining timing margin open.

The harness calibrates timestamp offsets and cancellation stimuli from the nominal and no-DMA runs. The firmware thresholds stay fixed. No physical controller triggers an IRQ here. This experiment cannot establish vector routing on a board, DMA/cache visibility, bus ordering, actual exception latency, worst-case execution time or safe publication deadlines. The two adverse cases remain open design questions.

<a id="sink-readback"></a>

## Bounded receiver readback

`--readback` adds `-DSINK_READBACK=1` and enables the age gate for every case. The ARM code issues a single write with IRQs masked. It then reads a synthetic 32-bit register at offset `0x2c` at most eight times. Each read atomically returns a request ID in bits 31–16 and a status in bits 15–0. A zero word means pending. The first nonzero word ends polling. No path retries a write or rolls it back.

| Observed by the ARM task | `task_result` | `task_report` |
|---|---:|---|
| Exact word `0x00170001` for request 23 | 5 | `accepted` |
| Exact word `0x00170002` for request 23 | 6 | `rejected` |
| Wrong ID, other nonzero word or eight zero reads | 7 | `unknown` |
| No write because of age, timeout or wrong DMA request | 2, 3 or 4 | `not-requested` |

The `opentriplex-synthetic-irq-readback-1` receipt separates the task's interpretation from the modeled receiver's action. Read `published`, `sink_rejected` and `outcome` for the action. `report_reads` gives each tick and raw word. `report_delay` counts ticks from the write, with the word visible on the due tick. A null delay suppresses the response. `report_override` substitutes a response without changing the gate. `report_disagrees` flags an explicit claim contradicted by the gate. An unknown result makes no claim and leaves delivery unresolved for the task.

| Cases with the readback image | Observation |
|---|---|
| `readback`, `write-limit`, `write-over`, `timer-wrap` | Service, decision and write ages in the first case are 26, 50 and 72. The receiver accepts age 96 and rejects 97, including across wrap. |
| `decision-limit`, `delayed-consumer` | This build writes one tick later than the default image. The gate rejects ages 118 and 180. Both return 6. |
| `stale`, `wrong-request`, `no-dma` | No write or report read. |
| `lost-accept`, `lost-reject` | Both return 7. Only the first write was published. |
| `last-accept`, `last-reject`, `too-late` | Write at tick 160. The eighth read at 223 sees a response delayed by 63 ticks. A response delayed by 64 misses that read even though the task returns at 232. |
| `old-success`, `bad-status` | Success for request 22 and status `0x0101` for request 23 both return 7 after one read. |
| `forged-success` | **ADVERSE**. The modeled sink rejects age 97. A forged matching success still produces result 5, with `published=null` and `report_disagrees=true`. |

Only the emulator can compare the report with the hidden gate decision here. A reused ID or a dishonest matching response can fool the task. The model assumes one outstanding transaction, ordered write and read transactions, a latched atomic response and finite MMIO access time. The bound counts reads. The 320-tick DMA decision deadline ends before this phase. Neither bound establishes physical bus timing, IRQ masking latency or an end-to-end deadline. Recovery from unknown delivery, response authenticity, reset behavior and safe request ID reuse remain open.
