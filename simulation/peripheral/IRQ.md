# Synthetic IRQ and DMA races on the Cortex-R5 instruction model

[简体中文](IRQ.zh-CN.md) · [Original polling experiment](README.md) · [Simulation overview](../README.md)

**A sample can expire while the consumer waits.** In the `service-only` negative control the DMA record is 26 virtual ticks old at interrupt service, 158 at the task decision and 179 at the publication write. Checking its age again in the task prevents that publication. A second adverse case remains. A record accepted exactly at the 96-tick decision limit reaches the publication register at age 117.

## Run offline

Use the repository root and Python 3.10+. The first command needs only the standard library. The instruction run uses Zig 0.13.0, Unicorn 2.1.4 and pyelftools 0.33 on the Python import path. Use a fresh directory outside the checkout for the optional receipt.

```sh
python3 -B simulation/peripheral/test_irq.py
python3 -B simulation/peripheral/irq.py --zig zig --out ../peripheral-irq
```

Omit `--out` for console output only. The harness builds one freestanding big-endian ARM ELF in temporary storage outside the checkout, runs all 22 cases on that same image with a fresh CPU for each, then removes the temporary copy. The optional `receipt.json` records source and image hashes, compiler flags, versions, stimuli, tick positions and decisions. Console ages are in service, decision and write-attempt order. A missing observation appears as `None` on screen and `null` in JSON. Two expected `ADVERSE` rows preserve expired publications. An unexpected outcome, lost context or a 2,048-hook budget overrun fails the run.

## What the processor executes

1. [irq.c](irq.c) installs an eight-slot vector table at the ELF entry, sets separate IRQ and supervisor stacks and clears the initially dirty BSS. The task starts DMA request 23 with IRQs masked. It sets and clears the ARM CPSR I bit with `cpsid i` and `cpsie i`.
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

## Observations with the stated versions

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

## Additional hardware assumption

Only the last four cases enable `sink_guard`. The synthetic receiver retains the timestamp associated with the single outstanding transfer. It uses the same clock domain and compares unsigned age against 96 atomically at the write. The ARM task and its timing are unchanged. The firmware still reports `task_result=1` because this interface has no rejection feedback. Inspect `write_attempt`, `age_at_write`, `sink_rejected` and `published` separately. The test assumes trustworthy sample identity, timestamp retention, clock behavior and atomic gating. It leaves the physical implementation, the response to a missing update and the remaining timing margin open.

The harness calibrates timestamp offsets and cancellation stimuli from the nominal and no-DMA runs. The firmware thresholds stay fixed. No physical controller triggers an IRQ here. This experiment cannot establish vector routing on a board, DMA/cache visibility, bus ordering, actual exception latency, worst-case execution time or safe publication deadlines. The two adverse cases remain open design questions.
