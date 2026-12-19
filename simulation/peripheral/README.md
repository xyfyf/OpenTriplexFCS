# Virtual timer, DMA and watchdog

[简体中文](README.zh-CN.md) · [IRQ, DMA and receiver feedback](IRQ.md) · [Outer-station loss evidence](Loss.md) · [Vertical-rate backup](Rate.md) · [Simulation overview](../README.md)

Run one freestanding C++20 task on the big-endian Cortex-R5 instruction model in Unicorn.
The task polls an invented memory-mapped device. A Python harness injects faults
and checks whether the task publishes a two-word DMA sample. All scenarios use
the same ELF image.

## Reproduce

Run from the repository root with Python 3.10 or later. The first command only
tests the device model and needs the standard library.

```sh
python3 -B simulation/peripheral/test_model.py
```

For instruction replay, the tested tools are Zig 0.13.0, Unicorn 2.1.4 and
pyelftools 0.33. With the Python packages on the import path, run

```sh
python3 -B simulation/peripheral/replay.py --zig zig --out ../peripheral-run
```

Use a new output directory, or omit `--out` for console results only.
`--zig` can also name a local executable. The harness builds the ELF in a
temporary directory and removes it on exit. A successful run writes
`receipt.json` with source and ELF hashes, compiler arguments, tool versions,
stimuli, boot ticks, DMA status and publication results. Assertion failures or
the 2,048-instruction cap fail the run. The cap never counts as a watchdog reset.

## Execution model

[startup.cpp](startup.cpp) sets the stack pointer and clears BSS before reading the
reset cause. The harness fills RAM with `0xa5` before each boot. [virtual.ld](virtual.ld)
places code at `0x10000` and RAM at `0x20000`, each with 16 KiB.
The instruction hook advances the virtual oscillator once before each attempted
ARM instruction. The timer can freeze independently. The watchdog expires 256
ticks after arming, before a simultaneous DMA completion. On expiry the harness
starts a new CPU instance at the same ELF entry and retains only the reset cause.

All MMIO accesses are 32-bit words at `0x40000000` plus the following offsets.

| Offset | Access | Meaning |
| --- | --- | --- |
| 0x00 | Read | Wrapping timer |
| 0x04 | Read | Cold boot 0 or watchdog reset 1 |
| 0x08 | Write | DMA destination, restricted to the ELF sample buffer |
| 0x0c | Write | Start 1 or cancel 0 |
| 0x10 | Read | DMA complete bit |
| 0x14 | Write | Watchdog interval, zero disarms |
| 0x18 | Write | Published sample value |
| 0x1c | Write | Task result and stop signal |

[model.py](model.py) transfers a big-endian timestamp and value `0x1248abcd`
into RAM once. [replay.py](replay.py) converts the little-endian integer words
used by Unicorn's MMIO callbacks. The C++ task checks elapsed time before consuming
a completion. It uses unsigned 32-bit differences for short intervals across wrap.
Freshness refers to the timer read at the decision poll, before publication.

## Observed instruction replay

The following results used the versions above. Tick counts can change with the
compiler. The harness measures normal polling latency to place samples on the
64 and 65 age boundaries. It uses the first timeout poll of the missing-DMA
run to schedule the deadline collision.

| Case | Observed outcome | Published | Boot ticks |
| --- | --- | --- | --- |
| nominal | Fresh, age 6 | Yes | 91 |
| timer-wrap | Fresh across wrap | Yes | 91 |
| age-limit | Fresh, age 64 | Yes | 91 |
| age-over | Stale, age 65 | No | 91 |
| future-stamp | Future by one tick, rejected | No | 91 |
| no-dma | Timeout and cancellation | No | 145 |
| deadline-priority | Completion at first expired poll, cancelled | No | 145 |
| frozen-timer | DMA done with unchanged timer, rejected | No | 82 |
| watchdog | Frozen timer and missing DMA, restart and stop | No | 287 + 33 |

The 96-tick wait limit was observed on the first expired poll at elapsed tick
97. This is an instruction and state-transition experiment. The MMIO map, DMA
timing, oscillator and reset sequence are synthetic. The experiment provides no
board startup, interrupt, cache-coherency, real-time, physical or certification
evidence. It runs without an operating system or physical device access.

## OT12 receiver on Cortex-R5F

**Three lanes can each increase thrust by 800 N while the selected request rises by 860 N.**
The changed tilt proposals move the winning lane from 0 to 2. With the same six packets,
station 0 goes from 3,900 to 4,760 N without the local limit and to 4,700 N with it.
Two subsequent holds in the high-thrust test leave the latch at 4,700 N. The next
accepted request advances it to 5,500 N.

Run the standard-library tests and then the big-endian instruction campaign.
For the Linux x86-64 CPython 3.12 setup, use the pinned wheels in
[requirements-linux-x86_64.txt](requirements-linux-x86_64.txt) outside the checkout.

```sh
python3 -B simulation/peripheral/test_receiver.py
python3 -B simulation/peripheral/receiver.py --zig zig --out ../receiver-run
```

[receiver.py](receiver.py) compiles the [receiver](../distributed/receiver.cpp),
[transport](../../hardware/sil/transport12.cpp), [ballot](../../runtime/src/vote11.cpp)
and [bounds checks](../../runtime/src/publication11.cpp) as C++20. The ARM entry points
and shared buffers use C linkage. Zig compiles its bundled musl sources as C.
The [linker script](virtual.ld) rejects dynamic initialization and initialized data.
The freestanding link retains
the reachable code, including Zig's bundled musl `fabs` and `fmax` and compiler memory
routines. Inlining and floating-point contraction are disabled. [receiver_task.cpp](receiver_task.cpp)
opens one local receiver at frame zero and calls `d13_decide` for each batch. The harness
provides the stack, enables VFP in the R5F instruction model and writes complete 272-byte
OT12 copies plus ingress metadata to virtual RAM. The 1,000,000-instruction cap per call
detects a missing return. No incoming ELF or binary is accepted as the receiver.

[receiver_cases.py](receiver_cases.py) generates a bitwise CRC-32C. A separate
[Python witness](../distributed/ballot.py) computes the expected votes and latches.
The fault cases specify surviving sources and rejection counts independently. The harness
compares the 15 decision fields and next frame byte for byte. A fresh `--out` directory
receives `receipt.json` with source, ELF, text and input hashes, build flags, versions,
function entry counts and decisions. Omit `--out` for console results.

| Cases | Checked behavior |
| --- | --- |
| `switch-0` through `switch-9`, `unlimited` | All six thrust/tilt pairs, four surfaces, lane changes, two or one compatible pair, holds and recovery. |
| `integrity` | CRC faults on either path, duplicate copies, conflicting valid bodies, both copies lost to CRC and continued exclusion. |
| `restart`, `age` | Invalid new-boot proposals, stale boot replay, rejoin on clean observation 20, reopening in used RAM, 200 µs accepted and 201 µs rejected. |
| `strict`, `one-frame`, `two-clean` | After 20 complete frames and one frame with one surviving lane, the strict receiver still holds at frame 23. The two optional policies resume at frames 21 and 23 respectively. |

The 17 cases cover 223 decisions and 1,323 copies. Two deferred copies are inspected
again, giving 1,325 entries each to `n12_receive` and `n12_crc32c`. The model observes
453 entries to `m11_pick`.

### Optional distributed trace

After [building triplex_node](../distributed/README.md), generate one local case with
[the descent runner](../descent/run.py). Skip the first command for an existing case.

```sh
python3 -B simulation/descent/run.py --build ../ot-host --id endpoint-reset --out ../receiver-study
python3 -B simulation/peripheral/receiver.py --zig zig --trace ../receiver-study/runs/endpoint-reset --out ../receiver-trace
```

`--trace` adds ten independent receiver instances. [receiver_trace.py](receiver_trace.py)
accepts a directory matching the case ID, `endpoint` descent, `strict` recovery,
no `latch_us` and only `station-loss` or `restart` events. It checks regular files,
sizes, input digests and the local verifier hashes, recomputes the CSV and observed
results, and replays the recorded A/B bytes at release +100/+200 µs. The receipt
adds an aggregate `trace` object. The `endpoint-reset` run covered 1,738 frames,
17,380 decisions and five limited commands. The largest adjacent thrust difference
was 800.0000000000005 N with binary64 rounding.

Receipts are unsigned. The harness neither executes nor verifies the originating
engine binary. Use the distributed verifier separately. This experiment exercises
receiver instructions in isolation. It provides no board startup, IRQ/DMA integration,
physical timing, plant response, whole-vehicle safety or certification evidence.
