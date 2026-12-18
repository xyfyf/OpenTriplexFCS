# Virtual timer, DMA and watchdog

[简体中文](README.zh-CN.md) · [IRQ, DMA and receiver feedback](IRQ.md) · [Simulation overview](../README.md)

Run one freestanding C task on the big-endian Cortex-R5 instruction model in Unicorn.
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

[startup.c](startup.c) sets the stack pointer and clears BSS before reading the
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
used by Unicorn's MMIO callbacks. The C task checks elapsed time before consuming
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
