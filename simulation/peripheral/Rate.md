# Vertical-rate backup on Cortex-R5F

[简体中文](Rate.zh-CN.md) · [Virtual peripherals](README.md) · [Station loss](Loss.md) · [Distributed simulation](../distributed/README.md)

**In `common-rate`, all three estimators become ready at frame 919. The first
recorded use is at frame 923.** The four intervening samples per lane separate
availability from actual use. Another case, `delay-4-both`, records 1,482 ready
lane samples with zero uses.

## Reproduce

Run from the checkout root. The first command only needs Python 3.10+ and the
standard library. The instruction run uses x86-64 Linux, CPython 3.12 and
[hash-pinned wheels](requirements-linux-x86_64.txt). Use trusted tools and new
directories outside the checkout. Keep temporary files and caches there too.

```sh
python3 -B simulation/peripheral/test_rate.py
python3 -m pip install --only-binary=:all: --require-hashes -r simulation/peripheral/requirements-linux-x86_64.txt --target ../rate-wheels
export PYTHONPATH="$(realpath ../rate-wheels)"
zig="$PYTHONPATH/ziglang/zig"
python3 -B simulation/peripheral/rate.py --zig "$zig" --out ../rate-run
```

[rate.py](rate.py) and the [shared runner](r5f.py) check Zig 0.13.0, Unicorn
2.1.4 and pyelftools 0.33. They compile [rate_backup.cpp](../distributed/rate_backup.cpp),
[rate_task.cpp](rate_task.cpp) and the bundled musl `fabs` into a temporary big-endian
ARM ELF. The runner enables VFP and checks the code, buffers and stack against
[virtual.ld](virtual.ld). A step must enter `d13_rate_backup` exactly once and
return within 1,000,000 instructions. No executable comes from a record.

## What runs on ARM

Each lane retains its own C++ estimator. The 48-byte input contains a local tick,
validity, trust, reset, two vertical speeds, tracker position and acceleration.
Tick zero clears local memory. The 72-byte reply contains six state fields and
six binary64 values, including the independent integral, correction, initial
jump and output. There is no publication bit on either side of the ARM mailbox.

[The 35 synthetic cases](rate_cases.py) take 4,214 steps. Every step is checked
against the [independent Python history](../distributed/rate_check.py).
Flags, counters and inactive zeros must match exactly. The absolute tolerance
for live values is 1e-10, tightened to 1e-12 for the analytic checks.

| Input | Expected outcome |
| --- | --- |
| Trusted, fresh start at −0.05 m/s and 0.01 m | The cold integral starts. A missed first sample or joint bias from launch prevents later anchoring. |
| 39 or 40 clean samples followed by a joint step | Only 40 qualify. A step of exactly 0.205 m/s falls short. Positive and negative offsets are exercised. |
| Persistent bias, 5 ms samples | Ages 1 and 2 remain unavailable. Age 3 becomes ready. Age 1,600 still qualifies. The next sample pulses refusal. |
| Gap, invalid IMU, acceleration magnitude of 35 m/s² or integral reaching 15 m/s | The cold anchor is lost. A rate disagreement alone permits a new clean window. |
| Both speeds return together | A single recovery pulse clears the prediction. A gradual joint drift followed by a return cannot qualify as a new jump. |
| One 2 mm tracker count at age 40 | The filtered rate is 0.001 m/s. The cold integral stays at zero. A 7 mm endpoint residual difference passes at age 92. A separate 8 mm case fails. |
| Acceleration switches to 1 m/s² | The first increment is 0.0025 m/s, then 0.005 m/s each sample. |

## Check an audited host trace

Generate the [recovery case](../descent/recovery.py) with a trusted host build.
The verification command replays the host C++ lanes and plant. The last command
runs the ARM cases again and then reads the single case directory.

```sh
cmake -S . -B ../rate-host -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../rate-host --target triplex_node
python3 -B simulation/descent/recovery.py --build ../rate-host --id common-rate --out ../rate-input
python3 -B simulation/descent/recovery.py --build ../rate-host --id common-rate --verify ../rate-input --replay
python3 -B simulation/peripheral/rate.py --zig "$zig" --trace ../rate-input/runs/common-rate --out ../rate-trace
```

[The record reader](r5f_trace.py) checks paths, file sizes, case ID, local
tool and input digests, runs the [distributed audit](../distributed/audit.py)
and recomputes the summary CSV. [The replay](rate_trace.py) reconstructs each
lane's two speeds and tracker position from the unmodified navigation reading,
the preceding plant state, quantization and local events. It uses the audited
inertial measurement and height selection for validity and trust. A restart
clears the lane and prohibits anchoring in a later generation. The input
does not depend on the recorded backup vector or on the transmitted packet.

This path accepts `endpoint`, `strict`, height checks, rate and inertial guards,
dual windows, 500 ms extrapolation, `coast_control` and `rate_backup`. Evidence
may be `sample`, `windowed`, `integrated` or `sustained`. Events are limited to
`station-loss`, `restart`, `imu-drop`, `monitor-veto`, `task-late`, `tracker-drop`,
`down-bias`, `primary-drift`, `doppler-bias`, `tracker-bias` and `tracker-drift`.
The reader rejects early latching, lane pauses, station caps and network faults.

The [host worker](../distributed/worker.cpp) reports `used` for a ready backup only
when the lane publishes, a loss diagnosis is active and the height source is
unavailable. A control rejection or veto may advance the local estimator without
using its output. The replay checks this condition against the recorded bit.
The 1,555 frames of `common-rate` produce 4,665 ARM entries, 1,908 ready samples,
1,896 recorded uses and 12 ready samples without use. The maximum absolute
difference from the two recorded rates was zero.

Omit `--out` for console results. The optional `receipt.json` uses schema
`opentriplex-rate-instructions-1`. It records tool versions, compiler and
source digests, commands, image hashes, function counts and mailbox hashes.
Synthetic records only report local state. The optional `trace` section includes
`ready_count`, `recorded_used_count` and `ready_but_unused_count` summed over lanes,
plus per-lane first frames, refusals, recoveries and errors.

**Scope.** Receipts are unsigned. The host supplies measurement and publication
evidence. The ARM image omits sensor acquisition, height selection, allocation,
release logic, voting and the plant. Recorded use alone cannot establish actuator
application, hardware timing, flight safety or certification.
