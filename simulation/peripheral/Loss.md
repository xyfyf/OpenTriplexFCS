# Outer-station loss evidence on Cortex-R5F

[简体中文](Loss.zh-CN.md) · [Virtual peripherals](README.md) · [Distributed simulation](../distributed/README.md)

**A restart can change which station a lane declares lost.** In `endpoint-reset`, all
three lanes identify station 0 at frame 1003. Lane 0 restarts at frame 1010 and
latches station 3 at frame 1021. The recorded receiver continues to exclude that
lane. A passing replay reproduces the wrong diagnosis.

## Reproduce

Run from the checkout root. The first command only needs Python 3.10+ and the
standard library. For the instruction run, the commands below use x86-64 Linux,
CPython 3.12 and [pinned wheels](requirements-linux-x86_64.txt) outside the checkout.
Use new directories.

```sh
python3 -B simulation/peripheral/test_loss.py
python3 -m pip install --only-binary=:all: --require-hashes -r simulation/peripheral/requirements-linux-x86_64.txt --target ../loss-wheels
export PYTHONPATH="$(realpath ../loss-wheels)"
zig="$PYTHONPATH/ziglang/zig"
python3 -B simulation/peripheral/loss.py --zig "$zig" --out ../loss-run
```

[loss.py](loss.py) checks Zig 0.13.0, Unicorn 2.1.4 and pyelftools 0.33. It builds a
fresh big-endian ARM ELF from [descent.cpp](../distributed/descent.cpp) and
[loss_task.cpp](loss_task.cpp) in temporary storage. It links only reachable routines
with the math sources supplied by Zig's musl distribution. Inlining and floating-point
contraction are disabled. [virtual.ld](virtual.ld) provides 16 KiB each for ROM and
RAM. The harness supplies the stack and enables VFP on the R5F model. A missing
return within 1,000,000 instructions fails that call.

Omit `--out` for console results. The optional `receipt.json` uses schema
`opentriplex-loss-instructions-1`. It records versions, compiler commands, source and
image digests, function entries, per-case input and output hashes, confirmations,
references and extrapolation use. No ELF is retained.

## What runs on ARM

Each step supplies local measurements, the proposed thrust and a publication outcome.
When extrapolation is enabled, `d13_coast` runs before the state is copied for a
trial. With a measured proposal, `d13_observe_loss` evaluates the evidence. A successful release commits
through `d13_published`. A failed release discards the trial and calls
`d13_interrupted` on the committed state. An interruption clears pending evidence
but preserves a prior diagnosis, reference and last published thrust. A simulated
cold restart clears the entire local descent history.

[loss_cases.py](loss_cases.py) checks the ARM report against the independent
[Python history](../distributed/descent_check.py), explicit publication anchors and
a constant-acceleration trajectory. Integer fields and structural zeros are exact.
The computed evidence tolerance is 1e-10, with 1e-12 for the analytic trajectory.

| Synthetic inputs | Observed result |
| --- | --- |
| Station 0 or 3, two warm-up publications | Three declining samples confirm at frame 4. The six-sample window confirms at frame 7. |
| Six declining intervals after 21 trim frames | Both `integrated` and `sustained` confirm at frame 26. A publication gap interrupts the window. |
| Final acceleration increase of 0.010 m/s² or a 110 N drop on the opposite side | Ordinary integration confirms. The additional `sustained` checks abstain in both mirrored tests. |
| Failed release at the prospective confirmation | The trial cannot update the latch or publication history. The next complete sequence confirms at frame 9. |
| Missing auxiliary pair, constant acceleration | At age 100 the estimate remains valid at −4.25 m and approximately 2 m/s. Step 101 invalidates it. |
| A 0.024 m/s² reduction in one acceleration sample | The compensated first check uses the mean of the two prior requests. Each tail check uses the lower of its two preceding requests. A boost on the suspect station itself cannot repair the tail. |
| Five 80 N drops and a final 300 N drop | `sustained` confirms. The compensated test finds no common decay across all 21 pairs and abstains on both sides. |

The 76 cases take 968 steps. The entry hooks count 965 calls to
`d13_observe_loss`, 955 to `d13_published`, 13 to `d13_interrupted`, 115 to
`d13_coast`, 30 to `common_decay` and 116 to `response_fraction`.

### Six-station history

In `compensated` mode the production C++ code sums all six requests from each
successful **local** publication. It estimates the response of the other five
stations using only earlier requests and completed measurements. The ARM bridge
copies the current six values into the action only after detection. The 216-byte
reply exposes all six published anchors, two older outer requests and the last
seven committed totals in time order. An interruption discards the window.
The independent checker sums the six values with `math.fsum` and reconstructs
the five-station demand by omitting the suspect station. It uses fractional
powers to check decay while the ARM code uses integer powers and bisection.
The trials include ring wrap, a rejected publication and a cold restart.

## Optional trace check

Build a local host simulator and use the [descent study](../descent/run.py) to
generate matching records. The [recovery study](../descent/recovery.py) supplies
the compensation and thrust-cap cases. For existing verified runs, use the
applicable `loss.py` command directly.

```sh
cmake -S . -B ../loss-host -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../loss-host --target triplex_node
python3 -B simulation/descent/run.py --build ../loss-host --id endpoint-reset --id precoast-93 --id precoast-94 --out ../loss-study
python3 -B simulation/peripheral/loss.py --zig "$zig" --trace ../loss-study/runs/endpoint-reset --out ../loss-trace
python3 -B simulation/descent/recovery.py --build ../loss-host --id cap-release-comp --id cap-asymmetric-comp --id late-detection-comp --out ../loss-recovery
python3 -B simulation/peripheral/loss.py --zig "$zig" --trace ../loss-recovery/runs/cap-release-comp --out ../loss-cap-release
python3 -B simulation/peripheral/loss.py --zig "$zig" --trace ../loss-recovery/runs/cap-asymmetric-comp --out ../loss-cap-asymmetric
python3 -B simulation/peripheral/loss.py --zig "$zig" --trace ../loss-recovery/runs/late-detection-comp --out ../loss-late
```

[loss_trace.py](loss_trace.py) accepts the matching case ID, `endpoint` descent,
`strict` recovery and no early latch. The supported evidence policies are
`sample`, `windowed`, `integrated`, `sustained` and `compensated`. Events are limited to
`station-loss`, `station-cap`, `restart`, `imu-drop`, `down-bias` and `tracker-drop`.
Compensation and station caps require `inertial_guard`. The direct inertial
sample must stand on its own. A missing sample cannot be reconstructed from the
detector's decision. Early latches and enabled `rate_backup` remain unsupported.
Use the [rate experiment](Rate.md) for a separate check of the local estimator. The verifier checks
file layout, sizes, digests and local tool versions, reruns the [distributed audit](../distributed/audit.py)
and recomputes the summary CSV. Its three fresh CPU instances then consume the
recorded OT12 proposals and reconstructed, quantized preceding feedback.

The sensor adapter uses the preceding interval to recreate encoder readings,
including the per-lane noise sequence, and synchronous auxiliary measurements.
No current plant outcome, cap, fault mask, receiver command or unquantized
plant state enters the ARM detector. Each lane's `six_station_publications`
counts complete local publications, even when that lane is never selected.

| Verified trace | Observed outcome |
| --- | --- |
| `cap-release-comp` | A 3,500 N cap lasts 20 frames. No lane latches in 660 frames. The integrated baseline latches at frame 513. |
| `cap-asymmetric-comp` | In 772 frames, lanes 0 and 1 latch station 0 at frames 513 and 519. Lane 2 never latches. There are 318 interrupted lane samples and 1,998 complete publications. |
| `late-detection-comp` | All three extrapolations expire at frame 501. All three lanes latch station 0 at frame 507. |

The maximum absolute discrepancy in the recorded evidence and extrapolation
fields is zero for these three traces. The short cap and the asymmetric cap
also show why a diagnosis cannot establish that a station lost all thrust.

In both `precoast-93` and `precoast-94` the three lanes confirm at frame 2569. In the
former the last valid estimate is 100 steps old. In the latter it expires at that
frame. Lane 0 consequently records references of 2.4872 and 1.5121 m/s respectively.

**Limits.** The `trace` receipt distinguishes acceleration taken from inertial telemetry
and acceleration supplied by the recorded evidence itself. Sensor or control failures
without published proposals replay only the committed interruption. The trace cannot
reconstruct the discarded computation. A recorded `coast_control` request does not
exercise the controller on ARM. The experiment does not run the complete lane,
sensor acquisition, height monitor, control allocation, release gate, receiver or
plant on ARM. Receipts are unsigned. No engine from a record is loaded or authenticated.
The results provide no board timing, closed-loop safety or certification evidence.
