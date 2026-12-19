# What happens after a propulsion station fails?

[简体中文](README.zh-CN.md) · [Simulation guide](../README.md) · [Test matrix](conditions.csv) · [Transient loss, derating and rate backup](Recovery.md) · [Independent safety review](../../assurance/simulation/Descent.md)

**Isolation alone made this descent faster.** At five seconds in a synthetic climb, station 0 loses thrust. Removing it from the allocation cuts peak roll but increases the down speed at the reference plane from 2.53 to 3.58 m/s. A separate active descent experiment brings the speed to 1.10 m/s. It still exceeds allocation residual thresholds for 405 frames. A lower crossing speed cannot establish a safe landing.

The [distributed model](../distributed/README.md) runs three C++ flight computer processes, ten receiver processes and one six-degree-of-freedom aircraft process. This study adds optional lane-local detection, control and receiver policies. The default route and existing cases remain available.

## Reproduce the comparisons

From the repository root use CMake 3.20+, Ninja, a C++20 compiler and Python 3.10+. Choose new output paths outside the source tree. On Windows see the [compiler setup](../../docs/v012/Guide.md) and use `py -3` if appropriate.

```sh
cmake -S . -B ../ot-host -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-host --target triplex_node
python3 -B simulation/descent/run.py --build ../ot-host --out ../ot-descent --view ../descent.html
python3 -B simulation/descent/run.py --build ../ot-host --verify ../ot-descent --replay
python3 -B assurance/simulation/descent.py --study ../ot-descent
python3 -B assurance/simulation/test_descent.py --study ../ot-descent
```

Open `../descent.html` locally and choose English. Comparison 04 starts on station 5 at frame 405. Check the two request steps as the source changes. In comparison 09 select the false latch. In comparison 14 inspect the age of the last auxiliary height sample. The plots align by loss onset. A numerical stop has no new state and each trace stops independently. Use the arrow keys on the slider for one frame at a time. The browser requires no network, packages or server.

The [runner](run.py) builds standard scenario files under `cases/`, individual records under `runs/` and a 70-column `descent.csv`. `--verify` recomputes ballots, motion, flags, local diagnoses and the report against the same selected inputs and tool digests. `--replay` additionally executes the trusted local lane and plant binaries. Keep the build separate from the evidence. No downloaded engine is needed. The local receipts are unsigned.

| Selection | Cases | Attempts | Completed steps | GROUND | HORIZON | NUMERIC | Approximate records |
|---|---:|---:|---:|---:|---:|---:|---:|
| Default | 29 | 56,976 | 56,974 | 25 | 2 | 2 | 281 MiB |
| `--full` | 339 | 706,381 | 706,376 | 317 | 17 | 5 | 3.4 GiB |

```sh
python3 -B simulation/descent/run.py --build ../ot-host --out ../ot-339 --full
python3 -B simulation/descent/run.py --build ../ot-host --verify ../ot-339 --full --view ../all-descent.html
python3 -B simulation/descent/run.py --build ../ot-host --out ../ot-switch --id local-400 --id endpoint-400
python3 -B simulation/descent/run.py --build ../ot-host --out ../ot-lag --family response
python3 -B -m unittest discover -s simulation/descent -v
python3 -B simulation/distributed/test_descent_check.py
```

Choose one of `--full`, `--family` or repeated `--id`, then repeat that selection during verification. The view requires all 29 default cases. It offers 18 pairs of traces and a searchable table for the full selection. The [matrix compiler](conditions.py) fixes input parameters, expected terminal status, attempts, first confirmation on each lane and counts of motion limits, holds, mixed commands and residual exceedances before the run. The independent review checks only the 29 default cases even when given the full set. Use the [cross-build comparison](../comparison/README.md) on the two `runs/` folders to inspect platform differences.

## Read the first five cases

A frame lasts 5 ms and numbering starts at zero. A `GROUND` terminal means down position reaches +0.75 m relative to the route origin. [Metrics](metrics.py) linearly interpolate the crossing instant and all three velocity components between committed states, then form horizontal speed. Times below start at mission launch. A `HORIZON` is a time limit. A `NUMERIC` attempt fails to advance the model. Neither yields a crossing speed.

| Case | Time s | Down m/s | Horizontal m/s | Peak abs roll rad | Holds | Mixed | Residual |
|---|---:|---:|---:|---:|---:|---:|---:|
| `base-1000` | 7.635268 | 2.531631 | 1.355722 | 0.146105 | 3 | 3 | 433 |
| `isolate-1000` | 9.886662 | 3.577637 | 0.352308 | 0.005301 | 0 | 0 | 975 |
| `direct-1000` | 8.687913 | 1.104839 | 0.011340 | 0.003957 | 0 | 0 | 386 |
| `local-1000` | 8.683201 | 1.104768 | 0.014191 | 0.004972 | 0 | 0 | 405 |
| `endpoint-1000` | 8.683201 | 1.104768 | 0.014191 | 0.004972 | 0 | 5 | 405 |

- A hold means at least one receiver retained a request. A mixed command differs from every complete transmitted offer when at least one exists. A residual frame includes an absolute error above 150 N of collective force or 150, 150 or 50 N·m of roll, pitch or yaw. These counts can overlap.
- In `direct-1000` the largest step on a healthy station is 2,924.45 N. In `endpoint-1000` the 800 N bound coincides with a peak roll residual of 8,790.75 N·m. Zero motion-limit flags in these five cases leave that tradeoff unresolved.
- `local-400` shows five switches with a request step above 800 N, including 817.67 N at station 5. `endpoint-400` limits the request at each receiver. Eight station-frame pairs are clipped and four frames have a mixed command. A held output never advances the limiter. The [virtual ARM receiver](../peripheral/README.md) also exercises this computation.
- The healthy set excludes any station affected at any time in a case. A wrong station count measures published activations on another station. It misses continued latching on the original station after a transient clears. Counts per station and counts per frame have different denominators.

## From measurements to a command

The [lane](../distributed/lane.cpp) observes synthetic instruments, thrust rounded to 0.5 N and tilt rounded to 0.00005 rad. The [detector](../distributed/descent.cpp) can use the lane’s own prior publications, IMU increments, estimated attitude and angular rates. It cannot read the failure mask, actual receiver selection, plant time constant or future samples. The optional `feedback_noise_n` injects deterministic errors bounded by 5, 25 or 50 N before quantization. `thrust_tau_ms` sets a plant lag between 45 and 250 ms.

1. **Detect.** Only stations 0 and 3 qualify at estimated speed below 3 m/s and all tilts at most 0.035 rad. Compare expected thrust response with feedback, check local vertical acceleration and integrate roll moment against the measured rate change. A gap discards provisional evidence. A confirmed loss persists until restart.
2. **Choose evidence.** `sample` uses successive declines. `windowed` adds initial uncertainty, an opposite-station check and a signed mean acceleration check. Both accept 3 or 6 frames. `integrated` uses six full intervals and eight points including the prior request. It propagates a conservative response from the first reading minus 50.25 N with gains 0.019 or 0.222 and compares the cumulative deficit on both sides. A single acceleration residual must stay below 0.150 m/s² and the absolute signed mean at most 0.070 m/s². The roll increment mismatch must stay below 0.0018 rad/s. Fixed model assumptions can be wrong.
3. **Set a demand.** `isolate` only removes the station. Active modes freeze normal trajectory integrators. At confirmation, for remaining height H and down speed w, the positive root of `0.021 T² + 0.036 w T = 0.036 H + 0.25` gives a heuristic time budget. The acceleration assumption of 1.55 m/s² yields one fixed descent reference bounded to 1.1–3.8 m/s. With zero CG offset, fixed route and mass 2,400 kg, the controller limits total upward demand to 23,500 N. It uses roll and pitch feedback, a mirrored yaw request shaped by the [static yaw boundary](../authority/Yaw.md) and a reduced yaw weight. The [allocator](../../runtime/src/tilt_law11.cpp) retains the original physical residual checks.
4. **Apply limits.** `direct` uses that allocation. `local` also bounds each remaining station against the same lane’s last published request by ±800 N. `endpoint` additionally bounds each of the six thrust requests against that receiver’s last actual request, even when switching source. No receiver knows the loss mask.
5. **Handle a short tracker outage.** With all [height checks](../distributed/Height.md) enabled, `coast_ms=500` carries the last accepted quantized position and Doppler pair with local acceleration for up to 100 continuous intervals. When down positions differ by more than 0.15 m, the one-time descent calculation uses a ±0.03 m band around the propagated position. `coast_control=true` applies the same constraint to a local tracking copy before confirmation. It leaves the unavailable indication and published navigation intact. A gap, restart or timeout invalidates propagation. These are experimental thresholds.

## Keep the adverse cases

- In 40 permanent losses at frame 917, varying outer station, lag and noise, `windowed` gives 14 differing confirmation patterns across lanes, 11 cases with holds and four numerical stops. With the same inputs `integrated` gives simultaneous confirmations, no holds and no motion-limit excursions in those 40. A six-interval test can still latch after a short pulse. There is no automatic proof of recovery.
- In 24 more pairs with common down bias, lost tracker and varying lag, a bound used only at confirmation leaves 16 asynchronous cases and 14 with holds. Applying it during tracking removes both in this sample. With a tracker lost one frame earlier in `precoast-94`, the anchor expires. The result includes 291 yaw-limit frames and 209 hold frames.
- `endpoint-reset` records 717 published frames with the wrong station on one lane after a restart. The other lanes mask this error at all receivers. `imu-1003-strict` ends numerically after 244 holds. Allowing a single gap shortens the hold to one frame in this example. Agreement after a common error can still be wrong.
- `station-conversion` loses station 0 after tilting starts. The detector never confirms, the vertical speed limit is exceeded in 267 frames and the crossing speed is 7.630 m/s down. Two fault-free 138 s missions run to their horizon. They do not validate a failed conversion.

The [independent evidence check](../distributed/descent_check.py) reconstructs the local decision. The [motion reference](../reference/README.md) checks the integrated response. These are fixed synthetic regressions with shared assumptions. They provide no failure probability or certified operating envelope. Partial derating, common velocity error, recovery after isolation, transition exits, energy, structural loads, landing gear, ground effect, contact and occupant injury remain open. Keep generated records, logs and pages outside version control.
