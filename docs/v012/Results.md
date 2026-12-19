# v0.12 simulation results and reproduction

[简体中文](Results.zh-CN.md) · [Walkthrough](Guide.md) · [Interactive replay](Replay.html) · [Circuit checks](../../hardware/README.md) · [Assurance](Assurance.md)

Which faults change the result when a command goes through two simulated links and ten receivers? Does the same flight state survive a move into a partition application? These experiments use a synthetic six-tilt aircraft. They cannot estimate fleet risk.

## 42 bench cases

Each [mission row](data/missions.csv) describes one case. The three paths were `triplex_bench` and two [host APEX executables](data/partitions.csv). Each committed **778,894 frames** in total. Each case had an expected disposition fixed before execution. Twenty-five reached the final hover phase, two held an aborted conversion through the last frame and fifteen stopped early. Reaching the end only establishes completion of the simulation horizon.

| Trial | Simulated observation | Interpretation |
|---|---|---|
| `nominal` | 27,600 frames in 138 s. Final height 2.0664 m, peak height error 0.2467 m and estimated energy 35.9477 kWh. | Final target 2 m, no touchdown. Energy uses simplified zone power estimates. |
| `path-a`, `path-b` | Losing either path for 600 frames drops 18,000 receiver copies. Committed states are byte-identical to nominal. | The other path remains available with consistent sources. |
| `spi`, `i2c`, `gnss` | Single-lane disruptions produce 20, 59 and 138 reduced-vote frames respectively. | Resumption of reads and eligibility to vote occur at different times. |
| `power` | P1 loses power at frame 200. Two lanes carry 27,400 frames. | The disabled lane stops updating. This case has no power restoration. |
| `split` | `SPLIT / DELIVERY` at 200 with disagreement mask 512. | Receiver 9 differs from the first valid one. A local quorum can coexist with global disagreement. |
| `coherent` | Both copies change consistently. `CHECKBACK / DELIVERY` at 200. | The simulator sees the original offer. Distributed receivers may lack this information. |
| `freeze-all` | A stale grant persists past frame 200. `NO_PAIR / DELIVERY` at 201. | Both clocks freeze and readback is unavailable. The grant logic alone cannot ensure closure. |
| `height` | All vertical positions shift by 1 m at 7,600. `FLIGHT / VERTICAL`. | Simulated additional vertical observations detect this case. Shared failure of the references invalidates the inference. |
| `loss0` | Station 0 is lost at 1,000. `FLIGHT / NO_EXIT` at 1,003. | The climb has no feasible modeled exit. Low-altitude propulsion loss remains a priority. |

**Limits of bus separation.** The following cases request 240 frames of simultaneous faults on all three lanes starting at frame 7,600. An early stop ends the injection.

| Case | Unavailable data | Outcome |
|---|---|---|
| `i2c-common` | Entire auxiliary bus on each lane | 96 more frames (480 ms) after aborting conversion, then `SENSORS` at 7,696. |
| `branch-air` | Three differential pressure branches | Remains in abort mode for 20,000 frames. Final height 12.0007 m. |
| `branch-baro` | Three barometer branches | `SENSORS` at 7,697. |
| `branch-mag` | Three magnetic branches | `SENSORS` at 7,696. |

Separating the I²C controllers in the [schematics](../../hardware/README.md) can confine one type of transaction failure. A three-lane gap in barometric or magnetic observations still exceeds the age limit. In `airspeed` a simultaneous 18 m/s pitot offset produces the same committed states as `branch-air`. Both select the same degraded behavior. The state stream omits raw sensor bytes and diagnostics, so a state hash alone cannot distinguish these causes.

## Partitions and timing

Each successful frame contains eight 32-bit words and 45 binary64 values, totaling 392 bytes. Each path produced 305,326,448 bytes. The verification checks masks, selection, quaternion norm, finite values and actuator bounds, then compares the three streams byte for byte. With strict replay math, Windows x64 Zig 0.13.0 and Linux x86-64 GCC 13 agreed on all 42 streams and the three bench tables. The programs share models and a voter. A common algorithm defect can survive this comparison.

The [injection table](data/injections.csv) has ten rows per binding including a clean control. Both `pre` and `post` send four preparation diagnostics. The first commits three frames and discards the fourth. The second discovers a timing violation only after committing four. `--warm` uses a new simulated epoch. Six cases also compare warm trajectories. Startup and storage remain in-process.

The [separate timing study](../v011/data/windows.csv) includes 180 combinations per binding and clock configuration. A local clock missed 104, two clocks from a shared source missed 36, and separate simulated clocks blocked 168, finished 10 on time and flagged 2 after commit. Those last two cases could not be stopped before commit. Additional input anomalies are excluded from the 180. See [partition integration](../../runtime/avionics/README.md).

## Reproduce the two studies separately

Use the [build guide](Guide.md) to create `../ot12-linux` with strict replay math. Run Python 3.12 from the repository root. Use a fresh external output directory each time. On Windows select the local Python interpreter, substitute `../ot12-win` and append `.exe` to binary names used directly.

```sh
b=../ot12-linux
python3 -B hardware/test/campaign.py "$b" ../bench-results --jobs 3 --states
python3 -B tools/bench12/replay.py --build "$b" --states ../bench-results --jobs 3
python3 -B tools/transition12.py --binary "$b/triplex_tilt"
```

`campaign.py` runs complete missions by default. `--quick` ends about 120 frames after each default onset. `--states` saves an extra 306 MB of binary data. `replay.py` compares published state hashes, reads fresh diagnostics and reconstructs the 2,794 sampled points. It leaves the published HTML unchanged by default. Run it without arguments to validate the published page offline.

### 1,939 tilt and common-cause cases

This experiment uses in-process voting in `triplex_tilt` and the default math library. It has 88 fixed regressions and 1,851 exploratory trials. Build separately as follows. The study also produces vertical, pad, power and partition records.

```sh
b=../ot12-study
cmake -S . -B "$b" -G Ninja -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build "$b" --parallel 4
python3 -B tools/study11.py "$b" --out ../full-study --jobs 4 --repeat 1
python3 -B tools/evidence11.py --extract ../full-study --data ../derived
python3 -B tools/transition12.py ../derived --binary "$b/triplex_tilt"
```

| Category | Count | Meaning |
|---|---:|---|
| TRACK | 885 | Meets nominal tracking screens |
| ABORT | 340 | Conversion aborted |
| STOP | 265 | Run stopped early |
| FIXED | 98 | Fixed-angle strategy after a tilt jam |
| FORWARD | 124 | Forward-flight continuation experiment |
| RETAIN | 97 | Constrain collective and try to hold a nearby altitude |
| MISS | 97 | Reaches the horizon but misses at least one tracking screen |
| LATENT | 33 | Specified actuator or power fault goes unidentified over the horizon |

[Category precedence and thresholds](../v011/Review.md) are unchanged. Compatibility is not transitive. After correcting selection for two compatible pairs and quaternion scaling, 422 summary fields in 38 cases changed under the same GCC toolchain. Categories were unchanged. `loss-mass-166` with `loss4 --mass 2100 --onset 65 --summary` remains `STOP / QUORUM`. It stopped at 25,879 commits instead of 25,896, 85 ms earlier. Reduced votes dropped from 62 to 45.

The [difference table](data/control-changes.csv) also separates 35 differences between the archived host and pre-change GCC from eight plotted values in one `adc-raw` sample. The [migration check](../../tools/transition12.py) rebuilds the reference in a temporary directory, verifies hashes and calls the original comparator. [Historical data](../v011/data) and the [old replay](../v011/Review.html) retain the previous results. Category frequencies have no fleet interpretation.

### Why two plotted values changed

The [allocator](../../runtime/src/tilt_alloc11.cpp) uses QR rotations to solve for the remaining degrees of freedom. As of D307, ordinary host builds also follow a fixed order when computing the rotation norm. With `h` the larger absolute value and `l` the smaller, evaluate `h × sqrt(1 + (l / h)²)` for `h > 0` and return zero for two zeros. This reduces the sensitivity of the last rotations to host math libraries. Ordinary builds still use the platform trigonometric functions.

The [separate difference table](data/qr-changes.csv) records 40 continuous fields in 19 of 1,939 cases and two plotted values for `rating-actual`. Discrete decisions, stop causes and committed frame counts were unchanged. The host output below has more decimal places than the plot.

| Frame | Measurement | Previous system `hypot` | Fixed evaluation order |
|---:|---|---:|---:|
| 23,500 | Cross-track error `cross_m` | −0.0000950 | −0.0000949 |
| 26,800 | North position `north_m` | 3224.004185 | 3224.004186 |

Both differences cross a five-decimal rounding boundary. Plots still require a byte match. The migration check rebuilds the previous reference against its original hashes before checking the change table, old values, case, frame, field and updated hashes. To check a separate run of the previous version use `python3 -B tools/transition12.py ../previous-derived --legacy-qr`. Keep the versions separate. [Mutation tests](../../tools/test_transition12.py) cover edits to frame numbers and discrete fields, swapped versions and changes hidden by rounding. Printed precision provides no physical error bound.
