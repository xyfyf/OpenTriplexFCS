# v0.11 timing and numerical comparisons

[简体中文](Portability.zh-CN.md) · [Engineering review](Review.md) · [Build and run](Reproduce.md) · [Partition guide](../../runtime/avionics/README.md) · [Comparison manifest](portability/SHA256SUMS)

## Observed durations and simulated clocks

Both Windows x86-64 Release studies used Zig 0.13.0. E is the [archived capture](data/elapsed.csv). F is the [repeat after a clean build](portability/repeat.csv). Each study ran ten complete tilt missions three times for each of two host interfaces. Each run contained 27,600 frames. The extracted study files were byte-identical except for timing observations and the affected manifest entry. F overlapped with other computations. There was no controlled load profile or thread scheduling trace. The measurements cannot be attributed to one process or supplier.

| Capture | Frames | Observed maximum | At least 3.5 ms |
|---|---:|---:|---:|
| E | 1,656,000 | 0.5466 ms | 0 |
| F | 1,656,000 | 48.2413 ms | 722 |

The [observer](../../runtime/avionics/host/stats11.cpp) measures from the first `GET_TIME` in a frame to entry into `PERIODIC_WAIT` or `STOP_SELF` with an OS monotonic clock. It includes instrumentation. `peak_frame` is zero-based. The longest F observation was frame 5,652 in `vxworks653 / tilt_jam / 1` at about 9.65 periods of 5 ms. **The host runs continuously and releases are scripted.** A simulated commit can be on time while the desktop callback exceeds the window. There are no measurements of real partition release jitter, preemption bounds or target WCET.

The [placement experiment](../../tools/stalls11.py) uses all 120 measured maxima and 73 boundary values as hypothetical extra pauses in the second frame of a two-frame hover test. Each starts at release, read, computation, before commit or during commit. Each duration is used with two fixtures, four clock models and five positions for [7,720 cases](portability/delays.csv). Only the magnitude comes from the observations. Neither a real event sequence nor the time spent in a particular operation can be inferred.

The table uses the 60 maxima from F, giving 600 cases per row. Each simulated clock may see or miss the pause. The independent test observer scores timing violations only on committed frames.

| Clock model | On time with no report | Blocked | Reported after commit | Undetected |
|---|---:|---:|---:|---:|
| Single advancing clock | 64 | 430 | 0 | 106 |
| Both advance | 64 | 432 | 104 | 0 |
| Local clock stops, witness advances | 16 | 480 | 104 | 0 |
| Both clocks stop together | 64 | 0 | 0 | 536 |

Dual-clock checks include conservative rejections. Some overruns still commit. A post-commit report can also reflect a timing reserve. Clocks sharing a source can agree throughout a pause. With only the microsecond local clock, an additional 150,001 ns moves the start to 250,001 ns, which rounds down to 250,000 ns. An additional 1,720,001 ns on read can likewise hide a true sample age of 2,000,001 ns. The separate witness and margins reject both examples before commit.

```sh
b=../triplex-build
"$b/window_integrity178" --delay 0 0 150001
"$b/window_integrity178" --delay 1 0 150001
"$b/window_vxworks653" --delay 1 4 48241300
python3 -B tools/stalls11.py "$b" --jobs 4 --out ../placements.csv
```

Arguments after `--delay` are the clock model in table order (0–3), checkpoint (0–4) and additional nanoseconds. Output fields are `fixture,status,cause,point,committed,discarded,diagnostics,after_commit,breach,hm,checked`. The `breach` mask uses 1, 2, 4 and 8 for start, sample age, computation and final commit, respectively. Uncommitted frames are excluded. Target work requires interrupt traces, clock dependency analysis and independent acceptance checks downstream.

## Matching summaries can hide a different selected lane

We compared x86-64 Release builds with Zig 0.13.0 on Windows and GCC 13.3 on Ubuntu 24.04. Both disable fast math and fused operations. Comparing the [reference study](data/SHA256SUMS) with Linux records extracted by the same tool gave equal final categories, termination codes and committed counts for 1,939 tilt cases. [35 continuous values in 18 cases](portability/summary_diff.csv) differed in the printed output. We then inspected the binary state streams.

1. **Within a build.** The [Windows](data/paired.csv) and [GCC](portability/paired_gcc.csv) checks both show that the two partition fixtures match the corresponding prefix of the direct run. Nineteen partition cases reuse twelve direct runs, with repeated prefixes. Each fixture covers 332,429 frames. Each 392-byte frame contains [eight big-endian unsigned 32-bit integers and 45 big-endian binary64 values](../../runtime/avionics/paired11.py).
2. **Across builds for that subset.** The [field comparison](portability/paired_fields.csv) has eight unchanged discrete fields and 7,080,556 changed floating-point cells. The largest position component difference is 2.61×10⁻¹⁰ m. These 19 cases cover only a subset of the matrix.
3. **Across builds for the full sweep.** Using [system math](portability/system.csv), 49,224,461 accepted frames were compared. There were 1,132,417,419 changed binary64 cells, counting zero signs. Seven discrete fields matched. The `selected` lane differed on 25 frames. Maximum absolute differences are per component.

| ID and command arguments | Changed selections | First frame | Largest thrust request difference |
|---|---:|---:|---:|
| `loss2-35` · `loss2 --onset 35` | 8 | 27,455 | 12.49052 N |
| `lag-55` · `loss2 --onset 38 --thrust-tau 0.25` | 17 | 27,212 | 14.40113 N |

All [25 events](portability/selection.csv) occur with station 2 failed, `votes=7` and the model holding forward flight. Both trajectories end in `FORWARD`. When all three pairs agree, the [selector](../../runtime/src/mission11.cpp) sums distances and changes lane for a strictly lower score. Small numerical changes near a tie can change the source of the entire command vector. The default path and adverse cases remain available. No acceptance finding has been made for the discrepancy.

## Optional bounded replay

`OPENTRIPLEX_REPLAY_MATH` is off by default. It targets repeatable experiments while keeping controller gains, allocation objectives and voting rules unchanged. The [implementation](../../runtime/src/replay_math11.h) requires direct binary64 evaluation. It uses scaled norms, trigonometric reduction, polynomials and a half-angle transformation. Inputs are limited to ±8 rad for `sin/cos`, ±1 rad for `tan` and ±1 for `asin`. `atan2/hypot` require finite arguments. Trigonometric inputs outside the stated domain produce NaN. The code still depends on host square root, rounding, compiler and floating-point environment. External platform builds reject the host replay option.

Both [replay builds](portability/replay.csv) produced byte-identical streams across 49,224,461 committed frames in 1,939 cases. This comparison only covers the two builds with replay enabled. Equality to system math is outside this check. There is no proof of correct rounding, arbitrary platform equivalence or physical accuracy.

The [high-precision check](../../tools/math_oracle11.py) used 80 decimal digits and 25,315 points. Across six functions the largest `abs(error) / max(1, abs(reference))` was 3.8834×10⁻¹⁶. The [allocation check](../../tools/allocation_oracle11.py) over 10,000 BVLS problems gave maximum normalized differences of 5.25×10⁻¹⁰ and 4.37×10⁻¹⁰ for system math and replay respectively. The maximum endpoint difference in 2,500 separate interval problems was 6.91×10⁻¹¹ N for both. These are sampled checks.

## Repeating the comparison

Both programs must run in the same test environment. The example uses GCC and Clang on Linux. For the recorded cross-OS comparison, build Windows and Linux programs separately using the [instructions](Reproduce.md), then compare them in WSL with Windows interoperability. Point `a` at the Windows folder, append `.exe` to the first executable name, and point `b` at Linux. Different toolchains, math libraries and environments can yield other differences.

```sh
for cc in gcc clang; do
  d="../replay-$cc"
  cxx=g++
  if [ "$cc" = clang ]; then cxx=clang++; fi
  cmake -S . -B "$d" -G Ninja -DCMAKE_CXX_COMPILER="$cxx" -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_REPLAY_MATH=ON -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
  cmake --build "$d" --parallel 4
done
a=../replay-gcc
b=../replay-clang
python3 -B tools/events11.py "$a/triplex_tilt" "$b/triplex_tilt" --out ../events.csv
python3 -B tools/portability11.py "$a/triplex_tilt" "$b/triplex_tilt" --jobs 4 --strict --out ../fixed.csv
python3 -B tools/portability11.py "$a/triplex_tilt" "$b/triplex_tilt" --jobs 4 --strict --full --out ../all.csv
```

Use `OFF` with new directories and filenames to compare the system builds. `events11.py` examines only the two retained counterexamples. `portability11.py` compares 88 cases by default or 1,939 with `--full`. It writes the CSV before returning 3 for a frame count, termination, category or discrete difference. With `--strict`, a floating-point-only difference returns 4. The `d_*` fields count changed cells. `first_discrete` and `frame_*` use −1 for no corresponding event. The full sweep retains summaries only.

```sh
python3 -B runtime/avionics/paired11.py "$a" --streams ../streams-a
python3 -B runtime/avionics/paired11.py "$b" --streams ../streams-b
python3 -B runtime/avionics/differential11.py ../streams-a ../streams-b --out ../fields.csv
python3 -B tools/check_portability11.py
```

Run `paired11.py` on each native OS and provide both directories to one comparison program. Each capture retains about 130 MB of verified prefixes and a receipt. Use `--out ../pairs.csv` instead of `--streams` for receipts only. For a separately extracted study use `python3 -B tools/compare11.py ../derived --out ../summary-diff.csv`. The last command above audits the archived comparison data, integrity and key counterexamples. New execution evidence requires running the programs again.
