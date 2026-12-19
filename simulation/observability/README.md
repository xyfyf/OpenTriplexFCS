# When three vertical estimates agree and drift together

[简体中文](README.zh-CN.md) · [Height monitor](../distributed/Height.md) · [Distributed SIL](../distributed/README.md)

In `common-39` all ten receivers have all three votes on every frame. The largest transmitted down-position error reaches **2.31955 m**. A smaller diagnostic threshold catches some changes in speed. It cannot recover a missing height reference.

## Reproduce

Use Python 3.10+, CMake 3.20+, Ninja and a C++20 compiler from the repository root. Use a trusted local build and a fresh study directory outside the checkout.

```sh
cmake -S . -B ../ot-host -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-host --target triplex_node
python3 -B simulation/observability/test_observability.py
python3 -B simulation/observability/run.py --build ../ot-host --out ../ot-nav
python3 -B simulation/observability/run.py --build ../ot-host --verify ../ot-nav
```

The [study](run.py) uses the [standard runner](../distributed/run.py) for ten 3,000-frame cases. Each runs for 15 s at 5 ms per frame, with all four height options on and the default actuator timing. Keep `runs/` and `observability.csv` local. Verification regenerates the expected scenario bytes, checks the existing runs with the offline packet, ballot and motion checks, then recomputes the CSV without launching the C++ engine. Use the same executable and tools. Digests check consistency and provide no authentication.

## Baseline and offline alarms

Proposal error is the maximum absolute down-position error across all transmitted proposals at the **start** of each frame. Tracking error is the peak absolute difference between actual and scheduled height at the **end** of each frame. Pair frames count frames with at least one lane substituting both auxiliary measurements. The three alarm columns score the same recorded trajectory.

| Case | Proposal m | Tracking m | Pair frames | 45 mm/s | 12 mm/s | 2 mm/s |
|---|---:|---:|---:|---:|---:|---:|
| clean | 0.03369 | 0.24673 | 0 | 0 | 0 | 1745 |
| repeat-19 | 0.03369 | 0.24813 | 2781 | 51 | 51 | 256 |
| repeat-20 | 0.03369 | 0.24799 | 2761 | 102 | 102 | 276 |
| reverse-19 | 1.08701 | 0.97733 | 89 | 232 | 232 | 1769 |
| reverse-20 | 0.03369 | 0.24819 | 2761 | 102 | 102 | 280 |
| overlap-positive | 0.08400 | 0.24417 | 450 | 159 | 539 | 1788 |
| overlap-negative | 2.17353 | 2.06745 | 2781 | 51 | 1024 | 1165 |
| common-39 | 2.31955 | 2.43090 | 0 | 0 | 990 | 1987 |
| common-8 | 0.71655 | 0.88732 | 0 | 0 | 66 | 2593 |
| constant-39 | 0.58494 | 0.79458 | 0 | 0 | 0 | 1705 |

All injections affect the three lanes together. Down is positive. A rate step adds a linear position ramp to the corresponding source. Each ramp starts at zero and its whole contribution disappears at its exclusive end frame.

- **Recovery boundary.** Primary drift is +80 mm/s on frames 200–249. Pair use begins at 219. Agreement qualifies again from 270. At 289 or 290 a second primary fault begins and lasts through the run. It is +80 mm/s for `repeat` and −80 mm/s for `reverse`. After 19 good samples the old permission is active. Reversal vetoes the healthy auxiliary source at 308. With 20 good samples the permission ends at 289 and a new switch occurs at 309.
- **Overlap.** Primary drift is +80 mm/s on frames 200–649. Auxiliary position drift and speed offset accumulate another +39 or −39 mm/s at frames 350, 560, 770, 980 and 1190. With positive steps the speed difference reverses and the auxiliary source is vetoed at 669. With negative steps the old permission persists, even after primary recovery.
- **Common drift.** Both sources gain 39 mm/s five times starting at 200 every 210 frames, or 8 mm/s eleven times starting at 220 every 230 frames. In `constant-39` the 39 mm/s offset is present from frame zero. In all three cases the estimates can agree despite increasing position error.

## What a tighter threshold changes

For each lane and each window of 20 or 200 complete intervals, calculate the change in **transmitted** OT12 down speed minus the trapezoidal integral of local down acceleration. The diagnostic uses only these two signals. Three consecutive absolute residuals strictly above the threshold in the same lane and window flag that frame. Count a frame once across all lanes and windows. A blank first-frame field in the CSV means no occurrence.

The monitor in the engine examines candidate speeds **before** selection. This separate diagnostic observes the transmitted speed **after** selection, so a source change can itself affect a residual. It never changes a vote, a source or a command. The table cannot predict the trajectory under another control policy.

At 12 mm/s the first alarm is at 202 for `common-39` and 322 for `common-8`. Sensor and filter errors also enter the residual. Constant speed bias cancels in a difference. At 2 mm/s even the clean run flags 1,745 frames starting at 22. Alarm frames are correlated and do not estimate a probability of false alarm.

## An ambiguity in the observed signals

Consider only two vertical position and speed pairs and a vertical accelerometer. Let each source report position \(z(t)+b_i t\) and speed \(v(t)+b_i\). Its constant rate bias \(b_i\) is unknown. Both worlds start at zero position. For any constant \(c\), replacing \(z,v,b_i\) by \(z+ct,v+c,b_i-c\) keeps every observation unchanged, including acceleration. Identical quantization preserves this equality.

For example, a stationary sensor pair drifting together at 39 mm/s gives the same readings as an unbiased pair descending at 39 mm/s. True positions differ by 0.585 m at 15 s. Even readings of 0 and 39 mm/s can exchange which source is healthy. The [unit test](test_observability.py) constructs both pairs of histories.

This argument assumes unknown initial speed and no independent vertical reference or motion constraint. It applies only to the listed signals. The simulator uses a fixed initial trim and a dynamic model. Known initial speed with accurate acceleration, GNSS or another independent position or speed measurement can break the ambiguity. The experiment makes no claim about the observability of a complete aircraft.
