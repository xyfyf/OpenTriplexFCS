# Station loss during the climb

[简体中文](README.zh-CN.md) · [Simulation guide](../README.md) · [Numerical cross-check](../reference/README.md) · [Offline viewer](../viewer/README.md)

**The effect of climb feedforward changes sign with the failure time.** With station 0 lost at frame 400, downward speed at the assumed plane fell by about 0.019 m/s. With the same loss at frame 1000, it rose by about 0.079 m/s. All 26 synthetic runs reached the plane. Improved tracking on a nominal mission gives no assurance of recovery from station loss.

## Reproduce

Run from the repository root with Python 3.10+ and the standard library. Use a new output directory outside the repository. A build containing `triplex_node` can be reused. For Windows, see the Zig option in the root guide.

```sh
cmake -S . -B ../ot-host -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-host --target triplex_node
python -B -m unittest discover -s simulation/sensitivity -v
python -B simulation/sensitivity/run.py --build ../ot-host --out ../ot-onsets
python -B simulation/sensitivity/run.py --build ../ot-host --verify ../ot-onsets
```

The short regression covers frames 400 and 1000 across both profiles, for 4,227 integrated intervals. The full study below covers 13 pairs and 57,025 intervals. Allow about 270 MiB for local evidence.

```sh
python -B simulation/sensitivity/run.py --build ../ot-host --full --out ../ot-onsets-full
python -B simulation/sensitivity/run.py --build ../ot-host --full --verify ../ot-onsets-full
```

The [tool](run.py) generates the paired inputs in `cases/` and invokes the [distributed runner](../distributed/run.py). That runner checks all ten receivers and all transmitted allocations, then invokes the [independent motion integrator](../reference/check.py) using the delivered commands. Each directory under `runs/` contains the ordinary distributed evidence and can be opened with the [viewer](../viewer/README.md). Keep all generated data local.

`--verify` checks the exact case selection, replays the original audit and motion checks, and recomputes `comparison.csv` byte for byte without running the workers. Use the same binary and tools, and repeat `--full` for a full study. Exit code 0 means the checks passed, 1 indicates a failed study or verification, and 2 indicates invalid CLI syntax. A failed batch may leave partial evidence. Choose a fresh directory to rerun it.

## Compare command timing

```sh
python -B simulation/sensitivity/run.py --build ../ot-host --timing --out ../ot-timing
python -B simulation/sensitivity/run.py --build ../ot-host --timing --verify ../ot-timing
python -B simulation/sensitivity/run.py --build ../ot-host --timing --full --out ../ot-timing-full
python -B simulation/sensitivity/run.py --build ../ot-host --timing --full --verify ../ot-timing-full
```

The short study runs eight cases over 8,450 intervals (about 41 MiB). The full study runs 52 cases over 114,017 intervals (about 545 MiB). The two stop-count tables in [run.py](run.py) were fixed before the study. Keep the same flags for verification and use ordinary local files and directories without links.

Each CSV row fixes the onset and climb profile. `legacy_*` omits `latch_us` and applies the receiver decision over the whole 5 ms frame. `latched_*` uses the previous command for 3.5 ms and the new decision for 1.5 ms. Both nominal copies arrive by 3.4 ms. Physical loss starts at the frame boundary in both models. Each nonempty segment uses two RK4 substeps. The comparison includes that change in numerical subdivision. Limits and crossings still use frame endpoints, so brief excursions can be missed.

`delta_*` is latched minus legacy. `held_frames` counts frames when at least one receiver retains its command for **all 5 ms**. The routine 3.5 ms wait adds no hold. `max_hold_frames` is the longest consecutive run at one receiver. The other event counts use the definitions below.

| Onset | Profile | Down speed, m/s | Held frames | Allocation-limited frames |
| ---: | --- | ---: | ---: | ---: |
| 400 | Baseline | 1.722180 → 1.725329 | 1 → 0 | 136 → 137 |
| 400 | Feedforward | 1.703234 → 1.707182 | 1 → 0 | 147 → 146 |
| 1000 | Baseline | 2.531631 → 2.533891 | 3 → 5 | 433 → 432 |
| 1000 | Feedforward | 2.610551 → 2.614328 | 3 → 5 | 436 → 437 |

Across these 26 timing pairs, the plane crossing occurred 2.242–10.196 ms earlier and downward speed increased by 0.001229–0.004343 m/s. Held frames increased in eight pairs, decreased in twelve and stayed equal in six. These results describe this synthetic schedule and loss model only.

## What changes

Both members start independently at equilibrium hover on frame 0. The only control setting that differs is `climb_feedforward`. The strict gap policy is active, the optional height monitor is off, and no sensor or network fault is added. The [driver](../distributed/execute.py) applies the station mask `1` to the plant on input frames `[onset, 4000)`. No failure flag goes to a controller. A lost station's thrust decays according to the actuator model. Feedforward can change the motion **before** loss, so the paired states at the onset can differ.

The scenario format requires an expected stop count. The `ENDPOINTS` table in [run.py](run.py) lists regression counts measured in an earlier exploratory sweep. They are fixed before launch. The frame-1000 counts also match the published [baseline](../distributed/cases/loss-during-climb.json) and [feedforward](../distributed/cases/loss-feedforward.json) cases. Each run must reach `GROUND` at its declared step, pass its checkpoints and have every interval independently compared. A changed stop count requires investigation. The tool never fits an expectation to the current trace.

## Read the comparison

Without `--timing`, each row of `comparison.csv` pairs one onset with both profiles. `onset_s` and `crossing_s` are seconds from mission start. In this mode all deltas are feedforward minus baseline. A positive `delta_down_mps` means a **faster descent** at the plane. The following values come from the verified runs, rounded to six decimals. Last digits can vary by platform.

| Onset frame | Baseline m/s | Feedforward m/s | Change m/s |
| ---: | ---: | ---: | ---: |
| 399 | 1.721699 | 1.703526 | −0.018172 |
| 400 | 1.722180 | 1.703234 | −0.018946 |
| 401 | 1.721725 | 1.702804 | −0.018920 |
| 750 | 2.007040 | 2.110207 | +0.103167 |
| 1000 | 2.531631 | 2.610551 | +0.078920 |
| 1250 | 3.108456 | 3.134365 | +0.025909 |
| 1500 | 3.631174 | 3.623420 | −0.007754 |
| 1750 | 4.086976 | 4.060911 | −0.026065 |
| 2000 | 4.470250 | 4.434905 | −0.035345 |
| 2400 | 4.934520 | 4.894725 | −0.039794 |
| 2799 | 5.274005 | 5.227187 | −0.046818 |
| 2800 | 5.274535 | 5.226711 | −0.047824 |
| 2801 | 5.275063 | 5.226838 | −0.048225 |

An input frame `k` starts at `k × 0.005 s`. Its successful plant sample belongs to `(k + 1) × 0.005 s`. With `n` successful intervals, the final two sample heights `h0` and `h1` bracket the plane at −0.75 m relative to hover. The interpolation fraction is `f = (h0 + 0.75) / (h0 − h1)`. Crossing time is `(n − 1 + f) × 0.005 s` and downward speed is `v0 + f × (v1 − v0)`. For frame 1000 the crossing times are approximately 7.635268 s and 7.647795 s.

Three counts span each entire trajectory, including the time before failure. Each affected frame counts once per column. Run lengths can differ.

| Column suffix | Event |
| --- | --- |
| `limits_frames` | At least one of the five [motion limits](../continuation/README.md) is active. |
| `allocation_limited_frames` | At least one transmitted lane exceeds an allocation residual threshold. This includes proposals that no receiver selected. |
| `thrust_bound_frames` | A commanded station thrust is ≤ 1 N or ≥ 6999 N. Actual thrust can differ from the request. |

For frame 1000, the profiles have 433 and 436 allocation events with zero motion-limit frames. Both profiles exceed the 5 m/s down-speed threshold for onsets 2799, 2800 and 2801. The 13 onset times deliberately sample the boundaries of one climb schedule. The three positive and ten negative changes give no estimate of real-world probabilities. The model omits contact dynamics and ground effect. Plane crossing alone cannot establish landing safety.
