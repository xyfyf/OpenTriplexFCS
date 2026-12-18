# Offline distributed simulation viewer

[简体中文](README.zh-CN.md) · [Simulation entry point](../README.md) · [Numerical cross-check](../reference/README.md)

**Compare two station-loss runs at frames 1039 and 1044.** Both experiments lose station 0 at frame 1000. The thrust request approaches a bound before any sent lane exceeds an allocation threshold. Both runs reach the assumed ground plane without triggering the five aircraft motion limits.

## Generate a page

Use Python 3.10+ and the standard library. Run from the repository root. If results already exist, start with the fourth command and pass **one scenario result directory**. On Windows, the root guide describes the Zig build option.

```sh
cmake -S . -B ../ot-host -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build ../ot-host --target triplex_node
python -B simulation/distributed/run.py --build ../ot-host --case simulation/distributed/cases/loss-during-climb.json --case simulation/distributed/cases/loss-feedforward.json --out ../ot-review
python -B simulation/viewer/build.py ../ot-review/loss-during-climb --out ../loss-during-climb.html --lang en
python -B simulation/viewer/build.py ../ot-review/loss-feedforward --out ../loss-feedforward.html --lang en
python -B -m unittest discover -s simulation/viewer -v
```

Choose a new `.html` file outside the result directory, in an existing folder. Open the file in a browser with JavaScript enabled. The default language is Simplified Chinese. The top-right button switches languages locally. Keep generated files outside the repository for local analysis. A failed check stops generation. Exit code 1 indicates an input, consistency or output location error. Code 2 indicates a usage or I/O error.

## Compare the three event strips

Select a heading to jump to the first event. Select any point on a strip to inspect that frame. Each heading reports the first frame and total affected frames. The text above the strip describes the current frame. The dark cursor tracks the same frame on all three strips.

| Strip | Meaning |
| --- | --- |
| Attitude / speed limit | The [five motion checks](../continuation/README.md) cover roll, pitch, yaw, angle of attack and down speed. The current frame lists the active ones. |
| Allocation residual high | `allocation_limited` identifies sent lanes P1–P3. A force residual above 150 N or an absolute roll, pitch or yaw moment residual above 150, 150 or 50 N·m respectively triggers the flag. The two displayed absolute peaks span all sent lanes and may come from different lanes. Hover for full precision. With no sent proposal, the page reports no residual sample. |
| Thrust request near bound | `thrust_bound` identifies stations 0–5 whose combined thrust requests are ≤ 1 N or ≥ 6999 N. A held request can persist without a new proposal. The mask cannot identify which end of the range was approached or the actual thrust produced. |

The last two strips are diagnostics. Neither establishes a fault on its own. The height alert is tracked separately. In an earlier summary missing all four diagnostic columns the page marks both strips **Not recorded**. A dash in a recorded strip means the event never occurred.

| Observed synthetic result | [Climb baseline](../distributed/cases/loss-during-climb.json) | [Climb feedforward](../distributed/cases/loss-feedforward.json) |
| --- | ---: | ---: |
| First near-bound request | #1039 | #1039 |
| First allocation threshold crossing | #1043 · P1 P2 | #1044 · P1 P2 P3 |
| Frames above an allocation threshold | 433 | 436 |
| Frames with aircraft limits | 0 | 0 |
| Last frame | #1527 · GROUND | #1529 · GROUND |

These runs differ by two frame intervals at the assumed plane. They give no evidence of a safe landing.

## Read a case

1. Check the terminal status at the top right. Select the last-frame button to inspect the end. `HORIZON` means the simulation reached its time limit. `GROUND` indicates the model reference point reached an assumed plane 0.75 m below the hover origin. `NUMERIC` retains the last valid motion sample after an unusable integration step. An expected failure can pass regression. This gives no assurance of safe flight or landing.
2. Select an event to jump to its first occurrence. Numbers are zero-based frames. A dash indicates no occurrence, and hovering shows the number of affected frames. Enter a frame, step forward or backward or drag the slider. Each interval is 5 ms. Time refers to the motion sample at interval end. Frame 0 ends at 0.005 s. A failed attempt preserves the previous sample time.
3. Compare local decisions across ten receivers. Receivers 0 through 5 each control one station's thrust and tilt. Receivers 6 through 9 each control a surface. `P1` through `P3` denote lanes. Only eligible sources among received proposals participate in local voting. Votes identify the supporting lanes, and Source identifies the selected lane. Without a pair, the receiver holds its prior output and increments the consecutive hold count. Select a receiver name to inspect blocked lanes and the origin of a held output.
4. The three plots show relative height, down speed and mean tilt over six stations. Units adapt to magnitude and each plot scales independently. Select a point on any plot to seek to the corresponding frame. All horizontal axes use attempted frame numbers.

View differs compares each receiver's seen sources, eligible set, votes and selected lane with receiver 0. Source differs compares updated receivers against the first updated receiver. Off vector means at least one proposal was sent and the applied vector differed from every complete sent proposal. A hold can also produce this result. The height alert uses the summary's `tracking_alert` for absolute height error above 0.2 m. Limit refers to [five motion checks](../continuation/README.md).

For a second comparison, generate [station-split](../distributed/cases/station-split.json) and [isolated-view](../distributed/cases/isolated-view.json) using the same commands with the corresponding case names. At frame 200, station 4 in the first case selects a different source and the combined command differs from every sent proposal. In the second case, surface receiver 9 also chooses a different source, but the combined command still matches a complete proposal.

## Verification and privacy

The generator reads only `scenario.json`, `summary.csv` and `receipt.json` in the selected result directory. It requires a passing audit receipt, compares SHA-256 hashes of the scenario and summary bytes with the receipt, and checks checkpoints, frame order, ballots, source differences, hold lengths, event counts and terminal status. It reads columns by name and accepts older summaries with or without `measured`. Diagnostic summaries must provide both masks, `peak_force_residual_n`, `peak_moment_residual_nm` and both event counts and first occurrences in the receipt. The generator checks consistency with the sent mask and held stations. It cannot reconstruct individual moment components from a single peak. It does not read raw packets, traces or error logs. Receipts are unsigned. Checking complete proposals, numerical integration and provenance requires separate evidence. To repeat the batch audit, use `simulation/distributed/run.py --verify` with the original tools, binary and scenario selection.

Only the fixed template, numeric display fields and predefined titles reach the report. Custom case names receive a generic title. Paths, usernames, configuration, receipt contents and file hashes stay out of the page. Content security policy pins both the script and style. The page makes no network requests. Keep the report and raw data unpublished because the page still contains per-frame simulation results.
