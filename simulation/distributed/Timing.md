# How can a packet meet its age limit and still miss a vote?

[简体中文](Timing.zh-CN.md) · [Distributed simulation](README.md) · [Offline viewer](../viewer/README.md) · [Loss onset study](../sensitivity/README.md)

**At frame 200, station 4 latches at 3,400 µs.** One copy each from P1 and P2 arrives at 3,401 µs. The receiver clock runs 1 µs behind physical time. Both local packet ages are exactly 200 µs, within the specified range. At the physical cutoff neither packet has arrived. Station 4 holds its previous output.

From the repository root, use Python 3.10+, CMake 3.20+, Ninja, a C++20 compiler and a fresh output directory.

```sh
python3 -B simulation/lab.py --out ../triplex-lab
```

Open `../triplex-lab/review/timing.html#en`. Select frame 200, then compare frames 201 and 203. Choose **Station loss** to inspect the two timing assumptions. Add `--full` with a new directory to include the full conversion comparison.

## One 5 ms interval

| Physical time | Event |
|---|---|
| 0 µs | Sensors sample the plant. The previous request remains in effect. The first interval starts at hover trim. A station loss changes the thrust response from the start of the frame |
| 3,200 µs | With zero sender offset, each permitted lane releases two copies |
| 3,300 / 3,400 µs | Default arrival times of A and B. The receiver offset affects only local timestamps |
| `latch_us` | Each receiver considers only copies physically present by this instant, including equality. It votes locally and updates its output or holds |
| 5,000 µs | Save the resulting state for the next frame's sensors |

`latch_us` accepts an integer from 3,200 to 4,999. All receivers share the same **assumed physical cutoff**. A sender clock offset can still move the physical release time. Later copies stay queued. The next decision rejects previous-frame copies for a frame mismatch. Outstanding copies count toward `pending` at termination. The coordinator does not flush the queue after the last frame.

Omit the field to reproduce the historical comparison. That mode accepts packets arriving before the end of the frame and applies the new request over the entire interval, anticipating the decision. Explicit zero is invalid. The [router](execute.py) checks physical availability before sorting on local arrival timestamps. The [independent audit](audit.py) reconstructs deliveries using a separate arrival calendar.

The [plant worker](worker.cpp) retains the complete previous request, including held components. It keeps actual actuator positions and thrust separately. The [integrator](../continuation/motion12.cpp) splits at the latch, with two RK4 substeps per nonempty segment. Neither segment can commit a partial state on failure. The original baseline takes only two substeps per frame. Consequently the comparison also changes integration subdivision. The [reference calculation](../reference/README.md) uses analytic actuator segments and a third-order Kutta method, checking single steps and continuous 100-step windows.

## Five runs at station 4

At frame 200 the B copies from P1 and P2 to station 4 are cut. The two A copies incur an extra 100 or 101 µs. P3 remains visible. Other receivers have their normal links.

| Case | Frames held | Result |
|---|---:|---|
| [On time](cases/latch-edge.json) | 0 | Both A copies arrive exactly at the cutoff |
| [1 µs late](cases/latch-miss.json) | 25 | Two old copies rejected at 201 cancel one-frame revalidation. Hold through the last observation at 224 |
| [Two clean frames](cases/latch-recover.json) | 3 | Observe at 201, check again at 202 and 203, regain all three votes at 203 |
| [Restart during recovery](cases/latch-reboot.json) | 25 | P2 changes generation at 202, cancelling the attempt |
| [Shared height error](cases/latch-common.json) | 3 | All lanes receive a 0.1 m down-position bias from 201. Three votes return at 203 with about 0.103 m of proposal error |

The default remains `strict`. Optional `gap_policy: "two-clean"` requires a physical cutoff. The [local receiver](receiver.cpp) needs 20 preceding complete decisions. Exactly one source must remain visible in the gap with no rejections or generation changes.

1. Inspect three new proposals on the first interval after the gap. Any rejected copies must come from previously missing lanes and pass checks for the previous frame, generation, path, CRC, timing, range and consistency in a disposable inbox. These old copies never count as votes.
2. Require two more complete frames with no rejections or generation changes. On all three observations, fresh proposals must be mutually compatible and agree with the last complete proposal accepted locally. An interruption cancels this attempt.
3. Restore voting at this receiver only on the final successful check. Other receivers grant no permission. The fixed pre-latch delay does not count as a full-frame hold.

This policy can accept a shared error or reject healthy proposals during rapid motion away from the previous reference. It imposes no upper bound on persistent holds and cannot establish clock independence. [Receiver tests](test_receiver.cpp) include duplicates, future frames, bad CRCs, changed generations, age violations and loss of the last source. See also the [observability counterexamples](../observability/README.md).

## Cost of a 3.5 ms latch

Station 0 fails at 5 s. Crossing time and down speed use linear interpolation between the two frame-end samples bracketing a plane at −0.75 m. A held frame has at least one receiver holding the old request.

| Profile | Crossing s | Down speed at plane m/s | Held frames | Frames above an allocation threshold |
|---|---:|---:|---:|---:|
| Full frame | 7.635268 | 2.531631 | 3 | 433 |
| [3.5 ms latch](cases/loss-latched.json) | 7.628170 | 2.533891 | 5 | 432 |
| Full frame with feedforward | 7.647795 | 2.610551 | 3 | 436 |
| [3.5 ms latch with feedforward](cases/loss-latched-feedforward.json) | 7.640549 | 2.614328 | 5 | 437 |

All four cross the plane without triggering any of the five aircraft limits. The [nominal latched conversion](missions/conversion-latched.json) completes 27,600 frames without holds. The number of frames with absolute height error above 0.2 m changes from 1,014 to 1,017. The largest single-station request step changes from 54.75 N to 55.59 N. Use [`--timing --full`](../sensitivity/README.md) to compare 13 failure times.

Timing, clocks, devices and vehicle are synthetic. The model omits serialization, electrical propagation, preemption, separate receiver latch jitter, contact dynamics and real aerodynamic uncertainty. Checking limits and crossings every 5 ms can miss shorter excursions. These observations establish no safe landing, target timing guarantee or airworthiness compliance.
