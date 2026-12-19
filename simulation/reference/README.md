# Numerical cross-check for distributed simulation

[简体中文](README.zh-CN.md) · [Simulation entry point](../README.md) · [Open-loop comparison after refusal](../continuation/README.md)

The [checker](check.py) asks whether the recorded local actuator outputs produce the six-degree-of-freedom motion in the trace. It uses Python 3.10+ and the standard library, with no calls to the C++ plant. It shares the [scenario format parser](../distributed/profile13.py) and independently computes station loss and derating schedules, endpoint wiring, actuator response and rigid-body motion.

## Reproduce

Run from the repository root. The first three commands generate a trace from source. With a scenario and its UTF-8 JSONL trace already available, use the last two commands. On Windows the root guide describes the Zig option. Append `.exe` to the node executable and use PowerShell 7.4+ for byte-preserving redirection.

```sh
cmake -S . -B ../ot-reference -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-reference --target triplex_node
python -B simulation/distributed/execute.py ../ot-reference/triplex_node simulation/distributed/cases/loss-during-climb.json > ../ot-reference/trace.jsonl
python -B simulation/reference/check.py simulation/distributed/cases/loss-during-climb.json ../ot-reference/trace.jsonl
python -B -m unittest discover -s simulation/reference -v
```

Exit code 0 indicates numerical agreement and prints one JSON summary. Code 1 indicates malformed input or a discrepancy, with the frame and first mismatch where available. Code 2 indicates a usage or I/O error. The checker reads the trace once with a 64 KiB line limit and leaves both inputs unchanged.

### Reproduce a delayed command update

With the build above, make a separate copy of the station split at 3,400 µs. Use fresh output paths. The original checkpoints stay in the copy.

```sh
python -c "import json, pathlib as p; c=json.loads(p.Path('simulation/distributed/cases/station-split.json').read_bytes()); c.update(id='split-3400', latch_us=3400); json.dump(c, open('../ot-reference/split-3400.json', 'x'))"
python -B simulation/distributed/run.py --build ../ot-reference --case ../ot-reference/split-3400.json --out ../ot-delayed
python -B simulation/distributed/run.py --build ../ot-reference --case ../ot-reference/split-3400.json --verify ../ot-delayed
python -B simulation/reference/effects.py ../ot-delayed/split-3400
```

In a Linux GCC Release run all 225 samples were compared. The 100-frame window peaks were about 2.41e-11 m for position, 1.25e-11 rad/s for angular rate and 1.74e-7 N for thrust. The peak minimum moment difference was 1.711 N·m at frame 200. A check that ignored the delay already disagreed on vertical velocity at frame 0. Changing the latch also affects packet eligibility and later closed-loop requests. The difference from the default run combines those effects.

### Change the physical thrust response

`thrust_tau_ms` is an optional integer from 45 through 250. Omitting it uses 45 ms. One value applies to all six stations for the entire run. The plant, audit and independent replay use this setting. The control lanes and receivers never receive it. They can still respond to changed motion and actuator feedback.

For a constant target `U`, initial thrust `T` and duration `dt` in seconds, the reference predicts `U + (T − U) exp(−dt / τ)`, with `τ = thrust_tau_ms / 1000`. A lost station has target zero from the frame boundary. At a command latch, use the thrust already reached as the initial value for the second segment. Both segments keep the same time constant. Tilt and surface dynamics and the numerical tolerances below stay unchanged.

The following copy preserves the station-split checkpoints and combines a 120 ms response with a 3,400 µs latch.

```sh
python -c "import json, pathlib as p; c=json.loads(p.Path('simulation/distributed/cases/station-split.json').read_bytes()); c.update(id='split-3400-120', latch_us=3400, thrust_tau_ms=120); json.dump(c, open('../ot-reference/split-3400-120.json', 'x'))"
python -B simulation/distributed/run.py --build ../ot-reference --case ../ot-reference/split-3400-120.json --out ../ot-slow
python -B simulation/distributed/run.py --build ../ot-reference --case ../ot-reference/split-3400-120.json --verify ../ot-slow
python -B simulation/reference/effects.py ../ot-slow/split-3400-120
```

All 225 samples passed a Linux GCC Release cross-check. The 100-frame window thrust error peaked at approximately 3.05e-9 N. The peak minimum moment difference was 0.813 N·m at frame 215. Within each frame `effects.py` uses the selected time constant for both the assembled request and every alternative. Comparing separate runs also includes changes in later requests and votes.

### Temporarily limit available thrust

A `station-cap` event sets a physical target ceiling for each bit in `stations` (1–63). Supply `thrust_n` as an integer from 1 through 6999 N. For example, `{"kind":"station-cap","start":10,"end":20,"stations":9,"thrust_n":2500}` limits stations 0 and 3 during frames 10 through 19. A station may have at most one active `station-cap` or `station-loss` event. Adjacent intervals are allowed.

The cap takes effect at the frame boundary. For each part of a delayed latch, the target equals the smaller of the current ceiling and that part's request. Actual thrust follows the same lag and can remain above a newly lowered ceiling. The next frame starts with the original latched request, even when the cap just ended. Only the plant receives the ceiling. Proposals, ballots and the recorded `command` keep their original meaning. The checker reconstructs the ceilings from the scenario for both single-step and rolling comparisons.

## Comparison

Each frame lasts 5 ms. The checker assembles 16 requests from the thrust and tilt outputs of receivers 0 through 5 and surface deflections from receivers 6 through 9 in `end`. These must match `command` exactly. Each station event applies on `[start, end)`. A `station-loss` sets the selected thrust targets to zero. The initial state is synthetic equilibrium hover. Both comparisons cover every successful interval, including long missions.

Omit `latch_us` to apply the current request for all 5 ms. An explicit value must be an integer from 3,200 through 4,999. The previous frame's complete request drives the plant on `[0, latch_us)` in microseconds. The current request drives it on `[latch_us, 5000)`. At frame zero the old request is hover trim, with 2,400 × 9.80665 / 6 N at each station and zero angles. Both intervals use the current frame's physical loss mask and thrust caps. The actual actuators follow continuously through the switch. Their measured values cannot replace the stored target. The checker evaluates the recorded state, limit bits and plane crossing at the full frame boundary.

- `peaks.single` predicts one interval from the previous recorded sample to isolate local discrepancies.
- `peaks.window` resets the state at the start of frames 0, 100, 200 and so on. Frame 100 still starts with frame 99's target when a latch is present. Each window predicts up to 100 consecutive intervals (0.5 s), using the recorded requests, failure masks and thrust caps after initialization. A partial final window is checked too. Each peak gives the maximum absolute component error, zero-based frame and component index within its group.
- `max_abs_at_window_step` reports the largest position, angular rate and thrust component errors at steps 1, 10, 50 and 100 across windows. The maxima may come from different windows, and errors may decrease.
- Checks include frame order, quaternion norm, actuator bounds and limit bits derived from the state. `GROUND` checks the assumed plane 0.75 m below the hover origin. `HORIZON` checks the requested frame count. `NUMERIC` requires preservation of the last valid sample and a one-step prediction outside the body domain. The failed attempt counts toward `attempts` only. Unconfirmed numeric failures are reported as discrepancies.

## Numerical method and limits

The [Python implementation](dynamics.py) uses a direction cosine matrix between north-east-down and body forward-right-down, projects wing loads along and normal to the flow, sums arm cross thrust and reaction torque, and computes rotation coupling from angular momentum. It solves the rate-limited and exponential actuator segments analytically. A failed station has zero target thrust. The rigid body uses Kutta's three-stage third-order method. The [C++ implementation](../../runtime/src/tilt_plant11.cpp) integrates the body and actuators together using fourth-order Runge–Kutta. In this experiment each method takes two substeps per nonempty interval, giving two per default frame or four per delayed frame. Both check the numerical domain after each substep.

The table gives absolute regression tolerances. Euler angle differences wrap at a full revolution. Quaternions use the recorded sign and component order. The tolerances allow for truncation, transitions across actuator rate limits and floating-point rounding. They carry no aircraft operating credit or guaranteed error bounds.

| Quantity | Single step | Each sample in a 100-step window |
| --- | ---: | ---: |
| Position in m | 1e-7 | 1e-5 |
| Velocity in m/s | 2e-6 | 1e-4 |
| Quaternion | 1e-7 | 2e-5 |
| Angular rate in rad/s | 1e-6 | 1e-4 |
| Specific force in m/s² | 1e-4 | 2e-3 |
| Thrust in N | 2e-4 | 1e-3 |
| Tilt in rad | 2e-6 | 1e-5 |
| Surface deflection in rad | 2e-5 | 1e-4 |
| Dynamic pressure in Pa | 3e-4 | 5e-2 |
| Roll, pitch and yaw in rad | 1e-6 | 2e-4 |

## How much does a mixed command change the moment?

Generate and verify `../ot-all` using the [distributed guide](../distributed/README.md), then run

```sh
python -B simulation/reference/effects.py --review ../ot-all
python -B simulation/reference/effects.py ../ot-all/station-split ../ot-all/isolated-view
```

At every frame the [comparison tool](effects.py) applies the assembled command and each complete transmitted offer to the same initial aircraft and actuator state. It integrates each alternative for 5 ms under the same station losses and thrust caps. It computes Euclidean distances for six original thrust requests, the three-axis net moment at step end and angular rate. For each quantity take the smallest distance across offers, then the largest such minimum across frames. The closest offers can differ between metrics. Frames without offers are skipped, leaving null peaks if no comparison exists. A numerical domain exit prevents the report.

For delayed updates, all alternatives share the actual previous request up to the latch. Only the remaining interval differs. A frame without offers still carries the assembled hold request forward. The thrust metric compares requested values directly. Only the moment and angular-rate metrics include actuator lag. The four regressions below use the default timing.

| Case | Peak minimum distance in final moment | First frame at peak |
|---|---:|---:|
| `station-split` | 5.165 N·m | 200 |
| `isolated-view` | 0 N·m | Identical throughout |
| `gap-strict` | 120.795 N·m | 797 |
| `gap-revalidate` | 2.225 N·m | 200 |

Each comparison starts from its own recorded state. These alternatives do not form a continuous trajectory or establish cumulative attitude error, remaining authority or safety limits. Run `--verify` on the original batch first. This comparison alone does not repeat the full receipt and motion checks.

## Evidence and scope

The [climb loss case](../distributed/cases/loss-during-climb.json) yielded 1,528 compared frames ending in `GROUND`. Window peak component errors were approximately 5.76e-9 m in position, 4.72e-9 rad/s in angular rate and 1.24e-4 N in thrust. Use the [station split case](../distributed/cases/station-split.json) to examine a mixed request at frame 200. Last digits can vary across platforms.

[Tests](test_reference.py) cover station moment signs, level airflow, vertical fall with quadratic drag, constant yaw torque, failed thrust decay, actuator slew transitions, convergence and negative examples with altered angular rate, thrust and accumulating errors.

Both calculations share the default 2400 kg mass, zero CG offset, inertias, geometry, gravity, still air, density, aerodynamic equations and actuator coefficients. Coverage is limited to the default straight mission, physical station losses and thrust caps. Network and sensor faults enter through delivered requests. The checker does not recompute ballots, estimators, the controller or expected scenario checkpoints. A coherent alteration of endpoint outputs and the entire trajectory could evade this check. The model omits ground effect and contact dynamics. Numerical agreement supports a software cross-check only. Physical fidelity, continued control and a safe landing remain unproven.
