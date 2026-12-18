# Numerical cross-check for distributed simulation

[简体中文](README.zh-CN.md) · [Simulation entry point](../README.md) · [Open-loop comparison after refusal](../continuation/README.md)

The [checker](check.py) asks whether the recorded local actuator outputs produce the six-degree-of-freedom motion in the trace. It uses Python 3.10+ and the standard library, with no calls to the C plant. It shares the [scenario format parser](../distributed/profile13.py) and independently computes station-loss timing, endpoint wiring, actuator response and rigid-body motion.

## Reproduce

Run from the repository root. The first three commands generate a trace from source. With a scenario and its UTF-8 JSONL trace already available, use the last two commands. On Windows the root guide describes the Zig option. Append `.exe` to the node executable and use PowerShell 7.4+ for byte-preserving redirection.

```sh
cmake -S . -B ../ot-reference -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build ../ot-reference --target triplex_node
python -B simulation/distributed/execute.py ../ot-reference/triplex_node simulation/distributed/cases/loss-during-climb.json > ../ot-reference/trace.jsonl
python -B simulation/reference/check.py simulation/distributed/cases/loss-during-climb.json ../ot-reference/trace.jsonl
python -B -m unittest discover -s simulation/reference -v
```

Exit code 0 indicates numerical agreement and prints one JSON summary. Code 1 indicates malformed input or a discrepancy, with the frame and first mismatch where available. Code 2 indicates a usage or I/O error. The checker reads the trace once with a 64 KiB line limit and leaves both inputs unchanged.

## Comparison

Each frame lasts 5 ms. The checker assembles 16 requests from the thrust and tilt outputs of receivers 0 through 5 and surface deflections from receivers 6 through 9 in `end`. These must match `command` exactly. Each `station-loss` applies on `[start, end)`, with overlapping station masks combined by bitwise OR. The initial state is synthetic equilibrium hover. Both comparisons cover every successful interval, including long missions.

- `peaks.single` predicts one interval from the previous recorded sample to isolate local discrepancies.
- `peaks.window` resets at the start of frames 0, 100, 200 and so on. Each window predicts up to 100 consecutive intervals (0.5 s), using only the recorded requests and scenario failure masks after initialization. A partial final window is checked too. Each peak gives the maximum absolute component error, zero-based frame and component index within its group.
- `max_abs_at_window_step` reports the largest position, angular rate and thrust component errors at steps 1, 10, 50 and 100 across windows. The maxima may come from different windows, and errors may decrease.
- Checks include frame order, quaternion norm, actuator bounds and limit bits derived from the state. `GROUND` checks the assumed plane 0.75 m below the hover origin. `HORIZON` checks the requested frame count. `NUMERIC` requires preservation of the last valid sample and a one-step prediction outside the body domain. The failed attempt counts toward `attempts` only. Unconfirmed numeric failures are reported as discrepancies.

## Numerical method and limits

The [Python implementation](dynamics.py) uses a direction cosine matrix between north-east-down and body forward-right-down, projects wing loads along and normal to the flow, sums arm cross thrust and reaction torque, and computes rotation coupling from angular momentum. It solves the rate-limited and exponential actuator segments analytically. A failed station has zero target thrust. The rigid body uses Kutta's three-stage third-order method with two substeps per 5 ms. The [C implementation](../../runtime/src/tilt_plant11.c) integrates the body and actuators together using fourth-order Runge–Kutta.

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

At every frame the [comparison tool](effects.py) applies the assembled command and each complete transmitted offer to the same initial aircraft and actuator state. It integrates each alternative for 5 ms under the same station losses. It computes Euclidean distances for six thrust requests, the three-axis net moment at step end and angular rate. For each quantity take the smallest distance across offers, then the largest such minimum across frames. The closest offers can differ between metrics. Frames without offers are skipped, leaving null peaks if no comparison exists. A numerical domain exit prevents the report.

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

Both calculations share the default 2400 kg mass, zero CG offset, inertias, geometry, gravity, still air, density, aerodynamic equations and actuator coefficients. Coverage is limited to the default straight mission and physical station losses. Network and sensor faults enter through delivered requests. The checker does not recompute ballots, estimators, the controller or expected scenario checkpoints. A coherent alteration of endpoint outputs and the entire trajectory could evade this check. The model omits ground effect and contact dynamics. Numerical agreement supports a software cross-check only. Physical fidelity, continued control and a safe landing remain unproven.
