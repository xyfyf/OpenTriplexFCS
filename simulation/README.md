# Simulation development entry point

[简体中文](README.zh-CN.md) · [Architecture and community roadmap](../docs/references/Simulation-Ecosystem.md)

Run the six-tilt aircraft model, three logical lanes and ten receivers from source. Combine faults, declare expected outcomes and review frame-level evidence. The quick regression uses a C11 compiler, CMake and the Python 3.10+ standard library.

## Run the public cases

Run these commands from the repository root. This example uses Ninja and the same Python entry point on Linux and Windows.

```sh
cmake -S . -B ../ot-sim -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build ../ot-sim --target triplex_scenario
python -B simulation/run.py --build ../ot-sim --out ../ot-sim-run
```

Use `--case simulation/scenarios/combined-split.json` to select a single case. Repeat `--case` to select several. Choose a new output directory. Each case retains the original JSON, complete CSV, standard error and a JSON receipt. The receipt hashes the original case, executable and trace, and records an LF-normalized trace hash for cross-platform comparison. Unexpected results retain the original records. An expected refusal can pass the regression while the hazard remains visible in the simulation result.

## Add a case

Copy the [combined link split](scenarios/combined-split.json) and edit its identifier, frame limit, events and checkpoints. Frames start at zero and events use the half-open interval `[start, end)`. Concurrent events of the same kind combine their masks by bitwise OR. Injection ends at the specified boundary. The flight logic still governs recovery and re-entry.

| Event | Additional fields | Behavior |
| --- | --- | --- |
| `imu-drop` | `lanes` | Fail virtual IMU reads |
| `path-drop` | `lanes`, `path` | Suppress copies from these sources on the selected path |
| `receiver-cut` | `lanes`, `path`, `receiver` | Suppress copies at the selected receiver |
| `monitor-veto` | `lanes` | Simulate a monitor revoking transmit grants |
| `station-loss` | `stations` | Simulate a loss of the specified propulsion stations |

`lanes` is a mask from 1 to 7 with P1 in the least significant bit. `stations` ranges from 1 to 63 with station 0 in the least significant bit. Paths are `a` and `b`. Receivers are numbered 0 to 9. Each case allows up to 27,600 frames and 128 events. The `expect` object records the number of commits, last stage, flight result and selected CSV values at important frames.

The Python checker independently reconstructs receiver source sets from the fault schedule and recorded transmit grants. It checks the copy count, ballot provenance, commits and checkpoints. The grants are observations. Command values and physical fidelity require separate validation.

## Related simulation levels

- **Host closed loop** — [Existing six-degree-of-freedom, navigation and link tests](../docs/v012/Guide.md).
- **Partition services** — [APEX host test doubles](../runtime/avionics/README.md) exercise startup, sampling, timeouts and commit.
- **Processor instructions** — [Cortex‑R5 and e500mc replay](../engineering/README.md) covers selected programs, big-endian ABI and serialization.
- **Logic and circuits** — [KiCad, RTL and passive circuit checks](../hardware/README.md).

Public scenarios use synthetic time. Physical environments, target worst-case execution time and aircraft installation compliance require applicable independent evidence.
