# Comparing two local SIL runs

[简体中文](README.zh-CN.md) · [Distributed runs](../distributed/README.md) · [Motion checks](../reference/README.md)

[compare.py](compare.py) checks whether two existing result trees agree frame by frame. A typical pair comes from two host builds of the same simulation. A passing comparison covers the **selected cases and the 104 summary columns**. Receipts are unsigned. The comparison cannot establish origin, aircraft safety or physical accuracy.

## Run offline

Use a trusted checkout and Python 3.10+ from the repository root. Pass two distinct directories whose direct children are the corresponding case folders. For a lab output select its `records` directory. For a [loss-onset study](../sensitivity/README.md) select its `runs` directory.

```sh
python -I -B -S simulation/comparison/compare.py ../lab-a/records ../lab-b/records
python -I -B -S simulation/comparison/compare.py ../study-a/runs ../study-b/runs
python -B -S simulation/comparison/test_compare.py
```

The first two commands only read existing files. They use the standard library and trusted project modules. They start no processes, execute no engine and take no paths or commands from file contents. The [tests](test_compare.py) create synthetic cases in temporary storage.

Exit status 0 prints a single JSON summary with case and frame counts, terminal counts, the number of exact columns, whether the engine hashes agree and maximum absolute differences by field. Status 1 means invalid, changed or inconsistent inputs. Status 2 means incorrect usage. Diagnostics use fixed messages, a one-based case ordinal in sorted directory order and a zero-based frame number when available. Input names, paths, raw values, hashes and parser messages stay out of the output. Keep comparison results local.

## What is checked

1. [Layout checks](../records.py) reject links, Windows reparse points and nonregular record files. The case sets must be identical and nonempty. Each case supplies `scenario.json`, `receipt.json`, `summary.csv` and `trace.jsonl`. The reader checks metadata again after comparison. Keep both trees stationary during the run. A metadata snapshot is no substitute for a filesystem lock.
2. Corresponding scenario bytes must match. Each side must name a single engine digest throughout. Different engine digests across sides are allowed. All receipts must report the same eight tool digests, a passing host-process audit and matching motion coverage. Older matching batches can be compared if their format and observations remain reproducible by the current reader.
3. The trusted [ballot audit](../distributed/audit.py) processes each ordered trace and regenerates the observations and canonical CSV digest. The comparison checks the SHA-256 of each scenario, trace and original summary against its receipt. It checks the terminal status and frame count against the scenario. It streams the two canonical CSVs in order, rejects missing, extra or malformed rows and retains only per-case metadata, bounded audit state and running maxima.
4. All 94 discrete columns must agree exactly, including frame indices, masks, local votes, winners, holds and restart indicators. The ten remaining columns must be finite. Differences equal to the limits below are accepted. No relative tolerance or rounding is applied.

| Summary fields | Absolute limit |
|---|---:|
| `peak_force_residual_n` | 1e-8 N |
| `peak_moment_residual_nm` | 1e-8 N·m |
| `height_m`, `height_error_m`, `peak_down_error_m`, `raw_error_m` | 1e-10 m |
| `down_mps` | 1e-11 m/s |
| `roll_rad`, `pitch_rad`, `tilt_rad` | 1e-12 rad |

These are tight regression limits for host floating-point differences. For example, a 34-case pair covering 109,398 frames had peak differences of 1.03e-11 N·m and 1.21e-12 m. That observation provides no hardware tolerance or universal numerical error bound.

The tool compares the digests **reported by the two batches**. It cannot authenticate the generating tools or binary. It checks the structure and scope of the motion reports without repeating the independent integration. Use the original trusted builds and tools for `run.py --verify`, the lane replay and the independent motion review. Values absent from the summary can differ even when all 104 columns agree. Identical omissions, common model errors or consistently rewritten records can also escape this comparison.
