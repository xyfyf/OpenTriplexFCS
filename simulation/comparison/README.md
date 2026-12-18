# Comparing two local SIL runs

[简体中文](README.zh-CN.md) · [Distributed runs](../distributed/README.md) · [Motion checks](../reference/README.md)

[compare.py](compare.py) checks whether two existing result trees agree frame by frame. A typical pair comes from two host builds of the same simulation. Every selected case gets the **104-column summary comparison**. Cases with `descent` also get a direct comparison of diagnostics, assembled commands and yaw. Receipts are unsigned. The comparison cannot establish origin, aircraft safety or physical accuracy.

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
2. Corresponding scenario bytes must match. Each side must name a single engine digest throughout. Different engine digests across sides are allowed. All receipts must report the same tool digests, a passing host-process audit and matching motion coverage. The current tool set includes the [descent checker](../distributed/descent_check.py). Older matching batches can be compared if their format and observations remain reproducible by the current reader.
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

## Additional checks for descent experiments

After the independent audits, each case with `descent` gets a second bounded pass over both traces. The reader rechecks the frame order, length and both SHA-256 digests. It compares the same frame, lane or command index on both sides before taking any maximum. A permutation of unequal lane values can therefore fail even with identical summary rows and peaks.

- In all three `descent` slots, publication must agree, including each `null`. For each publication the candidate mask, consecutive count, active mask and acceleration-valid bit must be identical integers.
- With `coast_ms`, the reader checks all three `coast` slots on every frame, including unpublished samples. Validity, age and the substitution bit must be identical integers. Invalid estimates still have their reported zeros checked.
- With `coast_control` enabled, each lane must agree on whether the ordinary controller used a temporary down position. The reader compares every non-null pair. The separate `coast` substitution bit describes the one-time descent reference at confirmation. The ordinary controller's override must be null on that frame and while active.
- The [recovery study](../descent/Recovery.md) checks all seven integer states of `rate_backup` exactly, then compares both rates by frame and lane. `rate_backup_frames` counts frames carrying the field. `rate_backup_uses` counts published lane samples using it.
- All 16 entries of `command` are checked after endpoint voting, holds and any limiting. These are effector requests. The yaw check uses the direct difference of `plant[38]` in radians without angle wrapping.

| Extra fields in `descent.max_abs` | Inclusive absolute limit |
|---|---:|
| `accel_mps2`, `abs_accel_residual_mps2` | 1e-11 m/s² |
| `predicted_roll_rate_change_radps`, `observed_roll_rate_change_radps` | 1e-12 rad/s |
| `reference_mps`, `coast_velocity_mps` | 1e-11 m/s |
| `integrated_mps`, `backup_mps` | 1e-11 m/s |
| `coast_down_m`, `coast_control_down_m` | 1e-10 m |
| `command_thrust_n` (six stations) | 1e-8 N |
| `command_tilt_rad` (six stations), `command_surface_rad` (four surfaces), `yaw_rad` | 1e-12 rad |

The original JSON fields and CSV layout stay unchanged. Only selections containing a descent case add a `descent` object. Its `cases` and `frames` cover just those cases. `lane_samples` counts non-null publications across the three lanes. `coast_frames` counts frames with the extra telemetry, once per frame regardless of validity. `max_abs` contains only quantities actually compared. Each command peak covers the corresponding group of effectors.

When any case enables `coast_control`, the object also includes `coast_control_frames` for all frames with that field and `coast_control_samples` for the number of lane overrides. A zero count leaves `coast_control_down_m` absent from the peaks.

## Interpretation

The tool compares the digests **reported by the two batches**. It cannot authenticate the generating tools or binary. It checks the structure and scope of the motion reports without repeating the independent integration. Use the original trusted builds and tools for `run.py --verify`, the lane replay and the independent motion review. Unlisted packet and plant components can differ even when the comparison passes. Identical omissions, common model errors or consistently rewritten records can also escape this comparison.
