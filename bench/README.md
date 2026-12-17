# T6 V0.9 | Electric propulsion bench record checks

[简体中文](README.zh-CN.md) · [POSIX periodic messaging check](rtos/README.md)

**Joint demonstration for test and commercial teams.** Before discussing whether a propulsion model represents a particular aircraft, check whether the manufacturer’s records cover the relevant temperatures, power conditions and winding configurations. This tool flags late data, missing conditions and repeated waveforms. It gives reviewers the original row number of the lowest thrust sample.

**Offline use only.** All included samples are synthetic. No equipment, hardware-in-the-loop rig or aircraft was connected. A successful check admits a file to engineering review only. It establishes no sustained thrust, safety margin, post-failure controllability, airworthiness or commercial release. The tool has no path for automatically loading a model or parameters into a controller.

## Three-minute demonstration

Use Python 3.12 in this directory. The examples require only the standard library and work offline. Use a fresh output directory for every invocation to protect earlier evidence. These commands work in Windows PowerShell.

```powershell
python -B check.py --plan examples/plan.json --csv examples/valid.csv --source synthetic --out review-valid
python -B check.py --plan examples/plan.json --csv examples/stale.csv --source synthetic --out review-stale
python -B check.py --plan examples/plan.json --csv examples/incomplete.csv --source synthetic --out review-incomplete
python -B test_check.py
```

| Example | Reproduced outcome | Recommended action |
|---|---|---|
| [Complete synthetic records](examples/valid.csv) | 4 test cells, 8 runs, 408 samples. Exit 0. Trace [cell statistics](evidence/valid/cells.csv) and [run statistics](evidence/valid/runs.csv) back to the source rows. | Review the lowest reading and error budget with engineering. |
| [Excess latency](examples/stale.csv) | Sample age at receipt exceeds the limit on row 67. Exit 2. [Rejection record](evidence/stale/audit.json) | Investigate the clock and acquisition chain. Retain the original records. |
| [Missing coverage](examples/incomplete.csv) | Only one hot run with winding B alone. The example requires at least two. Exit 2. [Rejection record](evidence/incomplete/audit.json) | Locate missing records or repeat the test if required. |

In run R02 the thrust on row 53 is 10,443 N. Subtracting the plan’s 50 N allowance gives 10,393 N. Use this example to verify arithmetic and traceability. Keep it out of product specifications, flight simulation capability inputs and commercial guarantees.

The [self-test log](evidence/tests.log) covers 28 checks. Run `python -B examples.py --out generated` to create a fresh set of examples and blank templates. Self-tests use temporary directories and include a simulated calibration file binding check.

## Receiving a manufacturer’s archive

1. Copy the [blank measured-data plan](templates/plan.json) and [sample template](templates/measurements.csv) into an authorized location outside the repository. Have the test engineer review and uniquely identify the revision. Each plan covers one controlled set of parts, installation, rig and measurement chain. Changes to hardware, software, propellers or calibration need a new plan.
2. Retain original records, unit mappings and conversion scripts. Convert data on a common time base to the format below. Preserve missing samples as gaps. Do not duplicate, interpolate or zero-fill them. Sort runs by UTC start and keep each run contiguous.
3. Record the calibration file’s lowercase hexadecimal SHA-256, validity interval and absolute thrust uncertainty in the plan. PowerShell can compute the digest with `(Get-FileHash -Algorithm SHA256 -LiteralPath calibration.pdf).Hash.ToLowerInvariant()`. A manually reviewed calibration archive can serve as evidence. A matching digest alone establishes neither qualifications nor the authenticity of signatories, methods or contents.
4. Run the command below in a local environment authorized to process the records, with a copy of the checker. The plan, every row and the command must all declare `measured`. Never relabel synthetic examples as measurements.
5. Archive the plan, raw data, conversion rationale, calibration evidence, test configuration, photographs and report. Engineering reviewers determine the original time basis, test limits, physical plausibility and applicability. Keep original archives and personal or supplier-confidential information out of demonstration materials.

```powershell
python -B check.py --plan plan.json --csv measurements.csv --source measured --cert calibration.pdf --out review-lot-001
```

### Input contract

Supply UTF-8 comma-separated text with one sample per row. Match the template’s column names, order, case and units exactly. Use a decimal point with at most nine integer digits and six fractional digits. The CSV rejects NaN, infinity and scientific notation. IDs are up to 64 characters long. Begin with an ASCII letter or digit. Later characters may also include `_`, `.` and `-`. Reserved placeholders such as `TBD` are invalid.

| Fields | Definition and constraints |
|---|---|
| `source`, `plan_id`, `article_id` | Data origin, plan revision and test article configuration. Each row must agree with the plan. |
| `run_id`, `start_utc` | Unique run and start time in YYYY-MM-DDTHH:MM:SSZ format, at a whole second. The first sample offset is zero. Both fields stay constant within a run. Runs cannot overlap. |
| `cell`, `winding` | Planned test condition and winding state. Use `dual` for both windings, `single_A` or `single_B` for only A or B. |
| `sample_us`, `received_us` | Sample and receipt offsets from a common start on one clock in nonnegative integer microseconds. Both increase strictly. Receipt cannot precede sampling. |
| `bus_V`, `current_A`, `soc_pct` | Simultaneous DC bus voltage, current and battery state of charge in percent. Consumption is positive. Regeneration is outside this version. |
| `ambient_C`, `winding_C` | Ambient temperature and temperature at the planned winding measurement point in degrees Celsius. |
| `rpm`, `thrust_N`, `reaction_Nm` | Speed magnitude, positive thrust and signed reaction torque. Define signs and reference points for each configuration. |
| `quality` | Source device quality flag. Only `OK` is accepted. Investigate faults, unknowns, blanks or changed units. |

The [synthetic plan](examples/plan.json) shows the complete format. Test owners set real operating ranges, duration, repeats, instrument accuracy and timing constraints according to purpose. The sample’s one-second runs, two runs per cell, 2,000 µs maximum age and 22,000 µs maximum interval are **software test conditions**. The checker requires at least two runs per cell and a minimum duration no shorter than the maximum interval. These software constraints carry no regulatory authority.

- Set `schema` to `T6-BENCH-0.9.0`. The instrument or measurement chain version is `instrument_id`. The calibration record is `calibration_id`. Validity includes the start instant and excludes expiry. All receipt times must remain within the interval.
- List mandatory conditions in `cells`. Each ID is unique. The `ranges` define inclusive acquisition limits for all eight physical quantities. Include plausible underperformance. Never discard low thrust readings by setting a desired performance threshold as a data validity limit.
- `min_duration_us` uses the last sample time minus the first. `max_gap_us` bounds adjacent samples. `max_age_us` limits the age at receipt of each sample. The checker cannot evaluate inter-device synchronization or the full delay from fault detection to actuation.
- Duplicate detection hashes the decimal-normalized sequences of all eight physical quantities over a run. Changing identifiers or timestamps cannot hide identical sequences. Quantization may also flag identical steady readings. This test cannot establish that runs are independent.

### Outputs and limitations

Check the result, tool digest, input digests and output digests in [audit.json](evidence/valid/audit.json). Exit 0 means `REVIEW_ONLY`, exit 2 indicates rejection and exit 3 signals an existing output directory or write failure. Quarantine the entire batch after a rejection, missing completion log, digest mismatch or execution anomaly. Checks stop at the first defect. Document corrections and retest in another directory.

For each cell, `screened_N` is the **lowest observed thrust over all runs minus the plan’s absolute uncertainty**, floored at zero. The original minimum is retained. Peak power is the maximum product of voltage and current at the same sample. Different extrema may come from different runs. No resampling, extrapolation, confidence intervals or system battery load aggregation is performed. These statistics cannot establish a thermal steady-state lower bound, sustained capability after failure or a basis for propulsion selection.

The tool cannot establish thermal equilibrium, dynamic response or stable propeller speed. It does not validate blade pitch, atmospheric pressure, density altitude, inflow, bus coupling, aging or shared cooling failures. Before aircraft-specific assessment, the test lead should independently establish measurement locations, the error budget and supporting evidence on a controlled configuration.
