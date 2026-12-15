# T6 V0.9 | Assurance and test readiness

[Project home](../README.md) · [简体中文](README.zh-CN.md)

This directory records the research baseline of 15 December 2026. All 12 release gates remain open. None of the 13 board, HIL and installation tests has run. No evidence supports an accepted certification plan, installation approval or production release. Review proposed values and test methods against a controlled aircraft configuration.

1. Read the [jurisdictional review and seven hazard hypotheses](Basis.md). Trace ownership and required evidence through the [gate register](gates.csv).
2. Review power, clocks, independent readback and injection boundaries in the [board and HIL plan](Bench.md). See the [test register](hil_cases.csv) and [blank record](run_record.csv).
3. Supply aircraft-specific envelopes, measurement methods, independent witnessing and test results for a representative configuration. Retain every counterexample.

## Using the evidence

- The [historical evidence manifest](baseline/manifest.csv) lists archived copies of selected **software test records** from V0.6 and V0.8. Keep the counterexamples for regression testing. The engineering directory records the new V0.9 work separately. Earlier results carry no V0.9 verification credit and close no release gates for passenger service.
- The [source register](sources.csv) records URLs, original byte counts and SHA-256 hashes for 18 official sources. Web content can change. See the [certification basis review](Basis.md) for clause references. Each certification project needs its own configuration control.
- From this directory, run `python -B verify.py` to check matrix references, open status, the hashes of historical extracts and key counterexamples. A successful check establishes consistency within this research snapshot only. It grants no hardware acceptance or airworthiness approval.
- The hardware plan defines a proposed scope for verification. See the [bench guide](../bench/README.md) for electric propulsion bench data collection and integrity checks. The tool sends no data to the flight controller. Evaluate evidence reuse only after the manufacturer, quality and certification teams agree on the test article, methods, conditions and data rights.
