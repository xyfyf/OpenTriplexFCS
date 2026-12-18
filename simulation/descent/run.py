# SPDX-License-Identifier: GPL-3.0-or-later
"""Simulate or recheck the bounded, synthetic outer-station descent study."""
import argparse
import csv
import io
from pathlib import Path
import subprocess
import sys

from conditions import DISTRIBUTED, FAMILIES, HERE, require, select
import metrics

sys.path.insert(0, str(HERE.parent))
try:
    from study_files import check_inputs, check_runs, outside, read_local
finally:
    sys.path.pop(0)


REPORT = "descent.csv"
REPORT_LIMIT = 1024 * 1024
INPUTS = ("id", "family", "terminal", "onset_frame", "stations", "descent", "evidence_policy",
          "confirm_frames", "feedback_noise_n", "thrust_tau_ms", "climb_feedforward", "latch_us")


def preamble(v):
    case = v.case
    loss = next((e for e in case["events"] if e["kind"] == "station-loss"), {})
    return (v.name, v.family, case["expect"]["status"], loss.get("start"), loss.get("stations", 0),
            case.get("descent", "off"), case.get("evidence_policy"), case.get("confirm_frames"),
            case.get("feedback_noise_n", 0), case["thrust_tau_ms"], int(case["climb_feedforward"]),
            case.get("latch_us", 0))


def extract(vectors, runs):
    """Recompute counts and first confirmations, never derive an oracle from the current run."""
    output = io.StringIO()
    writer = csv.writer(output, lineterminator="\n")
    writer.writerow((*INPUTS, *metrics.FIELDS))
    for v in vectors:
        results = metrics.measure(runs / v.name, v.case)
        for key, expected in v.expected.items():
            require(results[key] == expected, f"{v.name} differs from regression field {key}")
        if v.case.get("descent") == "endpoint":
            require(results["peak_request_step_n"] <= 800. + 1.e-9 and
                    results["switch_over_800_n_station_frames"] == 0,
                    f"{v.name} endpoint step exceeded")
        writer.writerow((*preamble(v), *(results[key] for key in metrics.FIELDS)))
    return output.getvalue().encode("ascii")


def verify_location(build, destination):
    outside(destination)
    require(not build.resolve().is_relative_to(destination.resolve()),
            "use a trusted build outside the evidence tree")


def invoke(build, runs, sources, inputs, check, replay):
    # Short validated basenames avoid the Windows command line length limit.
    # The working directory contains only the exact generated scenario files.
    command = [sys.executable, "-B", DISTRIBUTED / "run.py", "--build", build.resolve(),
               "--verify" if check else "--out", runs.absolute()]
    selection = [part for name in inputs for part in ("--case", name + ".json")]
    result = subprocess.run(command + selection, cwd=sources, stdin=subprocess.DEVNULL)
    require(result.returncode == 0, "distributed motion or ballot check failed")
    if replay:
        check_inputs(sources, inputs)
        command = [sys.executable, "-B", DISTRIBUTED / "replay_lanes.py", "--build", build.resolve(),
                   "--run", runs.absolute()]
        result = subprocess.run(command + selection, cwd=sources, stdin=subprocess.DEVNULL)
        require(result.returncode == 0, "deterministic replay failed")


def study(build, destination, vectors, check, replay=False, page=None, *, recovery=False):
    verify_location(build, destination)
    if recovery:
        import recovery_metrics as analysis
        if page:
            import recovery_view as view
    elif page:
        import view
    if page:
        view.destination(page, destination, build, vectors)
    sources = destination / "cases"
    runs = destination / "runs"
    report = destination / (analysis.REPORT if recovery else REPORT)
    inputs = {v.name: v.source for v in vectors}
    require(len(inputs) == len(vectors) and inputs, "empty or duplicate selection")
    if check:
        original = read_local(report, REPORT_LIMIT)
        before = check_runs(runs, inputs)
    else:
        destination.mkdir(parents=True, exist_ok=False)
        sources.mkdir()
        for name, raw in inputs.items():
            with (sources / (name + ".json")).open("xb") as stream:
                stream.write(raw)
    check_inputs(sources, inputs)
    invoke(build, runs, sources, inputs, check, replay)
    after = check_runs(runs, inputs)
    require(not check or after == before, "records changed during verification")
    result = analysis.extract(vectors, runs) if recovery else extract(vectors, runs)
    require(len(result) <= REPORT_LIMIT, "oversized numeric report")
    check_inputs(sources, inputs)
    require(check_runs(runs, inputs) == after, "records changed during measurement")
    if check:
        require(original == result == read_local(report, REPORT_LIMIT),
                "local study report differs from the recomputed one")
    else:
        with report.open("xb") as stream:
            stream.write(result)
    if page:
        html = view.render(view.payload(result, vectors, runs))
        check_inputs(sources, inputs)
        require(after == check_runs(runs, inputs) and result == read_local(report, REPORT_LIMIT),
                "changed study during display")
        view.destination(page, destination, build, vectors)
        with page.open("xb") as target:
            target.write(html)
    return result


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--build", required=True, type=Path, help="trusted CMake build with triplex_node")
    op = p.add_mutually_exclusive_group(required=True)
    op.add_argument("--out", type=Path, help="new directory outside the checkout")
    op.add_argument("--verify", type=Path, help="read-only local record verification")
    p.add_argument("--replay", action="store_true", help="also run the trusted lane and plant binaries")
    p.add_argument("--view", type=Path, help="new offline HTML file outside the study (standard or full)")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--full", action="store_true", help="all families, including two complete missions")
    mode.add_argument("--family", choices=FAMILIES, help="one complete family")
    mode.add_argument("--id", action="append", help="one case ID from conditions.csv, repeatable")
    args = p.parse_args(argv)
    try:
        vectors = select(args.full, args.family, args.id or ())
        study(args.build, args.verify or args.out, vectors, bool(args.verify), args.replay, args.view)
        count = sum(v.case["expect"]["attempts"] for v in vectors)
        print(f"Checked {len(vectors)} cases, {count} attempts. Expected adverse outcomes included.")
        return 0
    except (ArithmeticError, KeyError, OSError, ValueError, TypeError, RecursionError,
            csv.Error, subprocess.SubprocessError) as error:
        # Do not copy exception text containing a path, a source row or an environment value.
        print("Descent study failed.", str(error) if type(error) is ValueError else type(error).__name__,
              file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
