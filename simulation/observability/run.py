# SPDX-License-Identifier: GPL-3.0-or-later
"""Compare vertical faults using the distributed SIL and a read-only residual check."""
import argparse
from collections import deque
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import stat
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
DISTRIBUTED = HERE.parent / "distributed"
sys.path[:0] = [str(DISTRIBUTED), str(HERE.parent)]
try:
    from ballot import decode
    from profile13 import PERIOD, SCHEMA, load, unique
    import records
finally:
    del sys.path[:2]

FRAMES = 3000
THRESHOLDS = (45, 12, 2)  # mm/s
SPANS = (20, 200)
REPORT = "observability.csv"


class StudyError(ValueError):
    """Only fixed labels and internal case IDs may enter diagnostics."""


def check(ok, message):
    if not ok:
        raise StudyError(message)


def cases():
    """The runner enforces the stated checkpoints even during offline verification."""
    check(PERIOD == 5000, "expected a 5 ms sample interval")
    result = {}

    def event(kind, start, rate, end=FRAMES):
        return dict(kind=kind, lanes=7, start=start, end=end, mmps=rate)

    def steps(starts, rate, shared=False):
        kinds = ["tracker-drift", "doppler-bias"]
        if shared:
            kinds.append("primary-drift")
        return [event(kind, start, rate) for start in starts for kind in kinds]

    def add(name, events, points):
        points = {0: dict(sent=7, votes0=7), **points}
        data = dict(schema=SCHEMA, id=name, frames=FRAMES, height_check=True, rate_guard=True,
                    inertial_guard=True, dual_window=True, events=events,
                    expect=dict(status="HORIZON", attempts=FRAMES, checkpoints=[
                        dict(frame=k, check=values) for k, values in sorted(points.items())]))
        raw = (json.dumps(data, sort_keys=True, indent=2) + "\n").encode("ascii")
        load(raw)
        result[name] = raw

    add("clean", [], {2999: dict(reference=0, unavailable=0, votes0=7)})
    for direction, rate in (("repeat", 80), ("reverse", -80)):
        for gap in (19, 20):
            denied = direction == "reverse" and gap == 19
            add(f"{direction}-{gap}", [event("primary-drift", 200, 80, 250),
                                      event("primary-drift", 270 + gap, rate)], {
                219: dict(pair_used=7), 288: dict(pair_used=7),
                289: dict(pair_used=7 if gap == 19 else 0),
                308: dict(pair_used=7 if gap == 19 and not denied else 0,
                          unavailable=7 if denied else 0),
                309: dict(pair_used=0 if denied else 7),
                2999: dict(unavailable=7 if denied else 0, votes0=7)})
    for sign, rate in (("positive", 39), ("negative", -39)):
        add("overlap-" + sign, [event("primary-drift", 200, 80, 650),
                                *steps(range(350, 1400, 210), rate)], {
            219: dict(pair_used=7), 668: dict(pair_used=7),
            669: dict(pair_used=0 if rate > 0 else 7, unavailable=7 if rate > 0 else 0),
            2999: dict(pair_used=0 if rate > 0 else 7, votes0=7)})
    for name, starts, rate in (("common-39", range(200, 1250, 210), 39),
                               ("common-8", range(220, 2600, 230), 8),
                               ("constant-39", [0], 39)):
        add(name, steps(starts, rate, True), {2999: dict(reference=0, unavailable=0, votes0=7)})
    return result


class Residual:
    """One lane. Only the transmitted vertical speed and local down acceleration enter."""
    def __init__(self):
        self.history = deque(maxlen=max(SPANS) + 1)
        self.count = {(span, limit): 0 for span in SPANS for limit in THRESHOLDS}

    def observe(self, speed, accel):
        check(math.isfinite(speed) and math.isfinite(accel), "nonfinite diagnostic input")
        integral = 0.
        if self.history:
            _, last, total = self.history[-1]
            integral = total + (last + accel) * (PERIOD / 2_000_000.)
        self.history.append((speed, accel, integral))
        alarms = set()
        for span in SPANS:
            if len(self.history) <= span:
                continue
            prior, _, start = self.history[-span-1]
            error = abs((speed - prior) - (integral - start))
            for limit in THRESHOLDS:
                key = span, limit
                self.count[key] = self.count[key] + 1 if error > limit / 1000. else 0
                if self.count[key] >= 3:
                    alarms.add(limit)
        return alarms


def measure(folder):
    receipt = json.loads((folder / "receipt.json").read_bytes(), object_pairs_hook=unique)
    observed = receipt["observed"]
    check(receipt["passed"] is True and receipt["id"] == folder.name and
          observed["status"] == "HORIZON" and observed["attempts"] == FRAMES,
          "incomplete distributed case")
    lanes = [Residual() for _ in range(3)]
    counts = dict.fromkeys(THRESHOLDS, 0)
    first = dict.fromkeys(THRESHOLDS)
    digest = hashlib.sha256()
    with (folder / "trace.jsonl").open("rb") as stream:
        for k in range(FRAMES):
            line = stream.readline(32769)
            check(0 < len(line) <= 32768, "bad trace length")
            digest.update(line)
            item = json.loads(line, object_pairs_hook=unique)
            # These particular scenarios have uninterrupted telemetry and no reboot.
            # Reject a gap rather than integrating across a missing sample.
            check(item["frame"] == k and item["status"] == [0, 0, 0] and
                  len(item["end"]) == 10 and all(e[2] == 7 for e in item["end"]),
                  "expected three senders and ten unanimous ballots")
            alarms = set()
            for i, lane in enumerate(lanes):
                quality, acceleration = item["inertial"][i]
                check(quality & 8, "missing acceleration")
                speed = decode(item["wire"][i], i, 1, k)[5]
                alarms.update(lane.observe(speed, acceleration))
            for limit in alarms:
                counts[limit] += 1
                if first[limit] is None:
                    first[limit] = k
        check(not stream.read(1) and digest.hexdigest() == receipt["trace_sha256"], "trace mismatch")
    # Ground truth and source decisions enter scoring only after the diagnostics.
    row = dict(case=folder.name, peak_down_error_m=observed["peak_down_error_m"],
               max_abs_height_error_m=observed["max_abs_height_error_m"],
               pair_frames=observed["frames"]["pair_used"],
               first_unavailable=observed["first"]["unavailable"])
    row.update({f"alarm_{t}_frames": counts[t] for t in THRESHOLDS})
    row.update({f"first_alarm_{t}": first[t] for t in THRESHOLDS})
    return dict(row, trace_sha256=digest.hexdigest())


def compare(rows):
    data = {r["case"]: r for r in rows}
    check(all(data[f"repeat-{n}"]["peak_down_error_m"] < .04 for n in (19, 20)) and
          data["reverse-19"]["first_unavailable"] == 308 and
          data["reverse-19"]["peak_down_error_m"] > 1. and
          data["reverse-20"]["peak_down_error_m"] < .04 and
          data["overlap-positive"]["first_unavailable"] == 669 and
          data["overlap-positive"]["peak_down_error_m"] < .10 and
          data["overlap-negative"]["peak_down_error_m"] > 2.,
          "recovery or overlap contrast changed")
    check(data["common-39"]["peak_down_error_m"] > 2. and
          data["constant-39"]["peak_down_error_m"] > .5 and
          data["common-39"]["alarm_45_frames"] == 0 < data["common-39"]["alarm_12_frames"] and
          data["common-8"]["alarm_45_frames"] == data["constant-39"]["alarm_12_frames"] == 0 and
          0 < data["common-8"]["alarm_12_frames"] < data["common-39"]["alarm_12_frames"] and
          data["clean"]["alarm_12_frames"] == 0 < data["clean"]["alarm_2_frames"],
          "threshold contrast changed")
    table = io.StringIO()
    writer = csv.DictWriter(table, fieldnames=rows[0], lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    return table.getvalue().encode("ascii")


def distributed(build, runs, inputs, replay):
    cmd = [sys.executable, "-B", DISTRIBUTED / "run.py", "--build", build,
           "--verify" if replay else "--out", runs]
    for path in inputs:
        cmd.extend(("--case", path))
    result = subprocess.run(cmd, stdin=subprocess.DEVNULL, capture_output=True)
    check(result.returncode == 0, "distributed run or verification failed")


def study(build, root, replay):
    inputs = cases()
    check(not root.resolve().is_relative_to(HERE.parents[1]),
          "choose a directory outside the repository")
    runs, report = root / "runs", root / REPORT
    if replay:
        before = records.validate_run(runs, inputs)
        check({p.name for p in runs.iterdir()} == set(inputs), "wrong set of runs")
        paths = [runs / name / "scenario.json" for name in inputs]
        check(all(p.read_bytes() == raw for p, raw in zip(paths, inputs.values())),
              "changed study scenario")
        distributed(build, runs, paths, True)
    else:
        root.mkdir(parents=True, exist_ok=False)
        with tempfile.TemporaryDirectory(dir=root) as temporary:
            paths = []
            for name, raw in inputs.items():
                path = Path(temporary) / (name + ".json")
                path.write_bytes(raw)
                paths.append(path)
            distributed(build, runs, paths, False)
        before = records.validate_run(runs, inputs)
    rows = [measure(runs / name) for name in inputs]
    data = compare(rows)
    check(before == records.validate_run(runs, inputs), "records changed during study")
    if replay:
        info = report.lstat()
        check(stat.S_ISREG(info.st_mode) and
              not getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT and
              info.st_size == len(data) and report.read_bytes() == data, "comparison mismatch")
    else:
        with report.open("xb") as output:
            output.write(data)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", required=True, type=Path, help="trusted CMake build with triplex_node")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path, help="new directory outside the checkout")
    mode.add_argument("--verify", type=Path, help="recompute the comparison offline")
    args = parser.parse_args()
    try:
        rows = study(args.build, args.verify or args.out, bool(args.verify))
    except (OSError, ValueError, ArithmeticError, LookupError, TypeError, RecursionError,
            RuntimeError, subprocess.SubprocessError) as error:
        print("Study failed", str(error) if isinstance(error, StudyError) else type(error).__name__,
              file=sys.stderr)
        return 1
    print("Case                Proposal m  Tracking m  Pair frames  Alarm frames at 45/12/2 mm/s")
    for r in rows:
        counts = "/".join(str(r[f"alarm_{t}_frames"]) for t in THRESHOLDS)
        print(f"{r['case']:18}  {r['peak_down_error_m']:10.5f}  {r['max_abs_height_error_m']:10.5f}"
              f"  {r['pair_frames']:11}  {counts}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
