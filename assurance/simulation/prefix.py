# SPDX-License-Identifier: GPL-3.0-or-later
"""Read-only OT12 indistinguishability check for two synthetic recovery cases."""
import base64
from contextlib import ExitStack
import csv
from hashlib import sha256
import io
from itertools import zip_longest
from pathlib import Path
import struct
import sys

ROOT = Path(__file__).resolve().parents[2]
SIM = ROOT / "simulation"
# Only trusted project code. A study supplies data, never a module or a build.
sys.path[:0] = [str(ROOT), str(SIM), str(SIM / "descent"), str(SIM / "distributed")]
try:
    from assurance.simulation import distributed as safety
    from simulation.comparison import compare as host
    from simulation.reference import check as motion
    from simulation.study_files import check_inputs, check_runs, read_local
    import ballot
    import recovery_cases
    import recovery_metrics
finally:
    del sys.path[:4]


NAMES = ("split-sources-rate", "paired-sources-rate")
ONSET, CHANGE, WINDOW = 917, 936, 20
OUTCOMES = ((1293, 357, 158, 221), (1554, 0, 0, 1262))
REPORT_LIMIT = 1024 * 1024


def require(ok, message):
    if not ok:
        raise ValueError(message)


def selection(raw, full):
    """Accept a canonical pair, default sweep or full sweep in catalog order."""
    pair = [v for v in full if v.name in NAMES]
    require(tuple(v.name for v in pair) == NAMES, "missing reviewed pair")
    reader = csv.reader(io.StringIO(raw.decode("ascii"), newline=""), strict=True)
    require(tuple(next(reader, ())) == recovery_metrics.FIELDS, "invalid header")
    rows = {}
    for row in reader:
        require(len(row) == len(recovery_metrics.FIELDS) and len(rows) < len(full)
                and row[0] not in rows, "wrong report shape")
        rows[row[0]] = row
    for vectors in (pair, [v for v in full if v.quick], full):
        if list(rows) == [v.name for v in vectors] and all(name in rows for name in NAMES):
            return vectors, pair, [rows[name] for name in NAMES]
    raise ValueError("wrong recovery selection")


def check_stimuli(pair):
    """The only varied input is whether lane 1 also sees the Doppler bias."""
    settings = []
    for v, mask in zip(pair, (1, 3), strict=True):
        case = v.case
        require(case["events"] == [
            dict(kind="station-loss", start=ONSET, end=3600, stations=1),
            dict(kind="primary-drift", start=ONSET, end=2517, lanes=3, mmps=900),
            dict(kind="doppler-bias", start=ONSET, end=2517, lanes=mask, mmps=900)],
            "changed stimulus")
        require(case["gap_policy"] == "strict" and case["evidence_policy"] == "integrated"
                and case["rate_backup"] and case["coast_control"], "changed policy")
        settings.append({k: value for k, value in case.items() if k not in ("events", "expect", "id")})
    require(settings[0] == settings[1], "unpaired settings")


def audit(runs, vector, tools):
    folder = runs / vector.name
    source, case, receipt = host.metadata(folder, vector.name)
    require(source == vector.source and receipt["tools_sha256"] == tools, "scenario or tool hashes")
    for mode, index in (("single", 1), ("window", 2)):
        for name, bounds in motion.GROUPS.items():
            peak = receipt["motion_reference"]["peaks"][mode][name]
            require(peak["max_abs"] <= bounds[index], "motion peak outside tolerance")
    host.audit_trace(folder, case, receipt)
    summary = read_local(folder / "summary.csv", host.LIMITS["summary.csv"])
    require(sha256(summary).hexdigest() == receipt["summary_sha256"], "summary digest")
    with (folder / "trace.jsonl").open("rb") as stream:
        host.motion(motion.verify(case, stream), case)
    return receipt


def decision(item, k, split):
    """Independently inspect the unmasked graph and all ten actual decisions."""
    crossed = split and k >= CHANGE
    offers = {i: ballot.decode(text, i, 1, k) for i, text in enumerate(item["wire"])}
    require(set(ballot.edges(offers)) == ({(1, 2)} if crossed else {(0, 1)}), "unexpected edge")
    eligible = 7 if k == ONSET else 3
    votes, winner, holds = (0, 3, k - CHANGE + 1) if crossed else (3, 0, 0)
    expected = [7, eligible, votes, winner, 0, 0, 0, 0, 4, holds, 1, 1, 1]
    require(len(item["end"]) == 10 and all(end[:13] == expected for end in item["end"]),
            "unexpected endpoint decision")


def contrast(k, left, right):
    """Compare both complete copies including headers and CRCs on every lane."""
    require(left["frame"] == right["frame"] == k, "shifted trace")
    require(len(left["wire"]) == len(right["wire"]) == 3, "missing lane")
    if k <= CHANGE:
        differing = []
        for i, (a, b) in enumerate(zip(left["wire"], right["wire"])):
            x, y = (base64.b64decode(text, validate=True) for text in (a, b))
            require(len(x) == len(y) == 544, "incomplete OT12 copies")
            if x != y:
                differing.append(i)
        require(differing == ([1] if k == CHANGE else []), "unexpected OT12 difference")
    if k < CHANGE:
        require(all(left[key] == right[key] for key in ("end", "command", "plant")),
                "different endpoint, request or plant")
    if k >= ONSET:
        decision(left, k, True)
        decision(right, k, False)
        # These sender diagnostics are absent from the OT12 wire image.
        require(left["height_source"] == [2, int(k >= CHANGE), 0]
                and right["height_source"] == [2, 2, 0], "unexpected sender sources")
        if k == ONSET:
            require(left["rate_backup"][1][2] == 0 and right["rate_backup"][1][2] == 1,
                    "unexpected backup age at onset")
        if k >= 923:
            require([x[4] for x in left["rate_backup"]] == [1, 0, 0]
                    and [x[4] for x in right["rate_backup"]] == [1, 1, 0],
                    "unexpected backup use")


def compare(runs, pair, receipts):
    with ExitStack() as stack:
        streams = []
        for v, receipt in zip(pair, receipts, strict=True):
            source = stack.enter_context((runs / v.name / "trace.jsonl").open("rb"))
            streams.append(host.trace_lines(source, v.case["expect"]["attempts"],
                                            receipt["trace_sha256"]))
        # Exhaust both unequal-length streams so both length and digest checks run.
        compared = 0
        for k, (left, right) in enumerate(zip_longest(*streams)):
            if k < CHANGE + WINDOW:
                require(left and right, "incomplete edge change")
                contrast(k, safety.parse(left), safety.parse(right))
                compared += 1
        require(compared == CHANGE + WINDOW, "truncated comparison")


def check_outcomes(rows, generated):
    reader = csv.reader(io.StringIO(generated.decode("ascii"), newline=""), strict=True)
    require(tuple(next(reader, ())) == recovery_metrics.FIELDS and rows == list(reader),
            "recovery metrics mismatch")
    for row, expected in zip(rows, OUTCOMES, strict=True):
        values = dict(zip(recovery_metrics.FIELDS, row, strict=True))
        fields = ("attempts", "held_frames", "limits_frames", "rate_used_lane_frames")
        require(values["terminal"] == "GROUND"
                and all(values[key] == "923" for key in recovery_cases.FIRST)
                and tuple(int(values[key]) for key in fields) == expected,
                "unexpected recovery outcome")


def review(study):
    report = study / recovery_metrics.REPORT
    raw = read_local(report, REPORT_LIMIT)
    vectors, pair, rows = selection(raw, recovery_cases.select(full=True))
    check_stimuli(pair)
    inputs = {v.name: v.source for v in vectors}
    runs = study / "runs"
    check_inputs(study / "cases", inputs)
    before = check_runs(runs, inputs)
    tools = safety.tool_hashes()
    receipts = [audit(runs, v, tools) for v in pair]
    require(len({r["engine_sha256"] for r in receipts}) == 1, "mixed engines")
    compare(runs, pair, receipts)
    check_outcomes(rows, recovery_metrics.extract(pair, runs))
    check_inputs(study / "cases", inputs)
    require(before == check_runs(runs, inputs) and read_local(report, REPORT_LIMIT) == raw
            and safety.tool_hashes() == tools, "study changed during review")


def main(args):
    if len(args) != 2 or args[0] != "--study" or not args[1] or args[1].startswith("-"):
        print("Usage: python3 -B assurance/simulation/prefix.py --study STUDY")
        return 0 if args in (["-h"], ["--help"]) else 2
    try:
        review(Path(args[1]))
    except (ArithmeticError, LookupError, OSError, RecursionError, TypeError, ValueError,
            csv.Error, struct.error):
        print("FAIL invalid recovery study or prefix discrepancy", file=sys.stderr)
        return 1
    print(f"Identical OT12 prefix of {CHANGE} frames, {CHANGE*6} packets, {CHANGE*6*272} bytes.")
    print(f"Includes {CHANGE-ONSET} frames, {(CHANGE-ONSET)*6*272} bytes from fault onset. "
          f"First difference at frame {CHANGE}, lane 1.")
    print(f"Split edge (0,1) changes to (1,2) with lane 2 blocked. Paired edge stays (0,1). "
          f"All ten split endpoints hold for at least {WINDOW} consecutive frames through "
          f"frame {CHANGE+WINDOW-1}. Passive observation only.")
    for name, (attempts, held, limits, used) in zip(NAMES, OUTCOMES):
        print(f"{name} GROUND attempts={attempts} held_frames={held} limits_frames={limits} "
              f"rate_used_lane_frames={used}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
