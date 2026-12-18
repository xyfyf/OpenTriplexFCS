# SPDX-License-Identifier: GPL-3.0-or-later
"""Compare two local distributed SIL runs without executing either engine."""
from hashlib import sha256
import json
import math
from pathlib import Path
import re
import sys


# Import only the trusted checkout's pure Python layout, format and ballot
# checks. Never add an input directory to the search path.
SIM = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(SIM / "distributed"), str(SIM)]
try:
    from audit import audit
    from profile13 import FIELDS, REAL, load, unique
    from records import LIMITS, validate_case, validate_run
finally:
    del sys.path[:2]


TOOLS = {"profile13.py", "execute.py", "ballot.py", "descent_check.py", "rate_check.py", "audit.py", "run.py",
         "reference/check.py", "reference/dynamics.py", "simulation/records.py"}
RECEIPT = {"schema", "id", "layer", "passed", "observed", "engine_sha256", "tools_sha256",
           "summary_sha256", "scenario_sha256", "trace_sha256", "motion_reference"}
TERMINALS = ("GROUND", "HORIZON", "NUMERIC")
GROUP_WIDTHS = {"position_m": 3, "velocity_mps": 3, "quaternion": 4, "omega_radps": 3,
                "specific_force_mps2": 3, "thrust_N": 6, "tilt_rad": 6,
                "surface_rad": 4, "pressure_Pa": 1, "rpy_rad": 3}
ABSOLUTE = {
    "peak_force_residual_n": 1e-8, "peak_moment_residual_nm": 1e-8,
    "height_error_m": 1e-10, "height_m": 1e-10, "peak_down_error_m": 1e-10, "raw_error_m": 1e-10,
    "down_mps": 1e-11, "roll_rad": 1e-12, "pitch_rad": 1e-12, "tilt_rad": 1e-12,
}
EXACT = tuple(i for i, name in enumerate(FIELDS) if name not in ABSOLUTE)
FLOATS = tuple((FIELDS.index(k), k, tolerance) for k, tolerance in ABSOLUTE.items())
HEADER = (",".join(FIELDS) + "\n").encode("ascii")
SHA = re.compile("[0-9a-f]{64}")

# These trace-only fields never change the legacy 104-column summary.
DIAGNOSTICS = {
    "descent": (("candidate_mask", "count", "active_mask", "accel_valid"),
                (("accel_mps2", 1e-11), ("abs_accel_residual_mps2", 1e-11),
                 ("predicted_roll_rate_change_radps", 1e-12),
                 ("observed_roll_rate_change_radps", 1e-12), ("reference_mps", 1e-11))),
    "coast": (("valid", "age", "used"), (("coast_down_m", 1e-10), ("coast_velocity_mps", 1e-11))),
    "rate_backup": (("anchored", "clean", "age", "ready", "used", "refusal", "recovered"),
                    (("integrated_mps", 1e-11), ("backup_mps", 1e-11))),
}
COMMAND = ((("command_thrust_n", 1e-8),)*6 + (("command_tilt_rad", 1e-12),)*6
           + (("command_surface_rad", 1e-12),)*4)
YAW = ("yaw_rad", 1e-12)
COAST_CONTROL = ("coast_control_down_m", 1e-10)


class Rejected(ValueError):
    """Only fixed diagnostics and numeric ordinals may be displayed."""


def check(condition, message):
    if not condition:
        raise Rejected(message)


def selection(root):
    # Check the original directory before enumeration. No path is obtained
    # from a receipt, scenario, trace, or other file in the supplied trees.
    validate_run(root, ())
    names = tuple(sorted(p.name for p in root.iterdir()))
    check(names, "empty selection")
    return names, validate_run(root, names)


def bounded(folder, filename):
    limit = LIMITS[filename]
    with (folder / filename).open("rb") as stream:
        raw = stream.read(limit + 1)
    check(0 < len(raw) <= limit, "invalid input size")
    return raw


def motion(reference, case):
    """Validate the claimed comparison scope, without performing integration."""
    expected = case["expect"]
    attempts = expected["attempts"]
    completed = attempts - int(expected["status"] == "NUMERIC")
    keys = {"schema", "id", "attempts", "compared", "status", "window_steps", "windows",
            "peaks", "max_abs_at_window_step"}
    check(type(reference) is dict and set(reference) == keys
          and reference["schema"] == "opentriplex-motion-reference-1"
          and reference["id"] == case["id"] and reference["status"] == expected["status"]
          and all(type(reference[key]) is int and reference[key] == n for key, n in (
              ("attempts", attempts), ("compared", completed), ("window_steps", 100),
              ("windows", (completed + 99) // 100))), "motion coverage mismatch")
    peaks, ages = reference["peaks"], reference["max_abs_at_window_step"]
    check(type(peaks) is dict and set(peaks) == {"single", "window"} and type(ages) is dict and
          set(ages) == {str(n) for n in (1, 10, 50, 100) if n <= completed}, "incomplete motion report")
    for groups in peaks.values():
        check(type(groups) is dict and groups.keys() == GROUP_WIDTHS.keys(), "invalid peak groups")
        for name, peak in groups.items():
            check(type(peak) is dict and set(peak) == {"max_abs", "frame", "component"},
                  "invalid motion peak")
            value, k, i = peak["max_abs"], peak["frame"], peak["component"]
            check(type(value) in (float, int) and 0 <= value and math.isfinite(value),
                  "invalid motion peak value")
            if value == 0:
                check(k is None and i is None, "unexpected motion peak position")
            else:
                check(type(k) is int and type(i) is int and 0 <= k < completed
                      and 0 <= i < GROUP_WIDTHS[name], "invalid motion peak position")
    for sample in ages.values():
        check(type(sample) is dict and set(sample) == {"position_m", "omega_radps", "thrust_N"}
              and all(type(value) in (float, int) and 0 <= value <= peaks["window"][key]["max_abs"]
                      for key, value in sample.items()), "invalid motion window sample")


def metadata(folder, name):
    validate_case(folder)
    source = bounded(folder, "scenario.json")
    case = load(source)
    receipt = json.loads(bounded(folder, "receipt.json").decode("utf-8"), object_pairs_hook=unique)
    # Also reject NaN and infinities in fields not used for the comparison.
    json.dumps(receipt, allow_nan=False)
    check(type(receipt) is dict and set(receipt) == RECEIPT and
          receipt["schema"] == "opentriplex-distributed-receipt-1" and
          receipt["layer"] == "host-process-sil" and receipt["passed"] is True and
          receipt["id"] == case["id"] == name and
          receipt["scenario_sha256"] == sha256(source).hexdigest(), "invalid case receipt")
    tools = receipt["tools_sha256"]
    check(type(tools) is dict and set(tools) == TOOLS and
          all(type(value) is str and SHA.fullmatch(value)
              for value in (*tools.values(), receipt["engine_sha256"],
                            receipt["summary_sha256"], receipt["trace_sha256"])), "invalid digest")
    motion(receipt["motion_reference"], case)
    return source, case, receipt


class Mirror:
    """Hash the canonical CSV generated by the trusted audit without storing it."""
    def __init__(self):
        self.digest = sha256()

    def write(self, text):
        self.digest.update(text.encode("ascii"))
        return len(text)


def trace_lines(stream, attempts, expected):
    digest = sha256()
    for _ in range(attempts):
        line = stream.readline(32769)
        check(0 < len(line) <= 32768, "invalid trace length")
        digest.update(line)
        yield line
    check(not stream.read(1), "extra trace data")
    check(digest.hexdigest() == expected, "trace digest mismatch")


def audit_trace(folder, case, receipt):
    mirror = Mirror()
    with (folder / "trace.jsonl").open("rb") as stream:
        lines = trace_lines(stream, case["expect"]["attempts"], receipt["trace_sha256"])
        observed = audit(case, lines, mirror)
    check(mirror.digest.hexdigest() == receipt["summary_sha256"], "trace disagrees with summary")
    check(json.dumps(observed, sort_keys=True, allow_nan=False) ==
          json.dumps(receipt["observed"], sort_keys=True, allow_nan=False), "audit findings mismatch")


def rows(stream, attempts, expected):
    raw = stream.readline(4097)
    check(raw == HEADER, "summary header mismatch")
    digest = sha256(raw)
    for k in range(attempts):
        line = stream.readline(4097)
        check(line.endswith(b"\n") and len(line) <= 4096, "invalid summary line")
        digest.update(line)
        row = line[:-1].split(b",")
        check(len(row) == len(FIELDS) and row[0] == str(k).encode("ascii"), "summary order or width")
        yield row
    check(not stream.read(1) and digest.hexdigest() == expected, "summary length or digest mismatch")


def compare_row(left, right, maxima, frame):
    for i in EXACT:
        if left[i] != right[i]:
            raise Rejected(f"frame {frame} discrete mismatch {FIELDS[i]}")
    for i, name, limit in FLOATS:
        difference = abs(float(left[i]) - float(right[i]))
        if not math.isfinite(difference) or difference > limit:
            raise Rejected(f"frame {frame} absolute limit exceeded {name}")
        maxima[name] = max(maxima[name], difference)


class DescentComparison:
    """Compare same-frame, same-lane and same-effector values before pooling peaks."""
    def __init__(self):
        self.cases = self.frames = self.lane_samples = self.coast_frames = 0
        self.coast_control_frames = self.coast_control_samples = 0
        self.rate_frames = self.rate_uses = 0
        self.max_abs = {}

    def real(self, left, right, spec, where):
        name, limit = spec
        if not all(type(x) in (float, int) and -1e20 < x < 1e20 for x in (left, right)):
            raise Rejected(f"{where} invalid numeric field {name}")
        difference = abs(left - right)
        if difference > limit:
            raise Rejected(f"{where} absolute limit exceeded {name}")
        self.max_abs[name] = max(self.max_abs.get(name, 0.), difference)

    def frame(self, left, right, k, coast, coast_control=False, rate_backup=False):
        check(not coast_control or coast, f"frame {k} invalid coast control mode")
        check(not rate_backup or coast_control, f"frame {k} invalid rate backup mode")
        for record in (left, right):
            check(type(record) is dict and type(record.get("frame")) is int and record["frame"] == k
                  and ("coast" in record) == coast and ("coast_control" in record) == coast_control,
                  f"frame {k} trace order or coast mode")
            check(("rate_backup" in record) == rate_backup, f"frame {k} rate backup mode")
            for key, width in (("command", 16), ("plant", 39), ("descent", 3),
                               ("coast", 3), ("rate_backup", 3)):
                if key in ("coast", "rate_backup") and key not in record:
                    continue
                check(type(record.get(key)) is list and len(record[key]) == width,
                      f"frame {k} invalid vector {key}")
        for group, (exact, reals) in DIAGNOSTICS.items():
            if group not in left:
                continue
            for lane, (a, b) in enumerate(zip(left[group], right[group], strict=True)):
                where = f"frame {k} lane {lane} {group}"
                if group == "descent" and (a is None or b is None):
                    check(a is b, f"{where} publication mismatch")
                    continue
                check(type(a) is list and type(b) is list and len(a) == len(b) == len(exact)+len(reals),
                      f"{where} invalid evidence length")
                for j, field in enumerate(exact):
                    check(type(a[j]) is int and type(b[j]) is int and a[j] == b[j],
                          f"{where} discrete mismatch {field}")
                for j, spec in enumerate(reals, len(exact)):
                    self.real(a[j], b[j], spec, where)
                self.lane_samples += int(group == "descent")
                if group == "rate_backup":
                    self.rate_uses += a[4]
        if coast_control:
            first, second = left["coast_control"], right["coast_control"]
            check(type(first) is list and type(second) is list and len(first) == len(second) == 3,
                  f"frame {k} invalid coast control vector")
            for lane, (a, b) in enumerate(zip(first, second, strict=True)):
                where = f"frame {k} lane {lane} coast_control"
                if a is None or b is None:
                    check(a is b, f"{where} usage mismatch")
                else:
                    self.real(a, b, COAST_CONTROL, where)
                    self.coast_control_samples += 1
            self.coast_control_frames += 1
        for j, spec in enumerate(COMMAND):
            self.real(left["command"][j], right["command"][j], spec, f"frame {k} command {j}")
        self.real(left["plant"][38], right["plant"][38], YAW, f"frame {k} plant")
        self.frames += 1
        self.coast_frames += int(coast)
        self.rate_frames += int(rate_backup)

    def pair(self, first, second, case, x, y):
        # Recheck both digests on this bounded second pass, including the
        # final line and EOF. Neither parsed records nor CSV rows are cached.
        attempts = case["expect"]["attempts"]
        with (first / "trace.jsonl").open("rb") as f, (second / "trace.jsonl").open("rb") as g:
            one = trace_lines(f, attempts, x["trace_sha256"])
            two = trace_lines(g, attempts, y["trace_sha256"])
            for k, (a, b) in enumerate(zip(one, two, strict=True)):
                self.frame(json.loads(a, object_pairs_hook=unique), json.loads(b, object_pairs_hook=unique),
                           k, "coast_ms" in case, case.get("coast_control", False),
                           case.get("rate_backup", False))
        self.cases += 1

    def report(self):
        result = dict(cases=self.cases, frames=self.frames, lane_samples=self.lane_samples,
                      coast_frames=self.coast_frames, max_abs=self.max_abs)
        if self.coast_control_frames:
            result.update(coast_control_frames=self.coast_control_frames,
                          coast_control_samples=self.coast_control_samples)
        if self.rate_frames:
            result.update(rate_backup_frames=self.rate_frames, rate_backup_uses=self.rate_uses)
        return result


def compare(left, right):
    check(len(set(FIELDS)) == len(FIELDS) == 104 and REAL == set(ABSOLUTE)
          and len(EXACT) == 94, "unsupported summary schema")
    a, b = selection(left), selection(right)
    check(not left.samefile(right) and a[0] == b[0], "select two distinct runs with matching case sets")
    maxima = dict.fromkeys(ABSOLUTE, 0.)
    terminals = dict.fromkeys(TERMINALS, 0)
    descent = DescentComparison()
    total = 0
    engines = tools = None
    for index, name in enumerate(a[0], 1):
        try:
            first, second = left / name, right / name
            raw, case, x = metadata(first, name)
            other, _, y = metadata(second, name)
            check(raw == other, "scenario bytes differ")
            if index == 1:
                tools = x["tools_sha256"]
                engines = (x["engine_sha256"], y["engine_sha256"])
            check(tools == x["tools_sha256"] == y["tools_sha256"], "mixed tool digests")
            check(engines == (x["engine_sha256"], y["engine_sha256"]), "mixed engines in one run")
            audit_trace(first, case, x)
            audit_trace(second, case, y)
            if "descent" in case:
                descent.pair(first, second, case, x, y)
            attempts = case["expect"]["attempts"]
            with (first / "summary.csv").open("rb") as f, (second / "summary.csv").open("rb") as g:
                one = rows(f, attempts, x["summary_sha256"])
                two = rows(g, attempts, y["summary_sha256"])
                for k, (p, q) in enumerate(zip(one, two, strict=True)):
                    compare_row(p, q, maxima, k)
            total += attempts
            terminals[case["expect"]["status"]] += 1
        except Rejected as error:
            raise Rejected(f"case {index} {error}") from None
        except (ArithmeticError, LookupError, OSError, RecursionError, TypeError, ValueError):
            raise Rejected(f"case {index} invalid record or audit discrepancy") from None
    check(selection(left) == a and selection(right) == b, "record set changed")
    result = dict(cases=len(a[0]), frames=total, terminals=terminals, exact_columns=len(EXACT),
                  same_engine=engines[0] == engines[1], max_abs=maxima)
    if descent.cases:
        result["descent"] = descent.report()
    return result


def main(args):
    if len(args) != 2 or any(p.startswith("-") for p in args):
        print("Usage: python -B simulation/comparison/compare.py LEFT_ROOT RIGHT_ROOT")
        return 0 if args in (["-h"], ["--help"]) else 2
    try:
        result = compare(Path(args[0]), Path(args[1]))
        print(json.dumps(result, sort_keys=True, allow_nan=False))
        return 0
    except Rejected as error:
        print("Comparison rejected.", error, file=sys.stderr)
    except (ArithmeticError, LookupError, OSError, RecursionError, TypeError, ValueError):
        print("Comparison rejected. Check the selected local record trees.", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
