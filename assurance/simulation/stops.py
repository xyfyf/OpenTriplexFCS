# SPDX-License-Identifier: GPL-3.0-or-later
"""Read-only review of the uncommitted NUMERIC attempts in two host SIL studies."""
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import struct
import sys

HERE = Path(__file__).resolve().parent
# Fixed project modules only. Neither a build nor a study supplies executable code.
sys.path[:0] = [str(HERE), str(HERE.parents[1])]
try:
    import recovery
    from simulation.reference import check as motion, dynamics
    from simulation.records import validate_case
finally:
    del sys.path[:2]

audit = recovery.audit
require = audit.require
REPORT_LIMIT = 1024 * 1024
DESCENT_CATALOG = "9a358ab88160f653018a560b22cf68c5e9a981b5b8d393ad243324a4503a0e62"


@dataclass(frozen=True)
class Stop:
    # Zero-based attempted frames. The failing 2.5 ms substep is one-based.
    block: int
    hold: int
    roll: int
    frame: int
    substep: int
    sign: int


DESCENT = {
    "imu-1003-strict": Stop(1003, 1003, 1106, 1246, 2, -1),
    "lag-windowed-s0-a50-t200": Stop(925, 932, 1049, 1207, 1, -1),
    "lag-windowed-s3-a50-t175": Stop(923, 928, 1044, 1196, 1, 1),
    "lag-windowed-s3-a50-t200": Stop(923, 928, 1047, 1200, 2, 1),
    "lag-windowed-s3-a50-t225": Stop(923, 928, 1050, 1204, 1, 1),
}
RECOVERY = {
    family+"-"+mode: Stop(start, start, 1022, 1160, 2, -1)
    for family, start in (("imu-onset", 917), ("restart-onset", 917), ("veto-before", 915))
    for mode in ("base", "rate")
}
PROFILES = {"descent": (29, 339, DESCENT), "recovery": (62, 290, RECOVERY)}


def report_type(study):
    validate_case(study, ())
    found = []
    for kind in PROFILES:
        try:
            (study / (kind+".csv")).lstat()
        except FileNotFoundError:
            continue
        found.append(kind)
    require(len(found) == 1, "one study required")
    return found[0]


def selection(kind, raw):
    if kind == "descent":
        quick, full = audit.catalog()
        require(len(audit.HEADER) == 70 and recovery.fingerprint(full) == DESCENT_CATALOG,
                "descent catalog or schema")
        vectors, rows = audit.report_rows(raw, quick, full)
    else:
        vectors, ordered = recovery.selection(raw)
        rows = {row["id"]: row for row in ordered}
    small, large, expected = PROFILES[kind]
    require(len(vectors) in (small, large), "unexpected study size")
    reviewed = []
    for v in vectors:
        row, goal = rows[v.name], v.case["expect"]
        numeric = goal["status"] == "NUMERIC"
        require(row["terminal"] == goal["status"] and row["attempts"] == str(goal["attempts"])
                and row["steps"] == str(goal["attempts"] - int(numeric)), "reported termination")
        if numeric:
            reviewed.append(v)
    names = tuple(expected)[:2] if len(vectors) == small else tuple(expected)
    require(tuple(v.name for v in reviewed) == names, "unexpected NUMERIC selection")
    return {v.name: v.source for v in vectors}, reviewed, rows


def trial(previous, command, mask, tau, pieces):
    """Advance the last committed sample with analytic effectors and Kutta 3.

    Stop at the first failing substep. Never continue a trajectory outside
    the model domain or substitute this trial for a committed sample.
    """
    body, actual = tuple(previous[:13]), tuple(previous[16:32])
    require(len(previous) == 36 and len(command) == 16 and all(map(math.isfinite, previous))
            and dynamics.in_domain(body) and body[2] < motion.GROUND
            and motion.bounded(actual) and motion.bounded(command), "bad trial input")
    start, dt = actual, .005 / pieces
    for j in range(pieces):
        mid = dynamics.effectors(actual, command, mask, (j+.5)*dt, thrust_tau_ms=tau)
        end = dynamics.effectors(actual, command, mask, (j+1)*dt, thrust_tau_ms=tau)
        body = dynamics.kutta(body, start, mid, end, dt)
        require(all(map(math.isfinite, (*body, *mid, *end))) and motion.bounded(mid)
                and motion.bounded(end) and body[2] < motion.GROUND
                and abs(math.hypot(*body[6:10])-1.) <= 1.e-10, "invalid trial state")
        if not dynamics.in_domain(body):
            # Isolate the roll rate. Every other body component must remain in range.
            require(abs(body[10]) > 4. and dynamics.in_domain(body[:10]+(0.,)+body[11:]),
                    "other body domain exit")
            return j+1, body[10]
        start = end
    raise audit.ReviewError("no domain exit")


def terminal(case, spec, previous, state, command):
    """Reconstruct the rejected interval and refine the predicted exit time."""
    k = spec.frame
    require(previous[:2] == [k, 1] and state[:2] == [k, 3] and previous[2:] == state[2:],
            "failed attempt changed state")
    events = [e for e in case["events"] if e["kind"] in ("station-loss", "station-cap")]
    require(len(events) == 1 and events[0]["kind"] == "station-loss"
            and events[0]["start"] <= k < events[0]["end"] and not case.get("latch_us")
            and events[0]["stations"] == (1 if spec.sign < 0 else 8), "unreviewed dynamics")
    bounds = []
    for pieces in (2, 16, 256):
        step, rate = trial(previous[3:], command, events[0]["stations"], case["thrust_tau_ms"], pieces)
        require(spec.sign * rate > 4. and (step-1)*2//pieces + 1 == spec.substep,
                "wrong sign or failing substep")
        bounds.append(((step-1)/pieces, step/pieces))
    require(max(lo for lo, _ in bounds) < min(hi for _, hi in bounds), "inconsistent refinement")
    return bounds[-1]


class Observe:
    """Count attempted and committed holds and alerts on the audited stream."""
    def __init__(self, vector, spec, recover):
        self.case, self.spec = vector.case, spec
        self.report = recovery.Observation(vector) if recover else None
        self.held = self.limited = self.committed_holds = self.committed_limits = 0
        self.bounds = None

    def __call__(self, item, previous, old):
        if self.report:
            self.report(item, previous, old)
        k, state, ends = item["frame"], item["plant"], item["end"]
        s = self.spec
        require(len(ends) == 10 and all(bool(e[8]) == (k >= s.block) for e in ends),
                "first exclusion")
        held, limited = k >= s.hold, k >= s.roll
        require(all((not e[2]) == held and e[9] == max(0, k-s.hold+1) for e in ends)
                and (not held or item["command"] == old), "uninterrupted ten-endpoint hold")
        require(bool(state[2]) == limited and bool(state[2] & 1) == limited
                and (abs(state[36]) > .40) == limited
                and (k != s.roll or state[2] == 1), "first roll alert")
        committed = state[1] != 3
        require(k <= s.frame and committed == (k < s.frame), "wrong stop frame")
        self.held += int(held)
        self.limited += int(limited)
        self.committed_holds += int(held and committed)
        self.committed_limits += int(limited and committed)
        if not committed:
            self.bounds = terminal(self.case, s, previous, state, item["command"])

    def finish(self, row, values):
        if self.report:
            self.report.finish(row, values)
        else:
            audit.check_fields(row, values)
        require(self.bounds is not None and values["attempts"] == self.spec.frame+1
                and values["steps"] == self.spec.frame and values["terminal"] == "NUMERIC"
                and values["held_frames"] == self.held == self.committed_holds+1
                and values["limits_frames"] == self.limited == self.committed_limits+1
                and values["crossing_s"] is values["down_mps"] is values["horizontal_mps"] is None,
                "invalid terminal counts or crossing")


def review(study):
    audit.register()
    kind = report_type(study)
    report = study / (kind+".csv")
    raw = audit.read_local(report, REPORT_LIMIT)
    inputs, selected, rows = selection(kind, raw)
    runs = study / "runs"
    audit.check_inputs(study / "cases", inputs)
    before = audit.check_runs(runs, inputs)
    tools = audit.safety.tool_hashes()
    results, paths, engines = {}, {}, set()
    for v in selected:
        observer = Observe(v, PROFILES[kind][2][v.name], kind == "recovery")
        folder = runs / v.name
        item, engine = audit.assess(folder, v, rows[v.name], tools, observer)
        with (folder / "trace.jsonl").open("rb") as stream:
            audit.host.motion(motion.verify(v.case, stream), v.case)
        engines.add(engine)
        paths[v.name] = item["command"], item["body"]
        results[v.name] = observer
    require(len(engines) == 1, "mixed engines")
    if kind == "recovery":
        require(len({path for name, path in paths.items() if not name.startswith("veto-")}) == 1
                and len({path for name, path in paths.items() if name.startswith("veto-")}) <= 1
                and len(set(paths.values())) == (1 if len(paths) == 2 else 2), "changed held trajectories")
    audit.check_inputs(study / "cases", inputs)
    require(before == audit.check_runs(runs, inputs) and report_type(study) == kind
            and raw == audit.read_local(report, REPORT_LIMIT) and tools == audit.safety.tool_hashes(),
            "changed review inputs")
    return kind, len(inputs), results


def main(args):
    if len(args) != 2 or args[0] != "--study" or not args[1] or args[1].startswith("-"):
        print("Usage: python3 -I -B -S assurance/simulation/stops.py --study STUDY")
        return 0 if args in (["-h"], ["--help"]) else 2
    try:
        kind, total, results = review(Path(args[1]))
    except (ArithmeticError, LookupError, OSError, RecursionError, TypeError, ValueError,
            csv.Error, struct.error):
        print("FAIL invalid study or stop discrepancy", file=sys.stderr)
        return 1
    print(f"Reviewed all {len(results)} NUMERIC traces in the {total}-case {kind} study.")
    print("Zero-based frames. First alert at |roll| > 0.40 rad. Finite |omega_x| > 4 rad/s.")
    print("Substeps are one-based predictions within the rejected 5 ms attempt.")
    for name, o in results.items():
        s = o.spec
        print(f"{name} first_block={s.block} first_hold={s.hold} first_alert={s.roll} "
              f"uncommitted={s.frame} failing_substep={s.substep}/2 "
              f"refined_substep={int(o.bounds[1]*256)}/256 "
              f"held_attempts={o.held} held_steps={o.committed_holds} "
              f"alert_attempts={o.limited} alert_steps={o.committed_limits}")
    print("No crossing recorded. The last committed sample is preserved.")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
