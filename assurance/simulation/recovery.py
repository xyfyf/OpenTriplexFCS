# SPDX-License-Identifier: GPL-3.0-or-later
"""Independent recovery checks over a trusted catalog and untrusted local results."""
import csv
from hashlib import sha256
import io
import json
from pathlib import Path
import struct
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    import descent as audit
    from descent import ReviewError, require
finally:
    sys.path.pop(0)

sys.path.insert(0, str(audit.ROOT / "simulation/descent"))
try:
    import recovery_cases as cases
finally:
    sys.path.pop(0)


# The first columns describe the disturbance rather than asserting a loss.
INPUTS = ("id family terminal fault station onset_frame end_exclusive cap_n evidence_policy "
          "rate_backup feedback_noise_n thrust_tau_ms latch_us climb_feedforward").split()
TIMES = ("first_hold first_limit first_wrong first_zero first_post_clear_zero first_ready "
         "first_rate_use first_refusal first_recovered").split()
TOTALS = ("max_hold_frames wrong_lane_frames post_clear_frames post_clear_zero_frames "
          "post_clear_active_lane_frames derated_steps rate_ready_lane_frames rate_used_lane_frames "
          "rate_used_frames rate_selected_frames rate_refusal_lane_frames rate_recovered_lane_frames").split()
HEADER = INPUTS + audit.HEADER[len(audit.INPUTS):] + TIMES + TOTALS + ["peak_rate_error_mps"]


class Observation:
    """Count use independently from native telemetry and physical requests."""
    def __init__(self, vector):
        c = vector.case
        faults = [e for e in c["events"] if "stations" in e]
        require(len(faults) <= 1, "multiple propulsion disturbances")
        self.fault = faults[0] if faults else {}
        self.mask = self.fault.get("stations", 0)
        self.station = {0: None, 1: 0, 8: 3}[self.mask]
        self.latch = c.get("latch_us", 0)
        self.rate = c["rate_backup"]
        self.inputs = dict(zip(INPUTS, (vector.name, vector.family, c["expect"]["status"],
                           self.fault.get("kind", "none"), self.station, self.fault.get("start"),
                           self.fault.get("end"), self.fault.get("thrust_n"), c["evidence_policy"],
                           int(self.rate), c.get("feedback_noise_n", 0), c["thrust_tau_ms"], self.latch,
                           int(c["climb_feedforward"])), strict=True))
        self.first = {}
        self.n = dict.fromkeys(TOTALS, 0)
        self.hold_start = None
        self.peak = None

    def __call__(self, record, previous, old):
        t = record["frame"]
        if record["plant"][2]:
            self.first.setdefault("first_limit", t)
        if any(end[3] == 3 for end in record["end"]):
            self.first.setdefault("first_hold", t)
            if self.hold_start is None:
                self.hold_start = t
            self.n["max_hold_frames"] = max(self.n["max_hold_frames"], t+1-self.hold_start)
        else:
            self.hold_start = None
        diagnoses = [d[2] if d else 0 for d in record["descent"]]
        for d in diagnoses:
            if d and d != self.mask:
                self.first.setdefault("first_wrong", t)
                self.n["wrong_lane_frames"] += 1
        if self.fault:
            j, f = self.station, self.fault
            request = record["command"][j]
            if request == 0:
                self.first.setdefault("first_zero", t)
            if t >= f["end"]:
                self.n["post_clear_frames"] += 1
                self.n["post_clear_active_lane_frames"] += sum(int(x == self.mask) for x in diagnoses)
                if request == 0:
                    self.first.setdefault("first_post_clear_zero", t)
                    self.n["post_clear_zero_frames"] += 1
            if f["kind"] == "station-cap" and f["start"] <= t < f["end"] and record["plant"][1] != 3:
                ceiling = f["thrust_n"]
                if request > ceiling or (self.latch and old[j] > ceiling):
                    self.n["derated_steps"] += 1
        require(self.rate == ("rate_backup" in record), "rate telemetry missing or extra")
        applied = 0
        for i, r in enumerate(record.get("rate_backup", [])):
            for j, label in ((3, "ready"), (5, "refusal"), (6, "recovered")):
                if r[j]:
                    self.first.setdefault("first_"+label, t)
                    self.n["rate_"+label+"_lane_frames"] += 1
            expected = r[2] >= 3 and diagnoses[i] > 0 and record["height_source"][i] == 2
            require(r[4] == expected, "unjustified rate substitution")
            if expected:
                self.first.setdefault("first_rate_use", t)
                applied |= 1 << i
                self.n["rate_used_lane_frames"] += 1
                error = abs(r[8]-previous[8])
                self.peak = error if self.peak is None else max(self.peak, error)
        if applied:
            self.n["rate_used_frames"] += 1
            self.n["rate_selected_frames"] += int(any(applied & (1 << e[3]) for e in record["end"][:6]))

    def finish(self, row, values):
        for key in audit.INPUTS:
            del values[key]
        values.update(self.inputs)
        values.update({key: self.first.get(key) for key in TIMES})
        values.update(self.n, peak_rate_error_mps=self.peak)
        audit.check_fields(row, values, HEADER)
        require(values["peak_request_step_n"] <= 800.+1.e-9 and
                values["switch_over_800_n_station_frames"] == 0, "endpoint step discontinuity")
        if values["terminal"] != "GROUND":
            require(values["crossing_s"] is None and values["down_mps"] is None and
                    values["horizontal_mps"] is None, "fabricated crossing")


def fingerprint(vectors):
    digest = sha256()
    for v in vectors:
        digest.update(json.dumps([v.family, v.quick, v.expected], sort_keys=True).encode("ascii"))
        digest.update(v.source)
    return digest.hexdigest()


def selection(raw):
    vectors = cases.select(full=True)
    require(fingerprint(vectors) == CATALOG, "recovery catalog changed")
    reader = csv.reader(io.StringIO(raw.decode("ascii"), newline=""), strict=True)
    require(next(reader, None) == HEADER and len(HEADER) == 94, "recovery report header")
    rows = []
    for row in reader:
        require(len(rows) < len(vectors) and len(row) == len(HEADER), "recovery report shape")
        rows.append(dict(zip(HEADER, row, strict=True)))
    if len(rows) != len(vectors):
        vectors = [v for v in vectors if v.quick]
    require([r["id"] for r in rows] == [v.name for v in vectors], "quick or full recovery study required")
    return vectors, rows


def review(study):
    audit.register()
    report = study / "recovery.csv"
    data = audit.read_local(report, 1024*1024)
    vectors, rows = selection(data)
    inputs = {v.name: v.source for v in vectors}
    records = study / "runs"
    audit.check_inputs(study / "cases", inputs)
    before = audit.check_runs(records, inputs)
    tools = audit.safety.tool_hashes()
    engines = set()
    results = {}
    for j, (v, row) in enumerate(zip(vectors, rows, strict=True), 1):
        try:
            item, binary = audit.assess(records/v.name, v, row, tools, Observation(v))
            engines.add(binary)
            results[v.name] = item
        except ReviewError as error:
            raise ReviewError(f"case {j} {error}") from None
        except (OSError, ArithmeticError, LookupError, RecursionError, ValueError, TypeError,
                csv.Error, struct.error):
            raise ReviewError(f"case {j} invalid trace or summary") from None
    require(len(engines) == 1, "mixed engines")
    contrast(results)
    audit.check_inputs(study / "cases", inputs)
    require(before == audit.check_runs(records, inputs) and data == audit.read_local(report, 1024*1024)
            and audit.safety.tool_hashes() == tools, "recovery review inputs changed")
    return results


def event_window(a, b, field):
    """Split first occurrences into shared steps, later steps and rejected attempts."""
    span = min(a["steps"], b["steps"])
    require(span > 0, "empty shared observation")
    def phase(row):
        k = row[field]
        require(row["attempts"] == row["steps"] + int(row["terminal"] == "NUMERIC"),
                "nonterminal rejected attempt")
        if k is None:
            return "never"
        require(type(k) is int and 0 <= k < row["attempts"], "invalid first event")
        if k >= row["steps"]:
            return "rejected"
        return "shared" if k < span else "later"

    return phase(a), phase(b)


def pairs(results):
    """Compare only matched perturbations, including both directions of change."""
    vectors = cases.select(full=len(results) == 290)
    require({v.name for v in vectors} == results.keys() and len(results) == len(vectors),
            "incomplete paired comparison")
    modes = ("tail", "rate", "both", "comp", "combined")
    totals = {m: dict(n=0, different_stop=0, crossings=0, shortest=None, longest=None,
                      hold=[0]*4, limit=[0]*4, later_hold=[0, 0], later_limit=[0, 0],
                      rejected_hold=[0, 0], rejected_limit=[0, 0], down_range=None) for m in modes}
    base = {}
    for v in vectors:
        group, mode = v.name.rsplit("-", 1)
        source = json.loads(v.source)
        # Discard regression labels only. The commanded horizon and every
        # physical input, including time constants and event masks, must match.
        require(source.pop("id") == v.name and
                (source.pop("evidence_policy"), source.pop("rate_backup")) == cases.MODES[mode],
                "policy label mismatch")
        expected = source.pop("expect")
        row = results[v.name]["values"]
        require(row["id"] == v.name and row["terminal"] == expected["status"]
                and row["attempts"] == expected["attempts"], "paired outcome mismatch")
        if mode == "base":
            base[group] = (source, row)
            continue
        require(group in base and base[group][0] == source, "paired stimuli differ")
        other = base[group][1]
        span = min(other["steps"], row["steps"])
        t = totals[mode]
        t["n"] += 1
        t["shortest"] = min(t["shortest"] or span, span)
        t["longest"] = max(t["longest"] or span, span)
        t["different_stop"] += int(other["terminal"] != row["terminal"])
        for field in ("hold", "limit"):
            phases = event_window(other, row, "first_"+field)
            # Bin order is baseline only, candidate only, both and neither.
            both = tuple(p == "shared" for p in phases)
            t[field][((True, False), (False, True), (True, True), (False, False)).index(both)] += 1
            for i, phase in enumerate(phases):
                if phase in ("later", "rejected"):
                    t[phase+"_"+field][i] += 1
        if other["terminal"] == row["terminal"] == "GROUND":
            t["crossings"] += 1
            change = row["down_mps"] - other["down_mps"]
            lo, hi = t["down_range"] or (change, change)
            t["down_range"] = min(lo, change), max(hi, change)

    counts = (74, 26, 12, 74, 12) if len(results) == 290 else (13, 9, 5, 13, 5)
    require(tuple(totals[m]["n"] for m in modes) == counts and
            sum(counts) + len(base) == len(results), "paired coverage changed")
    return totals


def describe(totals):
    print("Shared committed steps. Order: base only / candidate only / both / neither.")
    print("Later or rejected first events: base / candidate. Crossing delta: candidate minus base.")
    for mode, row in totals.items():
        def counts(field):
            return "/".join(map(str, row[field]))
        bounds = row["down_range"]
        speeds = "none" if bounds is None else f"{bounds[0]:+.4f} to {bounds[1]:+.4f} m/s"
        print(f"{mode} n={row['n']} steps={row['shortest']}..{row['longest']}",
              f"hold={counts('hold')} limit={counts('limit')}",
              f"later_hold={counts('later_hold')} later_limit={counts('later_limit')}",
              f"rejected_hold={counts('rejected_hold')} rejected_limit={counts('rejected_limit')}",
              f"distinct_terminal={row['different_stop']} crossings={row['crossings']} down={speeds}")


def main(args):
    if len(args) != 2 or args[0] != "--study" or not args[1] or args[1].startswith("-"):
        print("Usage: python3 -B assurance/simulation/recovery.py --study STUDY")
        return 0 if args in (["--help"], ["-h"]) else 2
    try:
        results = review(Path(args[1]))
        totals = pairs(results)
        attempts = sum(v["values"]["attempts"] for v in results.values())
        steps = sum(v["values"]["steps"] for v in results.values())
        print(f"Reviewed {len(results)} cases, {attempts} attempts, {steps} completed steps.")
        print(f"Recomputed {len(HEADER)} fields per case. Hazards and gates remain OPEN.")
        describe(totals)
        return 0
    except ReviewError as exc:
        print("FAIL", exc, file=sys.stderr)
    except (OSError, ArithmeticError, LookupError, RecursionError, ValueError, TypeError, csv.Error, struct.error):
        print("FAIL invalid recovery study or project evidence", file=sys.stderr)
    return 1


CATALOG = "80220195d325c96c88ff5008a694f609c5928f2d2fc4afc9fb34aa069e2bdbba"


def contrast(results):
    """Verify gains and counterexamples together. The default selection covers every contrast."""
    rows = {name: item["values"] for name, item in results.items()}

    def times(name):
        return tuple(rows[name][f"lane{i}_confirm_frame"] for i in range(3))

    def same(a, b):
        return all(results[a][key] == results[b][key] for key in ("body", "command"))

    def no_hold(name):
        return rows[name]["held_frames"] == rows[name]["limits_frames"] == 0

    require(len(rows) in (62, 290) and
            sum(r["attempts"] for r in rows.values()) == (119083 if len(rows) == 62 else 679565) and
            sum(r["steps"] for r in rows.values()) == (119081 if len(rows) == 62 else 679559),
            "incomplete recovery coverage")
    empty = (None,)*3
    require(times("one-slow-base") == (513,)*3 and rows["one-slow-base"]["end_exclusive"] == 508 and
            rows["one-slow-base"]["post_clear_zero_frames"] == 247 and times("one-slow-tail") == empty and
            times("one-slow-comp") == empty, "F01 one-interval loss")
    cross, joint = rows["cross-restart-base"], rows["joint-restart-base"]
    require(cross["first_wrong"] == 558 and cross["first_hold"] == 559 and
            cross["max_hold_frames"] == 179 and times("joint-restart-base") == (923, None, None) and
            joint["first_hold"] == 924 and joint["max_hold_frames"] == 1320 and
            joint["horizontal_mps"] > 26. and joint["down_mps"] > 12.7 and
            all(no_hold(g+"-"+mode) and times(g+"-"+mode) == empty
                for g in ("cross-restart", "joint-restart") for mode in ("tail", "comp")),
            "F01/F04 restart after a short loss")
    cap = rows["cap-release-base"]
    require(cap["end_exclusive"] == cap["first_post_clear_zero"] == 527 and
            cap["post_clear_zero_frames"] == cap["post_clear_frames"] == 133 and
            cap["derated_steps"] == 6 and rows["cap-release-tail"]["derated_steps"] == 20 and
            rows["cap-release-tail"]["post_clear_zero_frames"] == 0 and
            rows["cap-asymmetric-base"]["wrong_lane_frames"] == 211 and
            rows["cap-asymmetric-tail"]["held_frames"] == 7 and
            times("cap-asymmetric-comp") == (513, 519, None) and
            rows["cap-asymmetric-comp"]["max_hold_frames"] == 253 and
            rows["cap-asymmetric-comp"]["horizontal_mps"] > 4.5, "F01/F02 derating and loss ambiguity")
    require(times("anchor-94-tail") == (923,)*3 and times("anchor-95-tail") == (967, 970, None) and
            rows["anchor-95-tail"]["down_mps"] > 8.6 and times("anchor-95-comp") == (925,)*3 and
            no_hold("anchor-95-comp") and times("late-detection-comp") == (507,)*3 and
            rows["late-detection-base"]["held_frames"] == 43 and no_hold("late-detection-comp"),
            "F01/F03 coast age and changing collective")
    base, backup = rows["common-base"], rows["common-rate"]
    require(base["first_hold"] == 2390 and base["limits_frames"] == 772 and
            base["max_hold_frames"] == 690 and base["peak_abs_yaw_rad"] > 1.91 and
            no_hold("common-rate") and backup["first_ready"] == 919 and backup["first_rate_use"] == 923 and
            backup["rate_used_frames"] == backup["rate_selected_frames"] == 632 and
            backup["rate_used_lane_frames"] == 1896 and backup["rate_ready_lane_frames"] == 1908 and
            0.003 < backup["peak_rate_error_mps"] < .0033 and backup["allocation_limited_frames"] == 391,
            "F02/F03 simultaneous rate step and allocation limits")
    require(times("delay-4-both") == empty and rows["delay-4-both"]["rate_ready_lane_frames"] == 1482 and
            rows["delay-4-both"]["rate_used_frames"] == 0 and rows["delay-4-both"]["down_mps"] > 2.38 and
            times("delay-4-combined") == (924,)*3 and no_hold("delay-4-combined") and
            rows["delay-4-comp"]["held_frames"] == 688 and times("delay-pulse-combined") == empty and
            rows["delay-pulse-combined"]["first_refusal"] == 2521, "F01/F03 readiness and missed loss")
    split = rows["split-sources-rate"]
    require(split["first_hold"] == 936 and split["max_hold_frames"] == 357 and
            split["rate_used_frames"] == 221 and split["rate_selected_frames"] == 13 and
            no_hold("paired-sources-rate") and same("split-sources-base", "split-sources-rate") and
            same("triple-base", "triple-rate") and rows["triple-rate"]["first_refusal"] == 918 and
            rows["tracker-gap-rate"]["first_refusal"] == 1000 and rows["tracker-gap-rate"]["held_frames"] == 662
            and same("recover-rates-base", "recover-rates-rate") and
            rows["recover-rates-rate"]["first_ready"] is None, "F03/F04 common source and ballot limits")
    require(same("imu-onset-base", "imu-onset-rate") and rows["imu-onset-rate"]["steps"] == 1160 and
            rows["imu-onset-rate"]["terminal"] == "NUMERIC", "F03/F05 missing inertial sample")
    if len(rows) == 290:
        for noise in (0, 50):
            prefix = f"mission-{noise}-"
            require(all(rows[prefix+mode]["first_ready"] is None and
                        same(prefix+"base", prefix+mode) for mode in ("both", "combined")),
                    "uncommanded nominal intervention")
            for site in (0, 3):
                for tau in (45, 60, 75, 100, 125, 150, 175, 200, 225, 250):
                    prefix = f"lag-{site}-{noise}-{tau}-"
                    require(times(prefix+"base") == (923,)*3 and
                            all(same(prefix+"base", prefix+m) for m in ("tail", "comp")),
                            "matched permanent loss response")
        require(no_hold("high-mirror-rate") and rows["high-mirror-rate"]["down_mps"] > 2.5 and
                rows["high-mirror-base"]["down_mps"] < 2.1 and
                rows["high-slow-rate"]["down_mps"] > 8.9 and same("gradual-base", "gradual-rate"),
                "F02/F03 higher crossing rate and slow drift")


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
