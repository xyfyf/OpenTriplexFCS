# SPDX-License-Identifier: GPL-3.0-or-later
"""Read-only safety contrasts for the default synthetic descent experiments."""
import base64
import csv
from hashlib import sha256
import io
import json
import math
from pathlib import Path
import struct
import sys


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
# Only trusted project modules. The study supplies data, never import paths.
sys.path[:0] = [str(ROOT), str(ROOT / "simulation")]
try:
    from assurance.simulation import distributed as safety
    from simulation.comparison import compare as host
    from simulation.descent import conditions
    from simulation.reference.check import GROUPS
    from simulation.study_files import check_inputs, check_runs, read_local
finally:
    del sys.path[:2]


# Ordered family, canonical scenario bytes and discrete regression targets
# of each reviewed row. Changes require a fresh review of the contrasts below.
CATALOG = "3b8868849430f8f1facad6e2562bbd94fa890393255ebd6b6bd0c75f59d553ae"
LINKS = {
    "F01": ("SYS-01 SYS-02 SW-25", "A02 A03 A10"),
    "F02": ("SW-15 SW-17 SYS-08", "A02 A06 A10"),
    "F03": ("SW-12 SW-18 SW-19 SYS-03", "A04 A05 A07"),
    "F04": ("SW-05 SW-09 SW-27 SYS-05", "A04 A06 A07"),
    "F05": ("HW-10 SYS-03", "A02 A04 A08 A11"),
}
LANES = range(3)
STATIONS = range(6)
AXES = ("force", "roll", "pitch", "yaw")
ANGLES = ("roll", "pitch", "yaw")
LIMITS = ANGLES + ("alpha", "down_speed")
INPUTS = ("id family terminal onset_frame stations descent evidence_policy confirm_frames "
          "feedback_noise_n thrust_tau_ms climb_feedforward latch_us").split()
PEAKS = ["peak_force_residual_n"] + [f"peak_{name}_residual_nm" for name in ANGLES]
HEADER = (INPUTS + "attempts steps crossing_s down_mps horizontal_mps".split()
          + [f"peak_abs_{name}_rad" for name in ANGLES] + ["limits_frames"]
          + [f"{name}_limit_frames" for name in LIMITS]
          + ["held_frames", "off_vector_frames", "allocation_limited_frames"]
          + PEAKS + [f"{name}_residual_frames" for name in AXES]
          + [f"lane{i}_{name}" for i in LANES for name in
             ("confirm_frame", "station_mask", "target_down_mps", "coast_frame")]
          + [f"lane{i}_{name}" for i in LANES for name in ("confirmations", "wrong_station_frames")]
          + ("healthy_mask source_switch_frames source_switches peak_lane_healthy_step_n "
             "peak_request_healthy_step_n peak_request_step_n peak_actual_healthy_step_n "
             "switch_over_800_n_station_frames clipped_station_frames").split()
          + [f"station{j}_clipped_frames" for j in STATIONS])


class ReviewError(ValueError):
    """Only fixed messages, trusted names and numeric indices reach the console."""


def require(ok, message):
    if not ok:
        raise ReviewError(message)


def register():
    def index(relative, key, count, field="status", state="OPEN"):
        with (ROOT / relative).open(encoding="utf-8-sig", newline="") as f:
            rows = list(csv.DictReader(f, strict=True))
        mapping = {r[key]: r for r in rows}
        require(len(rows) == len(mapping) == count and all(r[field] == state for r in rows),
                "register scope or disposition changed")
        return mapping

    parents = index("runtime/trace.csv", "id", 53)
    hazards = index("assurance/simulation/allocation.csv", "hazard", 7)
    gates = index("assurance/gates.csv", "id", 12)
    plans = index("assurance/hil_cases.csv", "id", 13, "execution", "NOT_RUN")
    for hazard, (refs, reviews) in LINKS.items():
        row = hazards[hazard]
        require(set(refs.split()) <= set(row["parents"].split()) <= parents.keys()
                and set(reviews.split()) == set(row["gates"].split()) <= gates.keys()
                and set(row["plans"].split()) <= plans.keys()
                and all(hazard in gates[g]["hazards"].split() for g in reviews.split())
                and all(hazard in plans[h]["hazards"].split() for h in row["plans"].split()),
                f"{hazard} traceability changed")


def catalog():
    all_cases = conditions.select(full=True)
    selected = [v for v in all_cases if v.quick]
    digest = sha256()
    for v in selected:
        digest.update(v.family.encode("ascii") + b"\0")
        digest.update(v.source)
        digest.update(json.dumps(v.expected, sort_keys=True).encode("ascii"))
    require(len(selected) == 29 and digest.hexdigest() == CATALOG, "reviewed catalog changed")
    return selected, all_cases


def report_rows(data, selected, all_cases):
    reader = csv.reader(io.StringIO(data.decode("ascii"), newline=""), strict=True)
    require(next(reader, None) == HEADER, "descent report header")
    rows = []
    for row in reader:
        require(len(row) == len(HEADER) and len(rows) < len(all_cases), "descent report shape")
        rows.append(row)
    vectors = selected if len(rows) == len(selected) else all_cases
    require([row[0] for row in rows] == [v.name for v in vectors], "reviewed or full study required")
    return vectors, {row[0]: dict(zip(HEADER, row)) for row in rows}


def check_fields(row, values, header=HEADER):
    """Integers and absent values are exact. Check every reported real separately."""
    require(row.keys() == values.keys() == set(header), "missing review field")
    for name in header:
        cell, value = row[name], values[name]
        if type(value) is float:
            limit = 1e-9 if name.endswith(("_n", "_nm")) else 1e-11
            match = bool(cell) and abs(float(cell) - value) <= limit
        else:
            match = cell == ("" if value is None else str(value))
        require(match, f"descent report mismatch {name}")


def inputs(v, loss):
    case = v.case
    return dict(zip(INPUTS, (v.name, v.family, case["expect"]["status"], loss["start"],
                             loss["stations"], case.get("descent", "off"), case.get("evidence_policy"),
                             case.get("confirm_frames"), case.get("feedback_noise_n", 0),
                             case["thrust_tau_ms"], int(case["climb_feedforward"]),
                             case.get("latch_us", 0)), strict=True))


def crossing(prior, current):
    """Interpolate velocity components at the first synthetic plane crossing."""
    require(prior[5] < .75 <= current[5], "invalid plane crossing")
    fraction = (.75-prior[5]) / (current[5]-prior[5])
    n, e, down = (prior[j] + fraction*(current[j]-prior[j]) for j in range(6, 9))
    return (prior[0]+fraction)*.005, down, math.hypot(n, e)


def actuator_check(before, after, old, new, failed, tau, latch, cap=None):
    """Exact scalar lag with the old request applied up to the optional latch."""
    a = math.exp(-5./tau)
    b = math.exp((latch/1000.-5.)/tau)
    for j in STATIONS:
        expected = a*before[j]
        if not failed & (1 << j):
            ceiling = cap["thrust_n"] if cap and cap["stations"] & (1 << j) else 7000.
            expected += (b-a)*min(old[j], ceiling) + (1.-b)*min(new[j], ceiling)
        # The plant integrates numerically. Retain the reference model's
        # pre-existing one-step thrust tolerance rather than fitting a trace.
        require(abs(expected-after[j]) <= GROUPS["thrust_N"][1], "request to thrust response")


def packets(wire):
    """Extract publication generation, down position, speed and all command values."""
    result = {}
    for i, encoded in enumerate(wire):
        if encoded:
            raw = base64.b64decode(encoded, validate=True)
            require(len(raw) == 544 and raw[20:268] == raw[292:540], "proposal copies")
            values = struct.unpack_from(">31d", raw, 20)
            result[i] = (int.from_bytes(raw[8:12], "big"), values[2], values[14], values[15:])
    return result


def measure(v, lines, observer=None):
    """Stream only audited samples. Retain short event windows and trajectory digests."""
    case = v.case
    faults = [e for e in case["events"] if e["kind"] in ("station-loss", "station-cap")]
    require((len(faults) == 1 and faults[0]["kind"] == "station-loss") or
            (observer is not None and len(faults) <= 1), "unexpected propulsion event")
    loss = faults[0] if faults else dict(start=case["frames"]+1, end=0, stations=0)
    onset = loss["start"]
    good = [j for j in STATIONS if not loss["stations"] & (1 << j)]
    result = dict.fromkeys(HEADER, 0)
    result.update(inputs(v, loss), healthy_mask=63 ^ loss["stations"], peak_lane_healthy_step_n=None,
                  crossing_s=None, down_mps=None, horizontal_mps=None)
    for i in LANES:
        for key in ("confirm_frame", "station_mask", "target_down_mps", "coast_frame"):
            result[f"lane{i}_{key}"] = None
    selected = [None]*6
    sent = {}
    samples = {}
    controls, changes = [], []
    all_held = wrong_votes = 0
    command_hash, state_hash = sha256(), sha256()
    previous = None
    prior_command = prior_actual = [2400.*9.80665/6.]*6
    for k, line in enumerate(lines):
        item = safety.parse(line)
        state, cmd, ends = item["plant"], item["command"], item["end"]
        offers = packets(item["wire"])
        diag = item.get("descent", [None]*3)
        coasts = item.get("coast", [[0]*5]*3)
        overrides = item.get("coast_control", [None]*3)
        actual = state[19:25]
        require(item["frame"] == k and state[2] == safety.motion_limits(state), "state or limit flags")
        result["attempts"] += 1
        result["steps"] += int(state[1] != 3)
        if state[1] == 3:
            require(previous is not None and state[2:] == previous[2:], "numeric state advanced")
        else:
            active_fault = onset <= k < loss["end"]
            cap = loss if active_fault and loss["kind"] == "station-cap" else None
            failed = loss["stations"] if active_fault and not cap else 0
            actuator_check(prior_actual, actual, prior_command, cmd, failed,
                           case["thrust_tau_ms"], case.get("latch_us", 0), cap)
        if observer is not None:
            observer(item, previous, prior_command)
        if state[1] == 2:
            result["crossing_s"], result["down_mps"], result["horizontal_mps"] = crossing(previous, state)
        result["limits_frames"] += int(bool(state[2]))
        for bit, name in enumerate(LIMITS):
            result[name+"_limit_frames"] += (state[2] >> bit) & 1
        for name, value in zip(ANGLES, state[36:]):
            key = f"peak_abs_{name}_rad"
            result[key] = max(result[key], abs(value))
        residuals = [a[5:] for a in item["allocation"] if a is not None]
        limited = False
        for j, name in enumerate(AXES):
            peak = max((abs(a[j]) for a in residuals), default=0.)
            result[PEAKS[j]] = max(result[PEAKS[j]], peak)
            exceeded = peak > (50. if j == 3 else 150.)
            result[name+"_residual_frames"] += int(exceeded)
            limited |= exceeded
        result["allocation_limited_frames"] += int(limited)
        held = sum(not e[2] for e in ends)
        result["held_frames"] += int(held > 0)
        all_held += int(held == 10)
        result["off_vector_frames"] += int(bool(offers) and
                                            all(x[3] != tuple(cmd) for x in offers.values()))
        for i, (generation, _, _, proposal) in offers.items():
            old = sent.get(i)
            if old and old[0] != generation:
                old = None
            if diag[i]:
                candidate, _, active, _, _, _, _, _, ref = diag[i]
                if active and candidate:
                    result[f"lane{i}_confirmations"] += 1
                    if result[f"lane{i}_confirm_frame"] is None:
                        result[f"lane{i}_confirm_frame"] = k
                        result[f"lane{i}_station_mask"] = active
                        result[f"lane{i}_target_down_mps"] = ref or None
                    if coasts[i][2] and result[f"lane{i}_coast_frame"] is None:
                        result[f"lane{i}_coast_frame"] = k
                if active:
                    require(old and proposal[active.bit_length()-1] == 0., "missing isolation request")
                    if active != loss["stations"]:
                        result[f"lane{i}_wrong_station_frames"] += 1
                        wrong_votes += int(any(e[2] & (1 << i) or e[3] == i for e in ends))
                    peak = max(abs(proposal[j]-old[1][j]) for j in good)
                    result["peak_lane_healthy_step_n"] = max(result["peak_lane_healthy_step_n"] or 0., peak)
            sent[i] = (generation, proposal)
        switched = False
        for j in STATIONS:
            votes, winner = ends[j][2:4]
            if not votes:
                require(cmd[j] == prior_command[j], "hold changed request")
                continue
            request = offers[winner][3][j]
            if request != cmd[j]:
                require(case.get("descent") == "endpoint" and
                        cmd[j] == min(prior_command[j]+800., max(prior_command[j]-800., request)),
                        "unexplained endpoint change")
                result[f"station{j}_clipped_frames"] += 1
                result["clipped_station_frames"] += 1
            if selected[j] is not None and winner != selected[j]:
                switched = True
                result["source_switches"] += 1
                if j in good and not prior_command[j]-800. <= cmd[j] <= prior_command[j]+800.:
                    result["switch_over_800_n_station_frames"] += 1
                    changes.append((k, j))
            selected[j] = winner
        result["source_switch_frames"] += int(switched)
        if k:
            for key, current, prior, stations in (
                    ("request", cmd, prior_command, STATIONS),
                    ("request_healthy", cmd, prior_command, good),
                    ("actual_healthy", actual, prior_actual, good)):
                field = f"peak_{key}_step_n"
                result[field] = max(result[field], *(abs(current[j]-prior[j]) for j in stations))
        command_hash.update(struct.pack(">16d", *cmd))
        state_hash.update(struct.pack(">36d", *state[3:]))
        control = safety.flags(x is not None for x in overrides)
        if control:
            controls.append((k, control))
        if onset-1 <= k <= onset+22 or k in (2469, 2470):
            samples[k] = dict(sent=safety.flags(item["wire"]), votes=tuple(e[2] for e in ends),
                              winners=tuple(e[3] for e in ends), status=tuple(item["status"]),
                              active=tuple(a[2] if a else None for a in diag),
                              counts=tuple(a[1] if a else None for a in diag),
                              age=tuple(c[1] if c[0] else None for c in coasts),
                              used=safety.flags(c[2] for c in coasts), control=control,
                              unavailable=safety.flags(x == 2 for x in item["height_source"]),
                              command=tuple(cmd[:6]), actual=tuple(actual), tilt=max(state[25:31]),
                              proposals={i: x[3][:6] for i, x in offers.items()},
                              down_error=tuple(x[1] - previous[5] for x in offers.values()),
                              generation=tuple(x[0] for x in offers.values()),
                              path=(command_hash.digest(), state_hash.digest()))
        previous, prior_command, prior_actual = state, cmd, actual
    require(result["attempts"] == case["expect"]["attempts"] and
            previous[1] == {"GROUND": 2, "NUMERIC": 3, "HORIZON": 4}[result["terminal"]],
            "outcome or attempted frame count")
    return dict(values=result, samples=samples, changes=changes, controls=controls,
                all_held=all_held, wrong_votes=wrong_votes,
                command=command_hash.digest(), body=state_hash.digest())


def compare(results):
    """Require both the improvement and the adverse side of each comparison."""
    def at(name, frame):
        return results[name]["samples"][frame]

    def same_until(k, *names):
        return len({at(name, k)["path"] for name in names}) == 1

    def confirms(name):
        return tuple(values[name][f"lane{i}_confirm_frame"] for i in LANES)

    def overrides(name, start):
        return results[name]["controls"] == [(k, 7) for k in range(start, start+6)]

    def healthy_step(name, k):
        # Used in the joint pair with station zero failed.
        current, prior = at(name, k)["command"], at(name, k-1)["command"]
        return max(abs(current[j]-prior[j]) for j in range(1, 6))

    values = {name: data["values"] for name, data in results.items()}
    require(len(values) == 29 and sum(v["attempts"] for v in values.values()) == 56976 and
            sum(v["steps"] for v in values.values()) == 56974 and
            [sum(v["terminal"] == status for v in values.values())
             for status in ("GROUND", "HORIZON", "NUMERIC")] == [25, 2, 2], "study coverage")
    for v in values.values():
        if v["descent"] == "endpoint":
            require(v["peak_request_step_n"] <= 800. + 1e-9 and not v["switch_over_800_n_station_frames"],
                    "F04 endpoint request step")
        if v["terminal"] != "GROUND":
            require(v["crossing_s"] is v["down_mps"] is v["horizontal_mps"] is None, "invented crossing")

    strategies = ("base-1000", "isolate-1000", "direct-1000", "local-1000", "endpoint-1000")
    base, isolate, direct, local, endpoint = (values[n] for n in strategies)
    require(same_until(1002, *strategies) and len({at(n, 1003)["path"] for n in strategies}) == 5
            and all(at(n, 1003)["active"] == (1,)*3 and at(n, 1003)["counts"] == (3,)*3
                    for n in strategies[1:])
            and at("base-1000", 1000)["actual"][0] < at("base-1000", 999)["actual"][0] - 400.
            and at("base-1000", 1000)["command"][0] > 3900., "F01 common onset and delayed isolation")
    require(isolate["crossing_s"] > direct["crossing_s"] > base["crossing_s"]
            and isolate["down_mps"] > 3.5 > base["down_mps"] > 2.5 > direct["down_mps"] > 1.
            and all(values[n]["limits_frames"] == 0 for n in strategies)
            and isolate["force_residual_frames"] == 975 and base["force_residual_frames"] == 433
            and direct["force_residual_frames"] == 0 and direct["yaw_residual_frames"] == 386
            and direct["peak_request_healthy_step_n"] > 2900. and local["yaw_residual_frames"] == 404,
            "F01/F02 crossing delay, residual axes and request trade")
    require(results["local-1000"]["body"] == results["endpoint-1000"]["body"]
            and results["local-1000"]["command"] != results["endpoint-1000"]["command"]
            and local["peak_request_step_n"] > 4000. and endpoint["station0_clipped_frames"] ==
            endpoint["clipped_station_frames"] == endpoint["off_vector_frames"] == 5
            and at("local-1000", 1003)["command"][0] == 0.
            and at("endpoint-1000", 1003)["command"][0] > 3200., "F01/F04 decaying failed channel")
    a, b = values["local-400"], values["endpoint-400"]
    require(same_until(402, "local-400", "endpoint-400") and a["peak_lane_healthy_step_n"] <= 800.+1e-9
            and 817.66 < a["peak_request_healthy_step_n"] < 817.68
            and results["local-400"]["changes"] == [(404, 1), (404, 3), (404, 4), (405, 4), (405, 5)]
            and [at("local-400", k)["winners"][4] for k in (403, 404, 405)] == [1, 0, 1]
            and b["clipped_station_frames"] == 8 and b["off_vector_frames"] == 4
            and results["local-400"]["body"] != results["endpoint-400"]["body"],
            "F04 cross-source step at healthy stations")
    latch = values["latch-endpoint-s0-k1000-f0"]
    require(latch["latch_us"] == 3500 and latch["allocation_limited_frames"] == 421
            and endpoint["allocation_limited_frames"] == 405
            and latch["peak_actual_healthy_step_n"] < endpoint["peak_actual_healthy_step_n"]
            and latch["down_mps"] > endpoint["down_mps"], "F02/F04 delayed application trade")

    strict, fast = "imu-1003-strict", "imu-1003-one-frame"
    require(same_until(1003, strict, fast) and all(
        at(n, 1003)["status"] == (1,)*3 and at(n, 1003)["sent"] == 0
        and at(n, 1003)["votes"] == (0,)*10 and at(n, 1004)["sent"] == 7
        and at(n, 1004)["counts"] == (0,)*3 and confirms(n) == (1008,)*3 for n in (strict, fast))
        and at(strict, 1008)["command"] == at(strict, 1002)["command"]
        and at(strict, 1008)["votes"] == (0,)*10 and at(fast, 1004)["votes"] == (7,)*10
        and values[strict]["terminal"] == "NUMERIC" and results[strict]["all_held"] == 244
        and values[strict]["roll_limit_frames"] == 141 and results[fast]["all_held"] == 1
        and values[fast]["terminal"] == "GROUND", "F03/F04/F05 common IMU gap and stale command")

    reset, guarded = "endpoint-reset", "post-restart-1"
    wrong = at(reset, 1021)
    require(at(reset, 1010)["generation"] == (2, 1, 1) and at(reset, 1010)["active"] == (0, 1, 1)
            and wrong["active"] == (8, 1, 1) and wrong["votes"] == (6,)*10
            and wrong["proposals"][0][3] == 0. and wrong["command"][3] > 1400.
            and values[reset]["lane0_wrong_station_frames"] == 717 and results[reset]["wrong_votes"] == 0
            and values[reset]["lane0_confirmations"] == 2 and at(guarded, 1021)["active"] == (0, 1, 1)
            and values[guarded]["lane0_wrong_station_frames"] == 0
            and all(results[reset][key] == results[guarded][key] for key in ("command", "body")),
            "F01/F04 wrong isolation after restart without delivery")
    require(same_until(999, "endpoint-1000", "station-3") and at("station-3", 1003)["active"] == (8,)*3
            and values["station-3"]["station3_clipped_frames"] == 5
            and at("station-conversion", 3800)["tilt"] > .035
            and confirms("station-conversion") == (None,)*3
            and values["station-conversion"]["down_speed_limit_frames"] == 267
            and values["station-conversion"]["down_mps"] > 7.6, "F01/F02 outer station and tilt scope")

    short, longer = "confirm-3", "confirm-6"
    require(same_until(1002, "local-short-3", short, longer)
            and all(results["local-short-3"][key] == results["local-1000"][key]
                    for key in ("command", "body")) and confirms(short) == (None,)*3
            and values[short]["terminal"] == "HORIZON" and confirms(longer) == (1006,)*3
            and values[longer]["terminal"] == "GROUND" and values["local-short-3"]["terminal"] == "GROUND",
            "F01/F02 short pulse and persistent isolation")
    require(same_until(511, "pulse-1-5", "pulse-1-6")
            and confirms("pulse-1-5") == (None,)*3 and values["pulse-1-5"]["terminal"] == "HORIZON"
            and confirms("pulse-1-6") == (513,)*3 and values["pulse-1-6"]["terminal"] == "GROUND",
            "F01 six-interval pulse boundary")

    noisy, window = "encoder-sample-s0-c6-a50", "encoder-window-s0-c6-a50"
    require(same_until(512, noisy, window) and confirms(noisy) == (516, None, 520)
            and confirms(window) == (513,)*3 and values[noisy]["held_frames"] == 189
            and values[noisy]["roll_limit_frames"] == 90 and values[window]["held_frames"] == 0
            and values[noisy]["down_mps"] > 2.6 > values[window]["down_mps"]
            and values[noisy]["allocation_limited_frames"] < values[window]["allocation_limited_frames"],
            "F01/F04 readback noise and evidence window")
    slow, integrated = "lag-windowed-s0-a50-t200", "lag-integrated-s0-a50-t200"
    require(same_until(922, slow, integrated) and confirms(slow) == (925, 932, None)
            and at(slow, 925)["votes"] == (6,)*10 and at(slow, 932)["active"] == (1, 1, 0)
            and at(slow, 932)["votes"] == (0,)*10 and values[slow]["terminal"] == "NUMERIC"
            and results[slow]["all_held"] == 276 and confirms(integrated) == (923,)*3
            and values[integrated]["terminal"] == "GROUND" and values[integrated]["held_frames"] == 0,
            "F01/F04 slow propulsion response and loss of agreement")

    raw, coast = "endpoint-lost", "coast-lost"
    require(same_until(2803, raw, coast) and at(coast, 2803)["age"] == (4,)*3
            and at(coast, 2803)["used"] == 7 and at(coast, 2803)["unavailable"] == 7
            and values[raw]["yaw_limit_frames"] == 251 and values[coast]["yaw_limit_frames"] == 0
            and values[raw]["held_frames"] == 170 and values[coast]["held_frames"] == 0
            and values[raw]["down_mps"] < 1.7 < 2.6 < values[coast]["down_mps"],
            "F02/F03/F05 yaw versus crossing speed")
    fresh, expired = "precoast-93", "precoast-94"
    require(same_until(2562, fresh, expired) and all(overrides(n, 2563) for n in (fresh, expired))
            and at(fresh, 2469)["age"] == (0,)*3 and at(expired, 2469)["age"] == (1,)*3
            and at(fresh, 2470)["age"] == (1,)*3
            and at(fresh, 2569)["age"] == at(expired, 2568)["age"] == (100,)*3
            and at(expired, 2569)["age"] == (None,)*3 and at(fresh, 2569)["used"] == 7
            and at(expired, 2569)["used"] == 0 and values[expired]["yaw_limit_frames"] == 291
            and values[fresh]["yaw_limit_frames"] == 0
            and values[expired]["down_mps"] < 1.6 < 2.5 < values[fresh]["down_mps"],
            "F03/F05 last available interval and expiry")
    target, control = "joint-target-s0-a50-t200", "joint-control-s0-a50-t200"
    require(same_until(916, target, control, integrated) and overrides(control, 917)
            and not results[target]["controls"] and all(
                at(n, k)["unavailable"] == 7 and all(5.98 < z < 6.02 for z in at(n, k)["down_error"])
                for n in (control, target) for k in range(917, 926))
            and healthy_step(target, 917) > 695. and healthy_step(control, 917) < 39.
            and at(target, 917)["actual"][0] == at(control, 917)["actual"][0]
            and sum(at(target, 917)["actual"][1:]) - sum(at(control, 917)["actual"][1:]) > 80.
            and confirms(target) == (925, 924, 924) and confirms(control) == (923,)*3
            and at(control, 923)["used"] == 7 and at(target, 924)["used"] == 6
            and at(target, 925)["used"] == 1 and values[control]["allocation_limited_frames"] == 547
            and values[target]["allocation_limited_frames"] == 616
            and values[integrated]["down_mps"] < values[control]["down_mps"] < values[target]["down_mps"],
            "F01/F02/F03/F05 pre-confirmation control and remaining common bias")


def assess(folder, vector, row, tools, observer=None):
    # The runner can also leave diagnostic logs. Never open those files.
    source, case, receipt = host.metadata(folder, vector.name)
    require(source == vector.source and receipt["tools_sha256"] == tools, "scenario or tool hashes")
    reference = receipt["motion_reference"]
    for mode, index in (("single", 1), ("window", 2)):
        for name, bounds in GROUPS.items():
            require(reference["peaks"][mode][name]["max_abs"] <= bounds[index],
                    "motion reference exceeded bound")
    # The existing Python audit checks each sender and endpoint independently.
    # Its canonical 104-column CSV must agree with the separate summary file.
    host.audit_trace(folder, case, receipt)
    summary = read_local(folder / "summary.csv", 32 * 1024 * 1024)
    require(sha256(summary).hexdigest() == receipt["summary_sha256"], "summary digest")
    with (folder / "trace.jsonl").open("rb") as stream:
        lines = host.trace_lines(stream, case["expect"]["attempts"], receipt["trace_sha256"])
        result = measure(vector, lines, observer)
    if observer is None:
        check_fields(row, result["values"])
    else:
        observer.finish(row, result["values"])
    require(all(result["values"][key] == value for key, value in vector.expected.items()),
            "public regression expectation")
    return result, receipt["engine_sha256"]


def review(study):
    register()
    selected, all_cases = catalog()
    report = study / "descent.csv"
    raw = read_local(report, 1024*1024)
    vectors, rows = report_rows(raw, selected, all_cases)
    inputs_by_id = {v.name: v.source for v in vectors}
    runs = study / "runs"
    check_inputs(study / "cases", inputs_by_id)
    before = check_runs(runs, inputs_by_id)
    tools = safety.tool_hashes()
    results, engines = {}, set()
    for index, v in enumerate(selected, 1):
        try:
            results[v.name], engine = assess(runs / v.name, v, rows[v.name], tools)
            engines.add(engine)
        except ReviewError as exc:
            raise ReviewError(f"case {index} {exc}") from None
        except (ArithmeticError, LookupError, OSError, RecursionError, TypeError, ValueError,
                csv.Error, struct.error):
            raise ReviewError(f"case {index} invalid evidence or audit discrepancy") from None
    require(len(engines) == 1, "mixed engine digests")
    compare(results)
    check_inputs(study / "cases", inputs_by_id)
    require(before == check_runs(runs, inputs_by_id) and read_local(report, 1024*1024) == raw
            and safety.tool_hashes() == tools, "review inputs changed")
    return results


def main(args):
    if len(args) != 2 or args[0] != "--study" or not args[1] or args[1].startswith("-"):
        print("Usage: python3 -B assurance/simulation/descent.py --study STUDY")
        return 0 if args in (["-h"], ["--help"]) else 2
    try:
        review(Path(args[1]))
    except ReviewError as exc:
        print("FAIL", exc, file=sys.stderr)
        return 1
    except (ArithmeticError, LookupError, OSError, RecursionError, TypeError, ValueError,
            csv.Error, struct.error):
        print("FAIL invalid study or project evidence", file=sys.stderr)
        return 1
    print("Reviewed 29 cases, 56,976 attempts, 56,974 completed steps.")
    print("25 GROUND, 2 HORIZON, 2 NUMERIC. F01-F07 and all gates remain OPEN.")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
