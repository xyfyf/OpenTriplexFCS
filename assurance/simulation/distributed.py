# SPDX-License-Identifier: GPL-3.0-or-later
"""Read-only hazard review of selected distributed SIL runs, independent of the runner."""

import argparse
import base64
import csv
from hashlib import sha256
import io
import json
import math
from pathlib import Path
import re
import struct
import sys


HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[1] / "simulation/distributed"
sys.path.insert(0, str(SOURCE.parent))
try:
    from records import validate_run
finally:
    sys.path.pop(0)
TOOLS = ("profile13.py", "execute.py", "ballot.py", "descent_check.py", "rate_check.py", "audit.py", "run.py",
         "reference/check.py", "reference/dynamics.py", "simulation/records.py")
MISSIONS = {"conversion", "conversion-feedforward", "conversion-monitor", "conversion-latched"}
LATCHED = {"latch-edge", "latch-miss", "latch-recover", "latch-reboot", "latch-common"}
REFERENCE_DRIFT = {"reference-drift", "reference-guarded", "reference-inertial",
                   "slow-inertial", "shared-inertial", "gradual-inertial", "gradual-dual",
                   "stepped-reference", "successive-faults"}
# F05 is a dependency question. Shared references and clock effects are proxies,
# with no installation, power, wiring or physical isolation evidence.
LINKS = {
    "F01": {"loss-during-climb", "loss-feedforward", "loss-latched", "loss-latched-feedforward"},
    "F02": MISSIONS | {"loss-feedforward", "loss-latched-feedforward"},
    "F03": REFERENCE_DRIFT | {"common-bias", "common-bias-reference", "common-bias-tracker-lost",
            "single-bias", "gap-small-common-error", "clean-inertial", "primary-drift",
            "primary-guarded", "primary-inertial", "abrupt-then-gap-inertial", "conversion-monitor",
            "latch-common"},
    "F04": LATCHED | {"gap-strict", "gap-revalidate", "gap-reboot", "gap-small-common-error",
            "abrupt-then-gap-inertial", "conversion-latched", "loss-latched", "loss-latched-feedforward",
            "in-flight-copy", "late-task", "pause-reboot", "isolated-view", "station-split",
            "receiver-drift", "sender-drift"},
    "F05": REFERENCE_DRIFT | LATCHED | {"common-bias-tracker-lost", "receiver-drift", "sender-drift"},
}
NODES = range(10)
CHANNELS = ("seen", "eligible", "votes", "winner", "blocked", "holds", "new_boot")
FIXED = ("frame sent paused reboot inhibited applied held different_view different_source "
         "off_vector rejected late pending limits revalidated reference unavailable measured "
         "tracking_alert allocation_limited thrust_bound primary_step doppler_step pair_used").split()
REAL = ("peak_force_residual_n peak_moment_residual_nm height_error_m height_m down_mps "
        "roll_rad pitch_rad tilt_rad peak_down_error_m raw_error_m").split()
HEADER = FIXED + REAL + [f"{key}{n}" for key in CHANNELS for n in NODES]
COUNT = ("held", "different_view", "different_source", "off_vector", "limits",
         "revalidated", "reference", "unavailable", "tracking_alert", "allocation_limited",
         "thrust_bound", "primary_step", "doppler_step", "pair_used")


class ReviewError(ValueError):
    """Only internally generated diagnostics are suitable for a public build."""


def require(condition, issue):
    if not condition:
        raise ReviewError(issue)


def unique(pairs):
    result = dict(pairs)
    require(len(result) == len(pairs), "duplicate JSON field")
    return result


def parse(data):
    return json.loads(data, object_pairs_hook=unique)


def digest(data):
    return sha256(data).hexdigest()


def catalog(full):
    with (HERE / "distributed.csv").open(encoding="ascii", newline="") as f:
        rows = list(csv.DictReader(f, strict=True))
    names = set().union(*LINKS.values())
    require(len(rows) == len(names) and {r["id"] for r in rows} == names, "reviewed case IDs")
    selected = {}
    for row in rows:
        name = row["id"]
        hazards = [key for key, group in LINKS.items() if name in group]
        require(row["hazards"].split() == hazards and row["status"] == "OPEN", "hazard allocation")
        require(row["outcome"] == ("GROUND" if name in LINKS["F01"] else "HORIZON"), "adverse outcome")
        if full or name not in MISSIONS:
            selected[name] = row
    return selected


def tool_hashes():
    def location(name):
        if name.startswith("simulation/"):
            return SOURCE.parents[1] / name
        if name.startswith("reference/"):
            return SOURCE.parent / name
        return SOURCE / name
    return {name: digest(location(name).read_bytes()) for name in TOOLS}


def inputs(row, scenario, receipt, summary, tools):
    name = row["id"]
    public = SOURCE / ("missions" if name in MISSIONS else "cases") / (name + ".json")
    require(scenario == public.read_bytes() and digest(scenario) == row["scenario_sha256"],
            "public scenario mismatch")
    case = parse(scenario)
    require(case["id"] == name and case["schema"] == "opentriplex-distributed-1" and
            case["expect"]["status"] == row["outcome"] and case["expect"]["attempts"] == int(row["attempts"]),
            "public expectation mismatch")
    receipt_keys = {"schema", "id", "layer", "passed", "observed", "engine_sha256", "tools_sha256",
                    "summary_sha256", "scenario_sha256", "trace_sha256", "motion_reference"}
    require(receipt.keys() == receipt_keys and receipt["schema"] == "opentriplex-distributed-receipt-1"
            and receipt["id"] == name and receipt["layer"] == "host-process-sil"
            and receipt["passed"] is True, "host receipt")
    require(receipt["scenario_sha256"] == row["scenario_sha256"] and
            receipt["summary_sha256"] == digest(summary) and receipt["tools_sha256"] == tools and
            re.fullmatch("[a-f0-9]{64}", receipt["engine_sha256"]), "receipt hashes")
    ref = receipt["motion_reference"]
    size = int(row["attempts"])
    require(ref["id"] == name and ref["schema"] == "opentriplex-motion-reference-1" and
            ref["status"] == row["outcome"] and ref["attempts"] == ref["compared"] == size and
            ref["window_steps"] == 100 and ref["windows"] == (size + 99) // 100,
            "motion reference scope")
    # Validate reported coverage and the peaks used in this review. Reintegrating
    # the model is the separate responsibility of simulation/reference/check.py.
    for mode, limits in (("single", (1e-7, 1e-6, 2e-4)), ("window", (1e-5, 1e-4, 1e-3))):
        for key, limit in zip(("position_m", "omega_radps", "thrust_N"), limits):
            peak = ref["peaks"][mode][key]["max_abs"]
            require(type(peak) in (int, float) and 0 <= peak <= limit, "motion reference peak")
            if mode == "window":
                for age in ("1", "10", "50", "100"):
                    value = ref["max_abs_at_window_step"][age][key]
                    require(type(value) in (int, float) and 0 <= value <= peak, "motion reference window")
    return case


def flags(values):
    return sum(1 << i for i, value in enumerate(values) if value)


def finite(values):
    return all(type(x) in (int, float) and math.isfinite(x) for x in values)


def motion_limits(plant):
    """Recover body axes in still air directly from the recorded unit quaternion."""
    require(finite(plant[3:]), "non-finite motion sample")
    w, x, y, z = plant[9:13]
    require(abs(math.hypot(w, x, y, z) - 1.) <= 1e-10, "motion quaternion")
    # Forward and down unit vectors expressed in north, east and down.
    forward = (1 - 2*(y*y + z*z), 2*(x*y + w*z), 2*(x*z - w*y))
    down = (2*(x*z + w*y), 2*(y*z - w*x), 1 - 2*(x*x + y*y))
    velocity = plant[6:9]
    u = math.fsum(a*b for a, b in zip(forward, velocity))
    d = math.fsum(a*b for a, b in zip(down, velocity))
    pressure = .5 * 1.225 * max(0., u)**2
    alpha = math.atan2(d, u) if u > 0 else 0.
    require(plant[35] >= 0 and math.isclose(plant[35], pressure, abs_tol=1e-10, rel_tol=1e-12),
            "motion pressure")
    roll, pitch, yaw = plant[36:39]
    require(abs(roll) <= math.pi and abs(pitch) <= math.pi/2 and abs(yaw) <= math.pi
            and abs(math.remainder(roll - math.atan2(2*(y*z + w*x), down[2]), math.tau)) <= 1e-10
            and abs(pitch - math.atan2(-forward[2], math.hypot(*forward[:2]))) <= 1e-10
            and abs(math.remainder(yaw - math.atan2(forward[1], forward[0]), math.tau)) <= 1e-10,
            "motion attitude")
    # Use the checked recorded values at strict thresholds to preserve the
    # producer's rounding on an equality. Alpha is absent from the trace.
    return flags((abs(roll) > .40, abs(pitch) > .40, abs(yaw) > .70,
                  plant[35] > 225. and abs(alpha) > .265, abs(velocity[2]) > 5.))


def allocation(records, offers, thrust):
    require(len(records) == 3 and len(thrust) == 6 and all(0 <= x <= 7000 for x in thrust),
            "allocation shape or thrust bounds")
    limited = 0
    force = moment = 0.
    for i, record in enumerate(records):
        if i not in offers:
            require(record is None, "allocation on silent lane")
            continue
        require(isinstance(record, list) and len(record) == 9 and type(record[0]) is int
                and finite(record[1:]), "allocation sample")
        errors = list(map(abs, record[5:]))
        mask = flags(x > threshold for x, threshold in zip(errors, (150, 150, 150, 50)))
        require(record[0] == mask, "allocation residual flags")
        if mask:
            limited |= 1 << i
        force = max(force, errors[0])
        moment = max(moment, *errors[1:])
    return dict(allocation_limited=limited, thrust_bound=flags(x <= 1 or x >= 6999 for x in thrust),
                peak_force_residual_n=force, peak_moment_residual_nm=moment)


def height(step):
    # Scheduled height at the end of the integrated step.
    def smooth(x):
        t = min(1., max(0., x))
        return 3 * t ** 2 - 2 * t ** 3

    return 12 * smooth((step - 400) / 2400) - 10 * smooth((step - 23800) / 2600)


def frame_data(item, k, case, prior, holds):
    """Project recorded decisions to actual outputs. No voter or dynamics implementation here."""
    ends, command, plant = item["end"], tuple(item["command"]), item["plant"]
    require(type(item["frame"]) is int and item["frame"] == k and len(plant) == 39 and
            all(type(x) is int for x in plant[:3]) and plant[0] == k + 1 and
            len(ends) == 10 and all(len(x) == 15 for x in ends) and len(command) == 16,
            "trace shape or order")
    limits = motion_limits(plant)
    require(plant[2] == limits, "motion limit flags")
    require(finite(command), "non-finite command")
    code = 2 if plant[5] >= .75 else 4 if k + 1 == case["frames"] else 1
    require(plant[1] == code, "ground crossing or horizon")
    offers = {}
    require(len(item["inertial"]) == len(item["wire"]) == len(item["status"]) == len(item["height_source"]) ==
            len(item["primary_down"]) == len(item["nav_down"]) == 3, "lane count")
    require(finite(item["primary_down"]), "primary height sample")
    for i, wire in enumerate(item["wire"]):
        status = item["status"][i]
        require(type(wire) is str and type(status) is int and status in (0, 1, 2, 3, 5)
                and bool(wire) == (status == 0), "sender status")
        nav = item["nav_down"][i]
        require(len(nav) == 2 and finite(nav), "vertical sample")
        measured = status in (0, 2, 3)
        source = item["height_source"][i]
        require(type(source) is int and source in (0, 1, 2) and
                (case.get("height_check") or source == 0) and (source != 1 or measured),
                "height source")
        sample = item["inertial"][i]
        require(isinstance(sample, list) and len(sample) == 2, "inertial sample")
        quality, acceleration = sample
        require(type(quality) is int and 0 <= quality < 16 and finite([acceleration]) and
                (bool(quality & 8) == bool(measured and case.get("inertial_guard"))) and
                (abs(acceleration) < 35. if quality & 8 else quality == acceleration == 0) and
                (not (quality & 4) or (source == 1 and not quality & 2)) and
                (not (quality & 2) or source == 2), "inertial flags")
        events = [e for e in case["events"] if e["start"] <= k < e["end"]
                  and e.get("lanes", 0) & (1 << i)]
        if measured:
            offset = sum(200 * e["mm"] for e in events if e["kind"] == "down-bias")
            offset += sum((k - e["start"]) * e["mmps"] for e in events if e["kind"] == "primary-drift")
            require(item["primary_down"][i] == nav[0] + offset / 200000., "height injection")
        else:
            require(nav[0] == nav[1] == item["primary_down"][i] == 0., "missing vertical sample")
        if wire:
            raw = base64.b64decode(wire, validate=True)
            # OT12 payload starts at 20. Fifteen doubles precede the 16 commands.
            require(len(raw) == 544 and raw[20:268] == raw[292:540], "proposal copies")
            offers[i] = struct.unpack_from(">31d", raw, 20)
            require(finite(offers[i]), "non-finite proposal")
            expected_z = item["primary_down"][i]
            expected_v = nav[1] + sum(e["mmps"] for e in events if e["kind"] == "primary-drift") / 1000.
            if source == 1:
                def quantized(x, scale):
                    return math.copysign(math.floor(abs(x) * scale + .5) / scale, x)
                z = prior["plant"][5] if prior else 0.
                dz = sum(200 * e["mm"] for e in events if e["kind"] == "tracker-bias")
                dz += sum(e["mmps"] * (k - e["start"]) for e in events if e["kind"] == "tracker-drift")
                expected_z = quantized(z + dz / 200000., 500)
                if quality & 4:
                    speed = prior["plant"][8] if prior else 0.
                    drift = sum(e["mmps"] for e in events if e["kind"] == "doppler-bias")
                    expected_v = quantized(speed + drift / 1000., 10000)
            require((offers[i][2], offers[i][5]) == (expected_z, expected_v), "vertical offer")
    sent = sum(1 << i for i in offers)
    applied = flags(end[2] for end in ends)
    old = prior["command"] if prior else ()
    first = next((end[3] for end in ends if end[2]), None)
    fields = allocation(item["allocation"], offers, command[:6])
    for n, end in enumerate(ends):
        seen, eligible, votes, selected = end[:4]
        require(all(type(x) is int for x in end[:13]) and finite(end[13:]), "receiver sample")
        # A delayed copy from an earlier frame contributes only to rejection
        # counts. An absent current-frame sender cannot enter the seen set.
        require(all(type(v) is int and 0 <= v <= 7 for v in (seen, eligible, votes)) and
                not seen & ~sent and not eligible & ~seen and not votes & ~eligible, "ballot provenance")
        if votes:
            require(votes.bit_count() >= 2 and selected in offers and votes & (1 << selected),
                    "invalid vote")
            expected = offers[selected][15:]
            holds[n] = 0
        else:
            require(selected == 3 and old, "invalid hold")
            expected = old
            holds[n] += 1
        indices = (n, n + 6) if n < 6 else (n + 6,)
        require(end[9] == holds[n] and all(end[13 + j] == command[idx] == expected[idx]
                                          for j, idx in enumerate(indices)), "applied command or hold")
        for key, index in zip(CHANNELS, (0, 1, 2, 3, 8, 9, 7)):
            fields[f"{key}{n}"] = end[index]

    measured = flags(code in (0, 2, 3) for code in item["status"])
    down = prior["plant"][5] if prior else 0.
    error = -plant[5] - height(k + 1)
    revalidated = 0
    if case.get("gap_policy") == "one-frame" and prior:
        revalidated = applied & flags(end[9] == 1 for end in prior["end"])
    if case.get("gap_policy") == "two-clean" and prior:
        revalidated = applied & flags(end[9] == 3 and end[8].bit_count() == 2
                                     for end in prior["end"])
    fields.update(
        frame=k, sent=sent, paused=flags(s == 5 for s in item["status"]),
        reboot=sum(1 << i for i in range(3) if any(e[7] & (1 << i) for e in ends)),
        inhibited=flags(s == 3 for s in item["status"]), applied=applied, held=1023 ^ applied,
        different_view=flags(e[:4] != ends[0][:4] for e in ends),
        different_source=flags(e[2] and e[3] != first for e in ends),
        off_vector=int(bool(offers) and command not in [v[15:] for v in offers.values()]),
        rejected=sum(e[4] for e in ends), late=sum(e[6] for e in ends),
        pending=item["pending"], limits=limits, revalidated=revalidated,
        reference=flags(s == 1 for s in item["height_source"]),
        primary_step=flags(e[0] & 1 for e in item["inertial"]),
        doppler_step=flags(e[0] & 2 for e in item["inertial"]),
        pair_used=flags(e[0] & 4 for e in item["inertial"]),
        unavailable=flags(s == 2 for s in item["height_source"]), measured=measured,
        tracking_alert=int(abs(error) > .2), height_error_m=error, height_m=-plant[5],
        down_mps=plant[8], roll_rad=plant[36], pitch_rad=plant[37], tilt_rad=sum(plant[25:31]) / 6,
        peak_down_error_m=max((abs(x[2] - down) for x in offers.values()), default=0.),
        raw_error_m=max((abs(x - down) for i, x in enumerate(item["primary_down"])
                         if measured & (1 << i)), default=0.))
    return fields


def measure(case, summary, stream, receipt):
    reader = csv.reader(io.StringIO(summary.decode("ascii"), newline=""), strict=True)
    require(next(reader, []) == HEADER, "summary schema")
    points = {p["frame"]: p["check"] for p in case["expect"]["checkpoints"]}
    trace_hash = sha256()
    motion_hash = sha256()
    counts, first = dict.fromkeys(COUNT, 0), dict.fromkeys(COUNT)
    peaks = dict.fromkeys(("initial_climb", "conversion", "descent"))
    holds = [0] * 10
    longest = late = 0
    thrust_step = peak_down = 0.
    prior = None
    samples = {}
    return_frame = None
    attempts = case["expect"]["attempts"]
    for k in range(attempts):
        raw = stream.readline(32769)
        cells = next(reader, [])
        require(0 < len(raw) <= 32768 and len(cells) == len(HEADER), "short or malformed evidence")
        trace_hash.update(raw)
        item = parse(raw)
        values = frame_data(item, k, case, prior, holds)
        motion_hash.update(struct.pack(">52d", *item["command"], *item["plant"][3:]))
        for key, text in zip(HEADER, cells):
            if key in REAL:
                value = float(text)
                require(math.isfinite(value) and abs(value - values[key]) <= 1e-12, f"frame {k} {key}")
                values[key] = value
            else:
                require(str(values[key]) == text, f"frame {k} {key}")
        for key, target in points.pop(k, {}).items():
            valid = target[0] <= values[key] <= target[1] if key in REAL else target == values[key]
            require(valid, f"frame {k} public checkpoint")
        for key in COUNT:
            if values[key]:
                counts[key] += 1
                if first[key] is None:
                    first[key] = k
        phase = "initial_climb" if k < 3600 else "conversion" if k < 23800 else "descent"
        peaks[phase] = max(peaks[phase] or 0., abs(values["height_error_m"]))
        peak_down = max(peak_down, values["peak_down_error_m"])
        longest = max(longest, *holds)
        late += values["late"]
        if prior:
            thrust_step = max(thrust_step, *(abs(item["command"][i] - prior["command"][i]) for i in range(6)))
            require(prior["plant"][1] == 1, "extra frame after terminal state")
        prior = item
        if k > 200 and return_frame is None and all(values[f"votes{n}"] == 7 for n in NODES):
            return_frame = k
        if k in (200, 201, 202, 203, 219, 282, 288, 289, 302, 320, 340, 399, 629, 691, 1043, 1044):
            samples[k] = values
    require(not points and next(reader, None) is None and not stream.read(1), "extra or missing evidence")
    require(trace_hash.hexdigest() == receipt["trace_sha256"], "trace hash")
    outcome = {2: "GROUND", 4: "HORIZON"}.get(prior["plant"][1])
    require(outcome == case["expect"]["status"], "terminal outcome")
    observed = dict(attempts=attempts, status=outcome, first=first, frames=counts, max_hold_frames=longest,
                    late_copies=late, peak_down_error_m=peak_down,
                    max_abs_height_error_m=max(x for x in peaks.values() if x is not None),
                    height_peaks_m=peaks, max_thrust_step_n=thrust_step)
    require(json.dumps(receipt["observed"], sort_keys=True, allow_nan=False) ==
            json.dumps(observed, sort_keys=True, allow_nan=False), "receipt observations")
    return dict(observed, samples=samples, final=values, return_frame=return_frame,
                trajectory=motion_hash.hexdigest())


def compare(results, full):
    """Preserve paired observations, including unfavorable sides of each trade."""
    def at(name, k):
        return results[name]["samples"][k]

    def counts(name, **expected):
        return all(results[name]["frames"][key] == value for key, value in expected.items())

    def climb(name):
        return results[name]["height_peaks_m"]["initial_climb"]

    def last(name):
        return results[name]["final"]["height_m"]

    # A change in source need not change the complete vector.
    require(counts("latch-edge", held=0, revalidated=0) and
            at("latch-edge", 200)["votes4"] == 7 and
            counts("latch-miss", held=25, revalidated=0) and
            all(at(name, 200)["pending"] == 2 and at(name, 200)["seen4"] == 4 and
                at(name, 201)["late"] == 2 and at(name, 201)["votes4"] == 0 and
                results[name]["late_copies"] == 2 for name in LATCHED - {"latch-edge"}),
            "F04/F05 physical cutoff and delayed copies")
    require(counts("latch-recover", held=3, revalidated=1, off_vector=3) and
            results["latch-recover"]["return_frame"] == 203 and
            at("latch-recover", 203)["revalidated"] == 16 and
            counts("latch-reboot", held=25, revalidated=0) and
            at("latch-reboot", 202)["new_boot4"] == 2 and
            counts("latch-common", held=3, revalidated=1) and
            at("latch-common", 203)["votes4"] == 7 and
            at("latch-common", 203)["peak_down_error_m"] > .09,
            "F03/F04 local recovery and undetected common error")
    require(counts("isolated-view", different_view=20, different_source=16, off_vector=0, held=0) and
            counts("station-split", different_view=20, different_source=17, off_vector=17, held=0),
            "F04 source vs command split")
    require(counts("gap-strict", held=600, off_vector=600, revalidated=0) and
            counts("gap-revalidate", held=1, off_vector=1, revalidated=1) and
            climb("gap-strict") > climb("gap-revalidate") > .2 and
            last("gap-revalidate") - last("gap-strict") > .08 and
            counts("gap-reboot", held=30, revalidated=0), "F04 recovery after a gap")
    require(counts("gap-small-common-error", held=1, revalidated=1) and
            at("gap-small-common-error", 201)["peak_down_error_m"] > .09 and
            last("gap-small-common-error") - at("gap-revalidate", 399)["height_m"] > .035,
            "F03/F04 revalidation with common error")
    require(at("single-bias", 200)["votes0"] == 5 and abs(last("single-bias")) < .005 and
            all(at(name, 200)["votes0"] == 7 for name in
                ("common-bias", "common-bias-reference", "common-bias-tracker-lost")) and
            last("common-bias") > .19 and abs(last("common-bias-reference")) < .005 and
            abs(last("common-bias") - last("common-bias-tracker-lost")) < 1e-9 and
            counts("common-bias-reference", reference=200, unavailable=0) and
            counts("common-bias-tracker-lost", reference=0, unavailable=201),
            "F03/F05 shared altitude bias and unavailable reference")
    def same_path(a, b):
        return results[a]["trajectory"] == results[b]["trajectory"]

    # Compare the actual command and the entire integrated state every
    # frame. A monitor indication need not change the delivered trajectory.
    require(counts("clean-inertial", reference=0, unavailable=0, primary_step=0, doppler_step=0)
            and counts("reference-drift", reference=643, unavailable=0)
            and results["reference-drift"]["peak_down_error_m"] > .31
            and climb("reference-drift") < climb("clean-inertial")
            and counts("reference-guarded", reference=0, unavailable=781)
            and counts("reference-inertial", reference=0, unavailable=798, doppler_step=198)
            and same_path("reference-inertial", "clean-inertial")
            and same_path("reference-guarded", "clean-inertial"), "F03 faulty reference")
    require(counts("primary-drift", reference=644, pair_used=0)
            and counts("primary-guarded", unavailable=781, reference=0)
            and counts("primary-inertial", primary_step=198, pair_used=781, unavailable=0)
            and results["primary-inertial"]["peak_down_error_m"] < .035
            and results["primary-guarded"]["peak_down_error_m"] > .32
            and climb("primary-inertial") > climb("primary-guarded")
            and at("abrupt-then-gap-inertial", 320)["pair_used"] == 5
            and at("abrupt-then-gap-inertial", 340)["votes0"] == 7
            and at("abrupt-then-gap-inertial", 340)["unavailable"] == 2
            and all(at("abrupt-then-gap-inertial", 691)[f"blocked{n}"] == 2 and
                    results["abrupt-then-gap-inertial"]["final"][f"votes{n}"] == 5 for n in NODES),
            "F03/F04 wrong isolation or lost witness")
    require(counts("stepped-reference", pair_used=0, reference=0, doppler_step=0)
            and counts("successive-faults", pair_used=70, reference=70, doppler_step=0)
            and at("successive-faults", 288)["pair_used"] == 7
            and at("successive-faults", 289)["pair_used"] == 0
            and all(results[name]["first"]["unavailable"] == 629
                    and at(name, 629)["unavailable"] == 7
                    and results[name]["peak_down_error_m"] < .035
                    for name in ("stepped-reference", "successive-faults"))
            and abs(last("stepped-reference") - last("successive-faults")) < .001,
            "F03/F05 stale permission after primary recovery")
    require(counts("shared-inertial", unavailable=798, primary_step=198, doppler_step=198)
            and same_path("shared-inertial", "primary-guarded")
            and counts("gradual-inertial", unavailable=0, primary_step=0, doppler_step=0)
            and counts("gradual-dual", unavailable=718, primary_step=178, doppler_step=178)
            and at("gradual-dual", 282)["primary_step"] == 3
            and at("gradual-dual", 302)["primary_step"] == 7
            and results["gradual-dual"]["peak_down_error_m"] > .29
            and same_path("gradual-inertial", "gradual-dual")
            and counts("slow-inertial", unavailable=0, reference=502, primary_step=0, doppler_step=0)
            and results["slow-inertial"]["peak_down_error_m"] > .15, "F03/F05 drift blind spots")
    require(results["sender-drift"]["late_copies"] == 390 and counts("sender-drift", held=0) and
            results["receiver-drift"]["late_copies"] == 174 and counts("receiver-drift", held=69) and
            results["receiver-drift"]["first"]["held"] == 211, "F04/F05 clock asymmetry")
    for name, first_full in (("pause-reboot", 223), ("late-task", 229), ("in-flight-copy", 230)):
        require(results[name]["return_frame"] == first_full and counts(name, held=0),
                "F04 interrupted lane recovery")
    require(results["in-flight-copy"]["late_copies"] == 1, "F04 delayed pre-restart copy")
    loss = results["loss-during-climb"]
    require(loss["status"] == "GROUND" and loss["attempts"] == 1528 and
            loss["final"]["applied"] == 1023 and loss["first"]["held"] == 1444 and
            loss["max_abs_height_error_m"] > 6 and loss["first"]["thrust_bound"] == 1039 and
            loss["first"]["allocation_limited"] == 1043 and
            counts("loss-during-climb", limits=0, held=3, allocation_limited=433),
            "F01 loss despite local authority")
    other = results["loss-feedforward"]
    require(other["status"] == "GROUND" and other["attempts"] == loss["attempts"] + 2 and
            counts("loss-feedforward", limits=0, allocation_limited=436) and
            other["first"]["allocation_limited"] == 1044 and
            at("loss-feedforward", 1044)["allocation_limited"] == 7 and
            at("loss-feedforward", 1044)["limits"] == 0 and
            other["final"]["down_mps"] > 2.59 and
            other["max_thrust_step_n"] > loss["max_thrust_step_n"] and
            other["max_hold_frames"] > loss["max_hold_frames"] and
            other["frames"]["tracking_alert"] < loss["frames"]["tracking_alert"],
            "F01/F02 loss with feedforward")
    a, b = results["loss-latched"], results["loss-latched-feedforward"]
    require(counts("loss-latched", limits=0, held=5, allocation_limited=432) and
            counts("loss-latched-feedforward", limits=0, held=5, allocation_limited=437) and
            a["attempts"] == loss["attempts"] - 2 and b["attempts"] == other["attempts"] - 1 and
            a["first"]["thrust_bound"] == 1038 and b["first"]["allocation_limited"] == 1043 and
            at("loss-latched", 1043)["allocation_limited"] == 7 and
            at("loss-latched-feedforward", 1043)["allocation_limited"] == 3 and
            a["max_thrust_step_n"] > b["max_thrust_step_n"] and
            b["final"]["down_mps"] > a["final"]["down_mps"] > 2.5,
            "F01/F02/F04 loss with mid-frame latching")
    if full:
        plain, ff = results["conversion"], results["conversion-feedforward"]
        require(not same_path("conversion", "conversion-latched") and
                counts("conversion-latched", tracking_alert=1017, held=0, allocation_limited=0,
                       thrust_bound=428) and
                results["conversion-latched"]["height_peaks_m"]["conversion"] <
                plain["height_peaks_m"]["conversion"] and
                results["conversion-latched"]["max_thrust_step_n"] > plain["max_thrust_step_n"],
                "F02/F04 latching changes nominal tracking and thrust steps")
        require(same_path("conversion", "conversion-monitor") and
                counts("conversion-monitor", reference=0, unavailable=0, pair_used=0,
                       primary_step=0, doppler_step=0), "F03 nominal monitoring interference")
        require(counts("conversion", tracking_alert=1014, held=0, allocation_limited=0) and
                counts("conversion-feedforward", tracking_alert=0, held=0, allocation_limited=0) and
                min(plain["frames"]["thrust_bound"], ff["frames"]["thrust_bound"]) > 0 and
                climb("conversion-feedforward") < .03 and climb("conversion") > .24 and
                ff["height_peaks_m"]["descent"] < .02 and plain["height_peaks_m"]["descent"] > .16 and
                ff["height_peaks_m"]["conversion"] > plain["height_peaks_m"]["conversion"] and
                ff["max_thrust_step_n"] > plain["max_thrust_step_n"], "F02 feedforward trade")


def assess(folder, row, tools):
    receipt = parse((folder / "receipt.json").read_bytes())
    summary = (folder / "summary.csv").read_bytes()
    case = inputs(row, (folder / "scenario.json").read_bytes(), receipt, summary, tools)
    with (folder / "trace.jsonl").open("rb") as stream:
        result = measure(case, summary, stream, receipt)
    return result, receipt["engine_sha256"]


def review(run, full):
    rows = catalog(full)
    tools = tool_hashes()
    snapshot = validate_run(run, rows)
    results, engines = {}, set()
    for name, row in rows.items():
        try:
            results[name], engine = assess(run / name, row, tools)
        except ReviewError as error:
            raise ReviewError(f"{name} {error}") from error
        except (OSError, ValueError, ArithmeticError, TypeError, AttributeError, LookupError, csv.Error,
                RecursionError, struct.error) as error:
            # Keep raw data, parser diagnostics and host paths out of CI.
            raise ReviewError(f"{name} evidence rejected") from error
        engines.add(engine)
    require(len(engines) == 1, "mixed engine receipts")
    require(snapshot == validate_run(run, rows) and tool_hashes() == tools,
            "review inputs changed")
    compare(results, full)
    return results


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True, help="distributed SIL output root")
    parser.add_argument("--full", action="store_true", help="also check all three conversion missions")
    return parser.parse_args()


if __name__ == "__main__":
    args = arguments()
    try:
        checked = review(args.run, args.full)
    except (ValueError, OSError, KeyError, csv.Error) as exc:
        print("FAIL", str(exc) if isinstance(exc, ReviewError) else type(exc).__name__, file=sys.stderr)
        sys.exit(1)
    print("Reviewed", len(checked), "host cases,", sum(r["attempts"] for r in checked.values()), "frames.")
    for key, result in checked.items():
        if result["status"] == "GROUND":
            print(key, "GROUND at frame", result["attempts"] - 1)
    print("F01-F05 remain OPEN. Additional scenarios are outside this review.")
