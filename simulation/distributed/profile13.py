# SPDX-License-Identifier: GPL-3.0-or-later
"""Bounded, synthetic, frame-indexed scenarios. No addresses or file references."""
import json
import math
import re

SCHEMA = "opentriplex-distributed-1"
DESCENT = ("isolate", "direct", "local", "endpoint")
NOISE = (0, 5, 25, 50)


def lane_index(case, lane):
    """Static experiment selection. No event can switch modes in flight."""
    code = DESCENT.index(case["descent"]) + 1 if "descent" in case else 0
    code |= 8 if case.get("confirm_frames") == 6 else 0
    code |= 16 if "coast_ms" in case else 0
    code |= NOISE.index(case.get("feedback_noise_n", 0)) << 5
    code |= 128 if case.get("evidence_policy") == "windowed" else 0
    mode = 128 if case.get("evidence_policy") in ("integrated", "sustained", "compensated") else 0
    mode |= 64 if case.get("coast_control") else 0
    mode |= 32 if case.get("evidence_policy") in ("sustained", "compensated") else 0
    mode |= 16 if case.get("rate_backup") else 0
    mode |= 8 if case.get("evidence_policy") == "compensated" else 0
    return lane | (code << 8) | mode


PERIOD, RELEASE = 5000, 3200
LANES, ENDS = range(3), range(10)
SIZES = {"imu-drop": "lanes", "monitor-veto": "lanes", "task-late": "lanes",
         "tracker-drop": "lanes", "tracker-bias": "lanes mm",
         "primary-drift": "lanes mmps", "tracker-drift": "lanes mmps",
         "doppler-bias": "lanes mmps",
         "lane-pause": "lanes", "restart": "lanes", "station-loss": "stations",
         "station-cap": "stations thrust_n",
         "path-drop": "lanes path", "receiver-cut": "lanes path receiver",
         "delay": "lanes path receiver extra_us", "down-bias": "lanes mm",
         "lane-drift": "lanes ppm", "receiver-drift": "receiver ppm"}
FIXED = ("frame", "sent", "paused", "reboot", "inhibited", "applied", "held", "different_view",
         "different_source", "off_vector", "rejected", "late", "pending", "limits",
         "revalidated", "reference", "unavailable", "measured", "tracking_alert",
         "allocation_limited", "thrust_bound", "primary_step", "doppler_step", "pair_used",
         "peak_force_residual_n", "peak_moment_residual_nm",
         "height_error_m", "height_m",
         "down_mps", "roll_rad", "pitch_rad", "tilt_rad", "peak_down_error_m", "raw_error_m")
FIELDS = FIXED + tuple(f"{prefix}{i}" for prefix in ("seen", "eligible", "votes", "winner",
                                                     "blocked", "holds", "new_boot") for i in ENDS)
REAL = set(FIXED[-10:])


def require(condition, message):
    if not condition:
        raise ValueError(message)


def unique(items):
    table = dict(items)
    require(len(table) == len(items), "duplicate JSON key")
    return table


def check_int(value, low, high):
    require(type(value) is int and low <= value <= high, f"expected integer [{low}, {high}]")


def exact(obj, fields):
    require(type(obj) is dict and set(obj) == set(fields), "missing or unexpected field")


def vertical_errors(signals, k):
    """Return primary and auxiliary offset pairs in NED metres and m/s.
    Work in integers until conversion. One frame at 1 mm/s spans 1/200 mm.
    A ramp starts at zero and the entire error is removed at its end."""
    p, v, z, w = 0, 0, 0, 0
    for e in signals:
        kind = e["kind"]
        if kind == "down-bias":
            p += 200 * e["mm"]
        elif kind == "primary-drift":
            p += (k - e["start"]) * e["mmps"]
            v += e["mmps"]
        elif kind == "tracker-bias":
            z += 200 * e["mm"]
        elif kind == "tracker-drift":
            z += (k - e["start"]) * e["mmps"]
        elif kind == "doppler-bias":
            w += e["mmps"]
    for distance in (p, z):
        check_int(distance, -2000000, 2000000)
    for rate in (v, w):
        check_int(rate, -1000, 1000)
    return p / 200000, v / 1000, z / 200000, w / 1000


def validate_timeline(events, n):
    # Rates and masks are constant between successive boundaries. Check
    # every interval even if a scenario expects motion to stop earlier.
    times = sorted({0, n} | {e[key] for e in events for key in ("start", "end")})
    tx, rx = [0] * 3, [0] * 10
    paused = 0
    for start, stop in zip(times, times[1:]):
        active = [e for e in events if e["start"] <= start < e["end"]]
        restart, waiting, stations = 0, 0, 0
        delay = {}
        for e in active:
            if e["kind"] in ("station-loss", "station-cap"):
                require(not stations & e["stations"], "overlapping station events")
                stations |= e["stations"]
            if e["kind"] == "restart":
                restart |= e["lanes"]
            if e["kind"] == "lane-pause":
                waiting |= e["lanes"]
            if e["kind"] == "receiver-drift":
                rx[e["receiver"]] += (stop - start) * e["ppm"]
            if e["kind"] == "delay":
                for i in LANES:
                    if e["lanes"] & (1 << i):
                        q = e["receiver"], e["path"], i
                        delay[q] = delay.get(q, 100 if e["path"] == "a" else 200) + e["extra_us"]
                        require(delay[q] <= 10200, "combined delay exceeds model range")
        require(not waiting & restart, "restart overlaps a lane suspension")
        for i in LANES:
            bit = 1 << i
            signals = [e for e in active if e.get("lanes", 0) & bit]
            # Each offset is affine between event boundaries. Check both
            # ends, including frames beyond an expected early termination.
            vertical_errors(signals, start)
            vertical_errors(signals, stop - 1)
            if (restart | (paused & ~waiting)) & bit:
                tx[i] = 0
            if not waiting & bit:
                tx[i] += (stop - start) * sum(e.get("ppm", 0) for e in signals)
        require(all(abs(t) <= 200000 for t in tx + rx), "combined drift exceeds model range")
        paused = waiting


def load(data):
    require(len(data) <= 131072, "scenario exceeds 128 KiB")
    case = json.loads(data.decode("utf-8"), object_pairs_hook=unique)
    require(type(case) is dict, "expected JSON object")
    case.setdefault("gap_policy", "strict")
    case.setdefault("height_check", False)
    case.setdefault("rate_guard", False)
    case.setdefault("inertial_guard", False)
    case.setdefault("dual_window", False)
    case.setdefault("climb_feedforward", False)
    fields = ("schema", "id", "frames", "events", "expect", "gap_policy",
              "height_check", "climb_feedforward", "rate_guard", "inertial_guard", "dual_window")
    if "thrust_tau_ms" in case:
        check_int(case["thrust_tau_ms"], 45, 250)
        fields += ("thrust_tau_ms",)
    if "feedback_noise_n" in case:
        check_int(case["feedback_noise_n"], 5, 50)
        require(case["feedback_noise_n"] in NOISE, "unsupported readback noise")
        fields += ("feedback_noise_n",)
    if "descent" in case:
        require(case["descent"] in DESCENT, "unsupported descent experiment")
        fields += ("descent",)
        if "evidence_policy" in case:
            require(case["evidence_policy"] in ("sample", "windowed", "integrated", "sustained",
                                                "compensated") and
                    (case["evidence_policy"] not in ("integrated", "sustained", "compensated")
                     or case.get("confirm_frames") == 6),
                    "unsupported diagnostic evidence policy")
            fields += ("evidence_policy",)
        if "confirm_frames" in case:
            check_int(case["confirm_frames"], 3, 6)
            require(case["confirm_frames"] in (3, 6), "unsupported confirmation window")
            fields += ("confirm_frames",)
        if "coast_ms" in case:
            check_int(case["coast_ms"], 500, 500)
            require(case["descent"] != "isolate" and case["dual_window"] is True,
                    "short extrapolation requires dual-window navigation and active descent")
            fields += ("coast_ms",)
            if "coast_control" in case:
                require(type(case["coast_control"]) is bool, "invalid extrapolation policy")
                fields += ("coast_control",)
            if "rate_backup" in case:
                require(type(case["rate_backup"]) is bool and case.get("coast_control") is True,
                        "rate backup requires the local height constraint")
                fields += ("rate_backup",)
    if "latch_us" in case:
        # Physical microseconds from the common sampling boundary. This
        # optional clock is independent of the drifted packet timestamps.
        check_int(case["latch_us"], RELEASE, PERIOD - 1)
        fields += ("latch_us",)
    exact(case, fields)
    require(type(case["climb_feedforward"]) is bool, "unknown climb profile")
    require(case["gap_policy"] in ("strict", "one-frame", "two-clean") and
            (case["gap_policy"] != "two-clean" or "latch_us" in case) and
            type(case["height_check"]) is bool, "unknown revalidation or height policy")
    require(type(case["rate_guard"]) is bool and (not case["rate_guard"] or case["height_check"]),
            "rate guard requires height checking")
    require(type(case["inertial_guard"]) is bool and (not case["inertial_guard"] or case["rate_guard"]),
            "inertial guard requires the rate guard")
    require(type(case["dual_window"]) is bool and (not case["dual_window"] or case["inertial_guard"]),
            "dual windows require the inertial guard")
    require(case["schema"] == SCHEMA, "unknown schema")
    name = case["id"]
    require(isinstance(name, str) and re.fullmatch(r"[a-z0-9][a-z0-9-]{0,47}", name)
            and not re.fullmatch(r"con|prn|aux|nul|com[1-9]|lpt[1-9]", name), "invalid id")
    n = case["frames"]
    check_int(n, 1, 27600)
    events = case["events"]
    require(type(events) is list and len(events) <= 128, "invalid events")
    for event in events:
        require(isinstance(event, dict) and type(event.get("kind")) is str and
                event["kind"] in SIZES, "unknown event kind")
        kind = event["kind"]
        if kind in ("tracker-drop", "tracker-bias", "tracker-drift", "doppler-bias"):
            require(case["height_check"], "auxiliary reference not enabled")
        exact(event, ["kind", "start", "end", *SIZES[kind].split()])
        check_int(event["start"], 0, n - 1)
        check_int(event["end"], event["start"] + 1, n)
        if kind == "restart":
            require(event["end"] == event["start"] + 1, "restart must last one tick")
        if "path" in event:
            require(event["path"] in ("a", "b"), "invalid path")
        for field, low, high in (("lanes", 1, 7), ("receiver", 0, 9), ("stations", 1, 63),
                                 ("thrust_n", 1, 6999),
                                 ("extra_us", 1, 10000), ("mm", -10000, 10000),
                                 ("ppm", -10000, 10000), ("mmps", -1000, 1000)):
            if field in event:
                check_int(event[field], low, high)
    validate_timeline(events, n)
    expected = case["expect"]
    exact(expected, ("status", "attempts", "checkpoints"))
    check_int(expected["attempts"], 1, n)
    require(expected["status"] in ("HORIZON", "GROUND", "NUMERIC") and
            (expected["status"] != "HORIZON" or expected["attempts"] == n), "invalid outcome")
    points = expected["checkpoints"]
    require(type(points) is list and 1 <= len(points) <= 128, "invalid checkpoints")
    touched = set()
    for point in points:
        exact(point, ("frame", "check"))
        k = point["frame"]
        check_int(k, 0, expected["attempts"] - 1)
        require(k not in touched, "duplicate checkpoint")
        touched.add(k)
        fields = point["check"]
        require(isinstance(fields, dict) and fields and set(fields) <= set(FIELDS[1:]),
                "unknown checkpoint field")
        for key, value in fields.items():
            if key in REAL:
                require(isinstance(value, list) and len(value) == 2 and
                        all(type(x) in (float, int) and -1e6 <= x <= 1e6 and math.isfinite(x)
                            for x in value) and value[0] <= value[1], "expected bounded interval")
            else:
                check_int(value, 0, 27600)
    return case


class Stimulus:
    """Offsets are accumulated in ns. Drift at k changes the clock at k+1."""
    def __init__(self, case):
        self.events = case["events"]
        self.tx_ns = [0] * 3
        self.rx_ns = [0] * 10
        self.paused = 0

    def frame(self, k):
        active = [e for e in self.events if e["start"] <= k < e["end"]]

        def mask(kind):
            result = 0
            for event in active:
                if event["kind"] == kind:
                    result |= event.get("lanes", event.get("stations", 0))
            return result

        paused = mask("lane-pause")
        require(not paused & mask("restart"), "cannot reboot a suspended lane")
        start = mask("restart") | (self.paused & ~paused)
        self.paused = paused
        flags = []
        bias = []
        tx = []
        for i in LANES:
            bit = 1 << i
            if start & bit:
                self.tx_ns[i] = 0
            flags.append(sum(1 << shift for shift, kind in enumerate(
                ("imu-drop", "monitor-veto", "task-late")) if mask(kind) & bit)
                | (16 if mask("tracker-drop") & bit else 0))
            bias.append(vertical_errors((e for e in active if e.get("lanes", 0) & bit), k))
            tx.append(self.tx_ns[i] // 1000)
            if not paused & bit:
                self.tx_ns[i] += 5 * sum(e["ppm"] for e in active
                                          if e["kind"] == "lane-drift" and e["lanes"] & bit)
        rx = [ns // 1000 for ns in self.rx_ns]
        caps = [7000] * 6
        for e in active:
            if e["kind"] == "station-cap":
                for j in range(6):
                    if e["stations"] & (1 << j):
                        caps[j] = e["thrust_n"]
            if e["kind"] == "receiver-drift":
                self.rx_ns[e["receiver"]] += 5 * e["ppm"]
        require(all(abs(ns) <= 1000000 for ns in self.tx_ns + self.rx_ns),
                "clock excursion exceeds 1 ms")
        return dict(paused=paused, start=start, flags=flags, bias=bias, tx=tx, rx=rx,
                    failed=mask("station-loss"), caps=caps, routes=[e for e in active if "path" in e])
