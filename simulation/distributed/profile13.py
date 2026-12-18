# SPDX-License-Identifier: GPL-3.0-or-later
"""Bounded, synthetic, frame-indexed scenarios. No addresses or file references."""
import json
import math
import re

SCHEMA = "opentriplex-distributed-1"
PERIOD, RELEASE = 5000, 3200
LANES, ENDS = range(3), range(10)
SIZES = {"imu-drop": "lanes", "monitor-veto": "lanes", "task-late": "lanes",
         "tracker-drop": "lanes",
         "lane-pause": "lanes", "restart": "lanes", "station-loss": "stations",
         "path-drop": "lanes path", "receiver-cut": "lanes path receiver",
         "delay": "lanes path receiver extra_us", "down-bias": "lanes mm",
         "lane-drift": "lanes ppm", "receiver-drift": "receiver ppm"}
FIXED = ("frame", "sent", "paused", "reboot", "inhibited", "applied", "held", "different_view",
         "different_source", "off_vector", "rejected", "late", "pending", "limits",
         "revalidated", "reference", "unavailable", "measured", "tracking_alert",
         "allocation_limited", "thrust_bound", "peak_force_residual_n", "peak_moment_residual_nm",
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


def validate_timeline(events, n):
    # Rates and masks are constant between successive boundaries. Check
    # every interval even if a scenario expects motion to stop earlier.
    times = sorted({0, n} | {e[key] for e in events for key in ("start", "end")})
    tx, rx = [0] * 3, [0] * 10
    paused = 0
    for start, stop in zip(times, times[1:]):
        active = [e for e in events if e["start"] <= start < e["end"]]
        restart, waiting = 0, 0
        delay = {}
        for e in active:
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
            check_int(sum(e.get("mm", 0) for e in signals), -10000, 10000)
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
    case.setdefault("climb_feedforward", False)
    exact(case, ("schema", "id", "frames", "events", "expect", "gap_policy",
                 "height_check", "climb_feedforward"))
    require(type(case["climb_feedforward"]) is bool, "unknown climb profile")
    require(case["gap_policy"] in ("strict", "one-frame") and
            type(case["height_check"]) is bool, "unknown revalidation or height policy")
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
        require(kind != "tracker-drop" or case["height_check"], "tracker not enabled")
        exact(event, ["kind", "start", "end", *SIZES[kind].split()])
        check_int(event["start"], 0, n - 1)
        check_int(event["end"], event["start"] + 1, n)
        if kind == "restart":
            require(event["end"] == event["start"] + 1, "restart must last one tick")
        if "path" in event:
            require(event["path"] in ("a", "b"), "invalid path")
        for field, low, high in (("lanes", 1, 7), ("receiver", 0, 9), ("stations", 1, 63),
                                 ("extra_us", 1, 10000), ("mm", -10000, 10000),
                                 ("ppm", -10000, 10000)):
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
            mm = sum(e["mm"] for e in active if e["kind"] == "down-bias" and e["lanes"] & bit)
            check_int(mm, -10000, 10000)
            bias.append(mm / 1000)
            tx.append(self.tx_ns[i] // 1000)
            if not paused & bit:
                self.tx_ns[i] += 5 * sum(e["ppm"] for e in active
                                          if e["kind"] == "lane-drift" and e["lanes"] & bit)
        rx = [ns // 1000 for ns in self.rx_ns]
        for e in active:
            if e["kind"] == "receiver-drift":
                self.rx_ns[e["receiver"]] += 5 * e["ppm"]
        require(all(abs(ns) <= 1000000 for ns in self.tx_ns + self.rx_ns),
                "clock excursion exceeds 1 ms")
        return dict(paused=paused, start=start, flags=flags, bias=bias, tx=tx, rx=rx,
                    failed=mask("station-loss"), routes=[e for e in active if "path" in e])
