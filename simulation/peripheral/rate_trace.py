# SPDX-License-Identifier: GPL-3.0-or-later
"""Reconstruct rate inputs after local audit and compare the host's use separately."""

import hashlib
import json
import math
import sys

from rate_cases import Sample
from r5f_trace import FIELDS, audited
from receiver_trace import SIM, check, lines, records, unique

sys.path.insert(0, str(SIM / "distributed"))
try:
    from audit import vertical_instruments
finally:
    del sys.path[0]


EVENTS = {"station-loss", "restart", "imu-drop", "monitor-veto", "task-late", "tracker-drop",
          "down-bias", "primary-drift", "doppler-bias", "tracker-bias", "tracker-drift"}
REQUIRED = ("height_check", "rate_guard", "inertial_guard", "dual_window", "coast_control", "rate_backup")


def supported(case, name):
    check(case["id"] == name and set(case) <= FIELDS and case.get("descent") == "endpoint"
          and case["gap_policy"] == "strict" and case.get("coast_ms") == 500
          and case.get("evidence_policy", "sample") in ("sample", "windowed", "integrated", "sustained")
          and all(case.get(n) is True for n in REQUIRED)
          and all(e["kind"] in EVENTS for e in case["events"]), "unsupported rate trace")


def observation(k, i, row, previous, local, epoch, tick):
    """The host's rate vector and sent packet never supply ARM inputs."""
    code = row["status"][i]
    check(code in (0, 1, 2, 3), "unsupported rate lane status")
    quality, accel = row["inertial"][i]
    down, speed = (previous[5], previous[8]) if previous else (0., 0.)
    _, primary, tracker, doppler = vertical_instruments(k, local, down, speed, *row["nav_down"][i])
    tracker_valid = not any(e["kind"] == "tracker-drop" for e in local)
    fresh = code in (0, 2, 3) and epoch == 1 and bool(quality & 8) and tracker_valid
    trusted = row["height_source"][i] == 0 and quality == 8
    return Sample(tick, fresh, trusted, primary, doppler, tracker, accel)


def compare(i, row, reply):
    # Worker telemetry is a separate observation. Only a sent proposal
    # with an active diagnosis can report actual use of an eligible output.
    vector = row["rate_backup"][i]
    check(type(vector) is list and len(vector) == 9 and all(type(x) is int for x in vector[:7])
          and all(type(x) is float and math.isfinite(x) for x in vector[7:]), "invalid host rate vector")
    check(tuple(vector[:4] + vector[5:7]) == reply.flags, "ARM and host rate decisions disagree")
    eligible = reply.ready and row["height_source"][i] == 2
    used = eligible and row["status"][i] == 0 and row["descent"][i][2] != 0
    check(vector[4] == int(used), "host rate use mismatch")
    check((reply.anchored or vector[7] == 0.) and (reply.age or vector[8] == 0.), "inactive host rate")
    error = max(abs(reply.integrated-vector[7]), abs(reply.output-vector[8]))
    check(error <= 1e-10, "ARM and host rates disagree")
    return vector[4], error


def replay_trace(folder, new_lane):
    before, case, hashes, count, path = audited(folder, supported)
    lanes = [new_lane() for _ in range(3)]
    previous, max_error = None, 0.
    digest = hashlib.sha256()
    tick, epoch = [0]*3, [1]*3
    usage = [dict(ready_count=0, recorded_used_count=0, ready_but_unused_count=0, first_ready=None,
                  first_used=None, refusals=0, recoveries=0, max_age=0) for _ in lanes]
    with path.open("rb") as stream:
        for k, line in enumerate(lines(stream, count)):
            digest.update(line)
            row = json.loads(line, object_pairs_hook=unique)
            active = [e for e in case["events"] if e["start"] <= k < e["end"]]
            for i, lane in enumerate(lanes):
                events = [e for e in active if e.get("lanes", 0) & (1 << i)]
                if any(e["kind"] == "restart" for e in events):
                    tick[i], epoch[i] = 0, epoch[i]+1
                sample = observation(k, i, row, previous, events, epoch[i], tick[i])
                reply = lane.step(sample)
                tick[i] += 1
                used, error = compare(i, row, reply)
                max_error = max(error, max_error)
                stats = usage[i]
                if reply.ready and stats["first_ready"] is None:
                    stats["first_ready"] = k
                if used and stats["first_used"] is None:
                    stats["first_used"] = k
                stats["ready_count"] += reply.ready
                stats["recorded_used_count"] += used
                stats["ready_but_unused_count"] += reply.ready-used
                stats["refusals"] += reply.refusal
                stats["recoveries"] += reply.recovered
                stats["max_age"] = max(stats["max_age"], reply.age)
            previous = row["plant"]
    check(digest.hexdigest() == hashes["trace.jsonl"] and records.validate_case(folder) == before,
          "rate trace changed during replay")
    totals = {key: sum(s[key] for s in usage) for key in
              ("ready_count", "recorded_used_count", "ready_but_unused_count", "refusals", "recoveries")}
    reports = [dict(**lane.summary(), **usage[i]) for i, lane in enumerate(lanes)]
    return dict(id=case["id"], frames=count, lanes=reports, max_error=max_error,
                input_sha256=hashes, **totals)
