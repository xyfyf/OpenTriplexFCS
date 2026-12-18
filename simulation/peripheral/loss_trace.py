# SPDX-License-Identifier: GPL-3.0-or-later
"""Audit a bounded SIL trace and replay each lane's committed loss evidence on ARM."""

from collections import Counter
import hashlib
import json
import math
import sys

from loss_cases import MODES, NO_TRIAL, PUBLISHED, Sample, Witness
from r5f_trace import FIELDS, RECEIPT, audited, file_hash, source as checked_source, tool_hashes
from receiver_trace import SIM, check, lines, records, unique

sys.path.insert(0, str(SIM / "distributed"))
try:
    from audit import vertical_instruments
    from ballot import decode
    from descent_check import _feedback
finally:
    del sys.path[0]


EVENTS = {"station-loss", "station-cap", "restart", "imu-drop", "down-bias", "tracker-drop"}


def supported(case, name):
    mode = case.get("evidence_policy", "sample")
    direct = mode == "compensated" or any(e["kind"] == "station-cap" for e in case["events"])
    check(case["id"] == name and case.get("descent") == "endpoint" and case["gap_policy"] == "strict"
          and set(case) <= FIELDS and case.get("rate_backup", False) is False
          and mode in MODES and (mode not in MODES[2:] or case.get("confirm_frames") == 6)
          and (not direct or case.get("inertial_guard") is True)
          and all(e["kind"] in EVENTS for e in case["events"]), "unsupported loss trace")


def source(folder):
    return checked_source(folder, supported)


def compare(reply, evidence, coast):
    """Integer flags and structural zeros are exact. Bound computed differences."""
    actual = reply.evidence
    if evidence is None:
        check(not reply.samples and not reply.count and not reply.cursor and not any(actual[:2])
              and not any(actual[3:8]), "invalid interrupted evidence")
        error = 0.
    else:
        check(actual[:5] == tuple(evidence[:5]), "loss flags or acceleration mismatch")
        error = 0.
        for i, live in enumerate((actual[3], actual[0], actual[0], actual[2]), 5):
            if not live:
                check(actual[i] == 0., "unexpected inactive evidence")
            error = max(error, abs(actual[i] - evidence[i]))
    check(reply.coast[:3] == tuple(coast[:3]), "extrapolation flags mismatch")
    if not coast[0]:
        check(reply.coast[3:] == (0., 0.), "invalid retained extrapolation")
    error = max(error, *(abs(a - b) for a, b in zip(reply.coast[3:], coast[3:])))
    check(error <= 1e-10, "ARM loss evidence mismatch")
    return error


def observation(k, i, row, case, previous, events, epoch, tick, counts):
    status = row["status"][i]
    check(status in (0, 1, 2), "unsupported lane status")
    quality, accel = row["inertial"][i]
    fresh = bool(quality & 8)
    inertial = fresh
    packet = [0.] * 31
    if not status:
        packet = decode(row["wire"][i], i, epoch, k)
        if fresh:
            counts["inertial"] += 1
        elif case.get("inertial_guard"):
            # A guarded sample with no valid acceleration cannot be
            # repaired by reading the detector's own telemetry.
            counts["invalid_inertial"] += 1
        else:
            # Without the inertial guard the local acceleration is only
            # exposed in published evidence. Its acquisition is not tested.
            inertial, accel = row["descent"][i][3:5]
            counts["evidence"] += 1
    else:
        # No measured offer for a failed control or missing sensor.
        # Interrupt the committed history without inventing trial evidence.
        counts["sensor" if status == 1 else "control"] += 1
    # The observer reconstructs local encoders before the ARM call. No
    # current plant state, receiver command, cap or injected loss is passed.
    down = velocity = 0.
    if "coast_ms" in case:
        p, v = (previous[5], previous[8]) if previous else (0., 0.)
        _, _, down, velocity = vertical_instruments(k, events, p, v, *row["nav_down"][i])
    thrust = _feedback(previous, i, tick, case.get("feedback_noise_n", 0))[0]
    tilt = tuple(min(math.pi / 2., math.floor(20000. * a + .5) / 20000.)
                 for a in previous[25:31]) if previous else (0.,) * 6
    return Sample(boot=(3 if "coast_ms" in case else 1) if tick == 0 else 0,
                  outcome=NO_TRIAL if status else PUBLISHED, confirm=case.get("confirm_frames", 3),
                  mode=case.get("evidence_policy", "sample"), fresh=fresh and epoch == 1,
                  paired=row["height_source"][i] != 2, inertial=bool(inertial), accel=accel,
                  down=down, velocity=velocity, nav_down=packet[2], nav_velocity=packet[5],
                  rate=packet[10], speed=packet[14], q=tuple(packet[6:10]), thrust=thrust,
                  tilt=tilt, sent=tuple(packet[15:21]))


def replay_trace(folder, new_lane):
    before, case, hashes, count, path = audited(folder, supported)
    lanes = [new_lane() for _ in range(3)]
    witnesses = [Witness() for _ in lanes]
    counts = Counter()
    trace = hashlib.sha256()
    previous, max_error = None, 0.
    tick, epoch, ages = [0] * 3, [1] * 3, [0] * 3
    publications = [0] * 3
    confirmed, expired = [], []
    with path.open("rb") as stream:
        for k, line in enumerate(lines(stream, count)):
            trace.update(line)
            row = json.loads(line, object_pairs_hook=unique)
            active = [e for e in case["events"] if e["start"] <= k < e["end"]]
            for i, lane in enumerate(lanes):
                events = [e for e in active if e.get("lanes", 0) & (1 << i)]
                if any(e["kind"] == "restart" for e in events):
                    tick[i], epoch[i], ages[i] = 0, epoch[i] + 1, 0
                sample = observation(k, i, row, case, previous, events, epoch[i], tick[i], counts)
                reply = lane.step(sample)
                # Also verify state that a trace omits during interruptions,
                # including the retained diagnosis and publication anchors.
                witnesses[i].verify(sample, reply)
                publications[i] += int(sample.outcome == PUBLISHED)
                tick[i] += 1
                coast = row["coast"][i] if "coast_ms" in case else (0,) * 5
                max_error = max(max_error, compare(reply, row["descent"][i], coast))
                if reply.evidence[2] and reply.evidence[1]:
                    confirmed.append(dict(frame=k, lane=i, mask=reply.evidence[2],
                                          reference_mps=reply.evidence[8], age=reply.coast[1],
                                          used=bool(reply.coast[2])))
                if ages[i] == 100 and not reply.coast[0]:
                    expired.append((k, i))
                ages[i] = reply.coast[1]
            previous = row["plant"]
    check(trace.hexdigest() == hashes["trace.jsonl"] and records.validate_case(folder) == before,
          "loss trace changed during replay")
    return dict(id=case["id"], frames=count, mode=case.get("evidence_policy", "sample"),
                lanes=[dict(**lane.summary(), six_station_publications=publications[i])
                       for i, lane in enumerate(lanes)], observations=dict(counts),
                interrupted=counts["sensor"] + counts["control"], max_error=max_error,
                confirmed=confirmed, expired=expired, input_sha256=hashes)
