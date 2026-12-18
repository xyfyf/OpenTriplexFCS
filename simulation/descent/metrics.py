# SPDX-License-Identifier: GPL-3.0-or-later
"""Stream one distributed case after run.py has verified its full receipt.

All frame counts include the terminal attempt, even NUMERIC. A thrust step
compares successive samples, with no invented frame before frame 0. For a
sender, compare its active publication to its last publication in the same
boot, retaining the anchor across gaps. Holds retain a station's last source.
The healthy set excludes every station lost or capped anywhere in the scenario.
Diagnostic activations, wrong-station counts and coast substitutions are
observable only on transmitted proposals. Continued activation after a
temporary loss clears is not counted as diagnosis of a different station.
"""
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "distributed"), str(HERE.parent)]
try:
    from ballot import decode
    from profile13 import PERIOD, require, unique
    import records
finally:
    del sys.path[:2]

LANES = range(3)
STATIONS = range(6)
ANGLES = ("roll", "pitch", "yaw")
LIMITS = (*ANGLES, "alpha", "down_speed")
AXES = ("force", "roll", "pitch", "yaw")
RESIDUAL = ("peak_force_residual_n", "peak_roll_residual_nm",
            "peak_pitch_residual_nm", "peak_yaw_residual_nm")
DIAG = tuple(f"lane{i}_{key}" for i in LANES for key in
             ("confirm_frame", "station_mask", "target_down_mps", "coast_frame"))
DIAG_COUNTS = tuple(f"lane{i}_{key}" for i in LANES for key in
                    ("confirmations", "wrong_station_frames"))
STEPS = ("peak_lane_healthy_step_n", "peak_request_healthy_step_n",
         "peak_request_step_n", "peak_actual_healthy_step_n")
CROSSING = ("crossing_s", "down_mps", "horizontal_mps")
FIELDS = (
    "attempts", "steps", *CROSSING, *(f"peak_abs_{key}_rad" for key in ANGLES),
    "limits_frames", *(f"{key}_limit_frames" for key in LIMITS), "held_frames",
    "off_vector_frames", "allocation_limited_frames", *RESIDUAL,
    *(f"{key}_residual_frames" for key in AXES), *DIAG, *DIAG_COUNTS,
    "healthy_mask", "source_switch_frames", "source_switches", *STEPS,
    "switch_over_800_n_station_frames", "clipped_station_frames",
    *(f"station{i}_clipped_frames" for i in STATIONS),
)
STATUS = {"GROUND": 2, "NUMERIC": 3, "HORIZON": 4}
FILES = ("trace.jsonl", "summary.csv")
PLANE = .75
DT = PERIOD / 1_000_000


def healthy_mask(case):
    """Constant evaluation mask, including temporary and future losses."""
    mask = 63
    for event in case["events"]:
        if event["kind"] in ("station-loss", "station-cap"):
            lost = event["stations"]
            require(type(lost) is int and 1 <= lost <= 63, "bad station mask")
            mask &= ~lost
    return mask


def _numbers(values):
    require(all(type(v) in (int, float) and math.isfinite(v) for v in values),
            "nonfinite metric input")


def _step(stats, key, old, new, indices):
    if old is not None and indices:
        peak = max(abs(new[j] - old[j]) for j in indices)
        stats[key] = max(peak, stats[key] or 0.)


def _motion(stats, item, row, prior, code):
    p = item["plant"]
    k = item["frame"]
    require(len(p) == 39 and all(type(v) is int for v in p[:3]) and
            p[0] == k + int(code != 3) and p[1] == code and 0 <= p[2] <= 31,
            "motion step mismatch")
    _numbers(p[3:])
    require(int(row["limits"]) == p[2] and float(row["height_m"]) == -p[5] and
            float(row["down_mps"]) == p[8] and float(row["roll_rad"]) == p[36] and
            float(row["pitch_rad"]) == p[37], "motion summary mismatch")
    stats["steps"] = p[0]
    stats["limits_frames"] += int(bool(p[2]))
    for j, name in enumerate(LIMITS):
        stats[name + "_limit_frames"] += (p[2] >> j) & 1
    for j, name in enumerate(ANGLES):
        key = "peak_abs_" + name + "_rad"
        stats[key] = max(stats[key], abs(p[36+j]))
    if code == 3:
        require(prior is None or p[2:] == prior[2:], "committed numerical failure")
    elif code == 2:
        z = prior[5] if prior else 0.
        require(z < PLANE <= p[5], "missing crossing")
        f = (PLANE-z)/(p[5]-z)
        before = prior[6:9] if prior else (0., 0., 0.)
        vx, vy, vz = (a + f*(b-a) for a, b in zip(before, p[6:9]))
        stats["crossing_s"] = (k+f)*DT
        stats["down_mps"] = vz
        stats["horizontal_mps"] = math.hypot(vx, vy)
    else:
        require(p[5] < PLANE, "missed crossing")


@dataclass
class _Sender:
    generation: int = 1
    previous: tuple | None = None
    active: int = 0


def _proposals(stats, item, row, case, lanes, healthy):
    k = item["frame"]
    mode = case.get("descent")
    detail = item.get("descent", [None]*3)
    coast = item.get("coast")
    require(all(len(item[key]) == 3 for key in ("status", "wire", "allocation"))
            and len(detail) == 3 and ("coast_ms" in case) == (coast is not None)
            and (coast is None or len(coast) == 3), "sender count")
    reboot = int(row["reboot"])
    require(0 <= reboot <= 7, "bad restart mask")
    offers = {}
    exceeded = limited = 0
    peaks = [0.]*4
    for i in LANES:
        if reboot & (1 << i):
            lanes[i] = _Sender(lanes[i].generation + 1)
        lane = lanes[i]
        used = coast[i][2] if coast is not None else 0
        require(type(used) is int and used in (0, 1), "bad coast indication")
        alloc = item["allocation"][i]
        diag = detail[i]
        wire = item["wire"][i]
        if item["status"][i]:
            require(wire == "" and alloc is None and diag is None and not used, "unpublished data")
            continue
        command = decode(wire, i, lane.generation, k)[15:]
        offers[i] = command
        require(len(alloc) == 9 and type(alloc[0]) is int, "bad allocation")
        _numbers(alloc[1:])
        flags = 0
        for j, residual in enumerate(alloc[5:9]):
            peaks[j] = max(peaks[j], abs(residual))
            if abs(residual) > (50. if j == 3 else 150.):
                flags |= 1 << j
        require(alloc[0] == flags, "allocation residual flag mismatch")
        exceeded |= flags
        limited |= int(bool(flags)) << i
        if mode:
            # Future diagnostics may append fields after the original nine.
            require(len(diag) >= 9 and type(diag[2]) is int and diag[2] in (0, 1, 8),
                    "bad descent evidence")
            _numbers(diag[:9])
            require(not used or diag[2], "coast substitution without confirmation")
            if used and stats[f"lane{i}_coast_frame"] is None:
                stats[f"lane{i}_coast_frame"] = k
            if diag[2]:
                stats[f"lane{i}_confirmations"] += int(not lane.active)
                stats[f"lane{i}_wrong_station_frames"] += int(bool(diag[2] & stats["healthy_mask"]))
                if stats[f"lane{i}_confirm_frame"] is None:
                    stats[f"lane{i}_confirm_frame"] = k
                    stats[f"lane{i}_station_mask"] = diag[2]
                    if mode != "isolate":
                        stats[f"lane{i}_target_down_mps"] = diag[8]
                _step(stats, STEPS[0], lane.previous, command, healthy)
            lane.active = diag[2]
        lane.previous = command
    require(int(row["sent"]) == sum(1 << i for i in offers) and
            int(row["allocation_limited"]) == limited and
            float(row["peak_force_residual_n"]) == peaks[0] and
            float(row["peak_moment_residual_nm"]) == max(peaks[1:]),
            "proposal summary mismatch")
    stats["allocation_limited_frames"] += int(bool(limited))
    for j, key in enumerate(RESIDUAL):
        stats[key] = max(stats[key], peaks[j])
        stats[AXES[j] + "_residual_frames"] += (exceeded >> j) & 1
    return offers


def _receivers(stats, item, row, offers, prior, winners):
    command, ends = item["command"], item["end"]
    require(len(command) == 16 and len(ends) == 10, "bad receiver count")
    _numbers(command)
    applied = switches = 0
    for j, end in enumerate(ends):
        require(len(end) == 15 and type(end[2]) is int and type(end[3]) is int and
                int(row[f"votes{j}"]) == end[2] and int(row[f"winner{j}"]) == end[3],
                "ballot summary mismatch")
        votes, winner = end[2:4]
        require(command[j if j < 6 else j+6] == end[13] and
                (j >= 6 or command[j+6] == end[14]), "wrong request")
        if not votes:
            require(winner == 3, "winner on hold")
            continue
        require(winner in offers, "missing selected proposal")
        applied |= 1 << j
        if j >= 6:
            continue
        if winners[j] is not None and winners[j] != winner:
            switches += 1
            # Use the same binary64 endpoints as the receiver. Subtraction
            # followed by abs() can round a step on the boundary above 800.
            if not prior[j]-800. <= command[j] <= prior[j]+800.:
                stats["switch_over_800_n_station_frames"] += 1
        winners[j] = winner
        if command[j] != offers[winner][j]:
            stats["clipped_station_frames"] += 1
            stats[f"station{j}_clipped_frames"] += 1
    held = applied ^ 1023
    off = int(bool(offers) and tuple(command) not in offers.values())
    require(int(row["applied"]) == applied and int(row["held"]) == held and
            int(row["off_vector"]) == off, "receiver summary mismatch")
    stats["held_frames"] += int(bool(held))
    stats["off_vector_frames"] += off
    stats["source_switches"] += switches
    stats["source_switch_frames"] += int(bool(switches))


def _line(stream):
    line = stream.readline(32769)
    require(0 < len(line) <= 32768 and line.endswith(b"\n"), "truncated or oversized row")
    return line


def _csv(stream):
    return next(csv.reader([_line(stream).decode("ascii")], strict=True))


def _measure(trace, summary, case, observe=None):
    attempts = case["expect"]["attempts"]
    terminal = STATUS[case["expect"]["status"]]
    mode = case.get("descent")
    require(type(attempts) is int and 1 <= attempts <= case["frames"] <= 27600 and
            (terminal != 4 or attempts == case["frames"]) and
            mode in (None, "isolate", "direct", "local", "endpoint"), "invalid scenario")
    stats = dict.fromkeys(FIELDS, 0)
    stats.update(dict.fromkeys((*CROSSING, *STEPS, *DIAG)))
    stats["healthy_mask"] = healthy_mask(case)
    healthy = tuple(i for i in STATIONS if stats["healthy_mask"] & (1 << i))
    header = _csv(summary)
    require(len(set(header)) == len(header), "duplicate summary column")
    lanes = [_Sender() for _ in LANES]
    winners = [None]*6
    prior = request = None
    for k in range(attempts):
        item = json.loads(_line(trace), object_pairs_hook=unique)
        row = dict(zip(header, _csv(summary), strict=True))
        require(type(item["frame"]) is int and item["frame"] == k == int(row["frame"]),
                "noncontiguous frames")
        code = terminal if k+1 == attempts else 1
        _motion(stats, item, row, prior, code)
        offers = _proposals(stats, item, row, case, lanes, healthy)
        _receivers(stats, item, row, offers, request, winners)
        if observe is not None:
            observe(item, row, prior, request)
        _step(stats, STEPS[1], request, item["command"], healthy)
        _step(stats, STEPS[2], request, item["command"], STATIONS)
        if prior is not None and code != 3:
            _step(stats, STEPS[3], prior[19:25], item["plant"][19:25], healthy)
        request = item["command"]
        prior = item["plant"]
        stats["attempts"] += 1
    require(not trace.read(1) and not summary.read(1), "extra metric rows")
    _numbers(v for v in stats.values() if v is not None)
    return stats


def measure(folder, case, observe=None):
    """Read verified trace.jsonl and summary.csv. Return only FIELDS, never local paths."""
    try:
        folder = Path(folder)
        before = records.validate_case(folder, FILES)
        require(all((folder / name).lstat().st_nlink == 1 for name in FILES),
                "linked metric input")
        with (folder / FILES[0]).open("rb") as trace, (folder / FILES[1]).open("rb") as summary:
            result = _measure(trace, summary, case, observe)
        require(before == records.validate_case(folder, FILES), "metric input changed")
        return result
    except (OSError, ValueError, TypeError, IndexError, KeyError, ArithmeticError, csv.Error,
            RecursionError, StopIteration):
        raise ValueError("invalid or inconsistent descent evidence") from None
