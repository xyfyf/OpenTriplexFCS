# SPDX-License-Identifier: GPL-3.0-or-later
"""Translate the reviewed regression matrix to the normal distributed SIL schema."""
import csv
from dataclasses import dataclass
import json
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
DISTRIBUTED = HERE.parent / "distributed"
sys.path.insert(0, str(DISTRIBUTED))
try:
    from profile13 import SCHEMA, load, require
finally:
    sys.path.pop(0)

COLUMNS = ("family id quick frames stations onset duration policy diagnostic confirm noise_n tau_ms "
           "feedforward latch_us gap vertical disturbance terminal attempts first_p1 first_p2 first_p3 "
           "limits holds mixed residuals").split()
FAMILIES = ("allocation", "combined", "conversion", "encoder", "onset", "pulse", "reference",
            "rejoin", "response", "scope", "timing")
OUTCOMES = ("limits_frames", "held_frames", "off_vector_frames", "allocation_limited_frames")
CONFIRM = tuple(f"lane{i}_confirm_frame" for i in range(3))


def natural(text):
    require(re.fullmatch(r"0|[1-9][0-9]{0,4}", text), "expected unsigned decimal")
    return int(text)


def events(code, n, onset):
    """A second disturbance is independent of the propulsion failure."""
    if code == "-":
        return []
    match = re.fullmatch(r"(boot|imu|pause|veto)-([1-7])-([0-9]+)", code)
    if match:
        kind, mask, start = match.groups()
        k = natural(start)
        event = {"boot": "restart", "imu": "imu-drop", "pause": "lane-pause",
                 "veto": "monitor-veto"}[kind]
        return [dict(kind=event, start=k, end=k+(2 if kind == "pause" else 1), lanes=int(mask))]
    result = [dict(kind="down-bias", start=onset, end=n, lanes=7, mm=6000)]
    if code == "shared":
        result.append(dict(kind="tracker-bias", start=onset, end=n, lanes=7, mm=6000))
    elif code.startswith("gap-") or code == "cold":
        start = onset if code == "cold" else natural(code[4:])
        result.append(dict(kind="tracker-drop", start=start, end=n, lanes=7))
        if code == "cold":
            result.append(dict(kind="restart", start=onset-23, end=onset-22, lanes=1))
    else:
        require(code == "height", "unknown secondary disturbance")
    return result


@dataclass(frozen=True)
class Experiment:
    family: str
    quick: bool
    source: bytes
    case: dict
    expected: dict

    @property
    def name(self):
        return self.case["id"]


def compile_row(row):
    require(len(row) == len(COLUMNS), "unexpected matrix width")
    r = dict(zip(COLUMNS, row))
    require(r["family"] in FAMILIES and r["vertical"] in ("primary", "dual", "coast", "control")
            and r["quick"] in ("0", "1") and r["feedforward"] in ("0", "1"), "bad experiment selector")
    n, mask, onset, span, latch, confirm, noise, tau, attempts = (natural(r[key]) for key in
        "frames stations onset duration latch_us confirm noise_n tau_ms attempts".split())
    require(mask or onset == span == 0, "loss time without a station")
    timeline = []
    if mask:
        timeline.append(dict(kind="station-loss", start=onset, end=onset+span if span else n,
                             stations=mask))
    timeline.extend(events(r["disturbance"], n, onset))
    points = [dict(frame=0, check=dict(sent=7, limits=0))]
    if onset:
        require(onset < attempts, "missing failure onset")
        points.append(dict(frame=onset, check=dict(sent=7)))
    if r["terminal"] == "GROUND" and attempts-1 > onset:
        points.append(dict(frame=attempts-1, check=dict(height_m=[-1., -.75])))
    case = dict(schema=SCHEMA, id=r["id"], frames=n, events=timeline,
                expect=dict(status=r["terminal"], attempts=attempts, checkpoints=points),
                gap_policy=r["gap"], climb_feedforward=r["feedforward"] == "1", thrust_tau_ms=tau)
    if r["policy"] != "off":
        case.update(descent=r["policy"], confirm_frames=confirm, evidence_policy=r["diagnostic"])
    else:
        require(confirm == 3 and r["diagnostic"] == "sample", "unused detection policy")
    if noise:
        case["feedback_noise_n"] = noise
    if latch:
        case["latch_us"] = latch
    if r["vertical"] != "primary":
        case.update(height_check=True, rate_guard=True, inertial_guard=True, dual_window=True)
    if r["vertical"] in ("coast", "control"):
        case.update(coast_ms=500, coast_control=r["vertical"] == "control")
    expected = dict(zip(OUTCOMES, map(natural, row[-4:]), strict=True))
    require(all(v <= attempts for v in expected.values()), "impossible event count")
    for field, value in zip(CONFIRM, row[-7:-4], strict=True):
        expected[field] = None if value == "-" else natural(value)
        require(expected[field] is None or ("descent" in case and 0 <= expected[field] < attempts),
                "invalid confirmation frame")
    source = (json.dumps(case, sort_keys=True, indent=2) + "\n").encode("ascii")
    return Experiment(r["family"], r["quick"] == "1", source, load(source), expected)


def select(full=False, family=None, names=()):
    require(int(full) + int(bool(family)) + int(bool(names)) <= 1, "inconsistent selection")
    with (HERE / "conditions.csv").open("r", encoding="ascii", newline="") as stream:
        reader = csv.reader(stream, strict=True)
        require(next(reader, None) == COLUMNS, "invalid test matrix")
        vectors = [compile_row(row) for row in reader]
    ids = {v.name for v in vectors}
    require(len(vectors) == len(ids) and len(names) == len(set(names)) and set(names) <= ids,
            "unknown or repeated experiment")
    if not full:
        if family:
            vectors = [v for v in vectors if v.family == family]
        else:
            vectors = [v for v in vectors if (v.name in names if names else v.quick)]
    require(vectors, "empty selection")
    return vectors
