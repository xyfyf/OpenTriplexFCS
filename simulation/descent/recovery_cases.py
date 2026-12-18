# SPDX-License-Identifier: GPL-3.0-or-later
"""Paired stimuli for loss, recovery, derating and shared navigation errors.

Each experiment varies only the declared algorithm switches within a group.
No terminal status, score or event mask is provided to any control lane.
"""
import csv
from dataclasses import dataclass
import json

from conditions import Experiment, HERE, SCHEMA, load, natural, require


FAMILIES = ("pulse", "restart", "derate", "timeout", "rates", "continuity", "response", "nominal")
MODES = {"base": ("integrated", False), "tail": ("sustained", False),
         "rate": ("integrated", True), "both": ("sustained", True),
         "comp": ("compensated", False), "combined": ("compensated", True)}
DETECTION = ("base", "tail", "comp")
VELOCITY = ("base", "rate")
JOINT = tuple(MODES)
QUICK = {"one-slow", "cross-restart", "joint-restart", "cap-release", "cap-asymmetric",
         "anchor-95", "anchor-94", "common", "delay-4", "split-sources", "triple",
         "recover-rates", "tracker-gap", "imu-onset", "paired-sources", "late-detection",
         "delay-pulse"}
FIRST = tuple(f"lane{i}_confirm_frame" for i in range(3))
COUNTS = ("held_frames", "limits_frames", "off_vector_frames", "allocation_limited_frames",
          "wrong_lane_frames", "post_clear_zero_frames", "rate_used_lane_frames")
HEADER = ("id", "terminal", "attempts", *FIRST, *COUNTS)


@dataclass(frozen=True)
class Group:
    family: str
    name: str
    modes: tuple
    inputs: dict

    def source(self, mode, terminal, attempts):
        require(mode in self.modes, "invalid mode")
        policy, rate = MODES[mode]
        case = dict(self.inputs, schema=SCHEMA, id=self.name+"-"+mode, descent="endpoint",
                    confirm_frames=6, evidence_policy=policy, gap_policy="strict",
                    height_check=True, rate_guard=True,
                    inertial_guard=True, dual_window=True, coast_ms=500, coast_control=True,
                    rate_backup=rate, expect=dict(status=terminal, attempts=attempts,
                        checkpoints=[dict(frame=0, check=dict(sent=7, limits=0))]))
        return (json.dumps(case, sort_keys=True, indent=2, allow_nan=False)+"\n").encode("ascii")


def event(kind, start, end=None, lanes=7, **fields):
    return dict(kind=kind, start=start, end=start+1 if end is None else end, lanes=lanes, **fields)


def rates(start=917, end=2517, speed=900, primary=7, doppler=7):
    return tuple(event(kind, start, end, mask, mmps=speed) for kind, mask
                 in (("primary-drift", primary), ("doppler-bias", doppler)) if mask)


def group(family, name, modes=DETECTION, *, n=3600, onset=917, duration=None, station=0,
          tau=45, noise=0, latch=0, cap=None, extra=(), feedforward=False):
    events = []
    if station is not None:
        fault = dict(kind="station-loss", start=onset, end=n if duration is None else onset+duration,
                     stations=1 << station)
        if cap is not None:
            fault.update(kind="station-cap", thrust_n=cap)
        events.append(fault)
    fields = dict(frames=n, events=events+list(extra), thrust_tau_ms=tau, climb_feedforward=feedforward)
    if noise:
        fields["feedback_noise_n"] = noise
    if latch:
        fields["latch_us"] = latch
    return Group(family, name, modes, fields)


def groups():
    for name, tau, duration in (("one-fast", 45, 1), ("one-slow", 75, 1), ("one-lag", 125, 1),
                                ("two-fast", 45, 2), ("two-lag", 125, 2)):
        yield group("pulse", name, n=1350 if duration == 1 else 1450, onset=507, duration=duration,
                    tau=tau)
    for name, noise, boot, latch in (("cross", 50, False, 0), ("cross-latch", 50, False, 3500),
                                     ("cross-restart", 50, True, 0), ("cross-quiet", 0, True, 0)):
        yield group("restart", name, n=1450, onset=507, duration=5, tau=200, noise=noise, latch=latch,
                    extra=(event("restart", 559, lanes=1),) if boot else ())
    for name, mask, noise, span in (("joint", 0, 50, 5), ("joint-first", 1, 50, 5),
                                    ("joint-restart", 2, 50, 5), ("joint-quiet", 2, 0, 5),
                                    ("joint-short", 2, 50, 1), ("joint-permanent", 2, 50, None)):
        yield group("restart", name, n=2600, duration=span, tau=250, noise=noise,
                    extra=(event("restart", 924, lanes=mask),) if mask else ())
    yield group("derate", "cap-release", n=660, onset=507, duration=20, cap=3500)
    yield group("derate", "cap-asymmetric", n=1450, onset=507, cap=1000, tau=250, noise=50)
    yield group("derate", "cap-opposite", n=1450, onset=507, cap=1000, station=3, tau=250, noise=50)
    yield group("derate", "cap-latch", n=1450, onset=507, duration=20, cap=3500, latch=3500)
    yield group("derate", "cap-idle", n=1450, onset=507, cap=6999)
    for tau, name, lead in ((250, "anchor-94", 94), (250, "anchor-95", 95), (45, "anchor-fast", 95)):
        yield group("timeout", name, n=3317, tau=tau, extra=(
            event("down-bias", 917-lead, 3317, mm=6000), event("tracker-drop", 917-lead, 3317)))
    yield group("timeout", "late-detection", n=3200, onset=501, tau=227, noise=5,
                feedforward=True, extra=(event("down-bias", 401, 3200, mm=6000),
                                         event("tracker-drop", 401, 3200)))
    yield group("rates", "common", JOINT, extra=rates())
    yield group("rates", "delay-pulse", JOINT, duration=5, extra=rates(921, 2521))
    yield group("rates", "delay-pulse-latch", JOINT, duration=5, latch=4999,
                tau=250, noise=50, extra=rates(921, 2521))
    for offset in (3, 4, 5, 6, 7):
        yield group("rates", f"delay-{offset}", JOINT, extra=rates(917+offset, 2517+offset))
    yield group("rates", "split-sources", JOINT, extra=rates(primary=3, doppler=1))
    yield group("rates", "paired-sources", JOINT, extra=rates(primary=3, doppler=3))
    yield group("rates", "primary-only", VELOCITY, extra=rates(doppler=0))
    yield group("rates", "doppler-only", VELOCITY, extra=rates(primary=0))
    yield group("rates", "rates-only", VELOCITY, station=None, extra=rates())
    yield group("rates", "negative", VELOCITY, extra=rates(speed=-900))
    yield group("rates", "short", VELOCITY, extra=rates(end=1017))
    yield group("rates", "high-slow", VELOCITY, n=5763, onset=2563, tau=250,
                extra=rates(2563, 4163, 600))
    yield group("rates", "high-mirror", VELOCITY, n=5763, onset=2563, station=3,
                extra=rates(2563, 4163))
    yield group("continuity", "triple", VELOCITY,
                extra=(*rates(), event("tracker-drift", 917, 2517, mmps=900)))
    yield group("continuity", "tracker-gap", VELOCITY,
                extra=(*rates(), event("tracker-drop", 1000, 1020)))
    yield group("continuity", "stagger", VELOCITY, extra=(rates()[0], rates(918)[1]))
    yield group("continuity", "early-step", VELOCITY,
                extra=(*rates(), event("primary-drift", 80, mmps=80)))
    yield group("continuity", "recover-rates", VELOCITY, n=4217,
                extra=(*rates(0, 917), event("tracker-drift", 0, 2000, mmps=900)))
    gradual = []
    for k in range(50, 2563, 210):
        gradual.extend((*rates(k, 2563, 40), event("tracker-drift", k, 3863, mmps=40)))
    yield group("continuity", "gradual", VELOCITY, n=6000, onset=2563, extra=gradual)
    for kind, name, k in (("imu-drop", "imu-onset", 917), ("restart", "restart-onset", 917),
                          ("monitor-veto", "veto-before", 915)):
        yield group("continuity", name, VELOCITY, extra=(*rates(), event(kind, k)))
    # The response sweep retains the original time constants and encoder
    # amplitudes. Both variants here also enable the dual-window height checks.
    for station in (0, 3):
        for noise in (0, 50):
            for tau in (45, 60, 75, 100, 125, 150, 175, 200, 225, 250):
                yield group("response", f"lag-{station}-{noise}-{tau}", station=station,
                            n=4100, tau=tau, noise=noise)
    for noise in (0, 50):
        yield group("nominal", f"mission-{noise}", ("base", "both", "combined"), station=None,
                    n=27600, noise=noise)


def catalog():
    tests = {}
    for g in groups():
        require(g.family in FAMILIES and g.modes, "bad group")
        for mode in g.modes:
            name = g.name+"-"+mode
            require(name not in tests and mode in MODES, "duplicate or unknown mode")
            tests[name] = (g, mode)
    require(QUICK <= {g.name for g, _ in tests.values()}, "missing quick group")
    return tests


def compile_row(row, tests):
    require(len(row) == len(HEADER) and row[0] in tests, "bad recovery row")
    name, terminal, number, *outcomes = row
    g, mode = tests[name]
    attempts = natural(number)
    source = g.source(mode, terminal, attempts)
    case = load(source)
    expected = {}
    for field, value in zip((*FIRST, *COUNTS), outcomes, strict=True):
        if field in FIRST:
            expected[field] = None if value == "-" else natural(value)
            require(expected[field] is None or expected[field] < attempts, "invalid confirmation time")
        else:
            bound = attempts * (3 if field.endswith("_lane_frames") else 1)
            expected[field] = natural(value)
            require(expected[field] <= bound, "impossible recovery count")
    require(case["rate_backup"] or expected["rate_used_lane_frames"] == 0, "backup disabled")
    return Experiment(g.family, g.name in QUICK, source, case, expected)


def select(full=False, family=None, names=()):
    require(int(full)+int(bool(family))+int(bool(names)) <= 1, "inconsistent selection")
    tests = catalog()
    with (HERE / "recovery_expected.csv").open(encoding="ascii", newline="") as stream:
        rows = csv.reader(stream, strict=True)
        require(tuple(next(rows, ())) == HEADER, "invalid recovery matrix")
        vectors = [compile_row(row, tests) for row in rows]
    require([v.name for v in vectors] == list(tests), "missing, duplicated or reordered recovery row")
    require(len(names) == len(set(names)) and set(names) <= set(tests), "unknown or repeated case")
    if full:
        return vectors
    if family:
        require(family in FAMILIES, "unknown recovery family")
        return [v for v in vectors if v.family == family]
    return [v for v in vectors if (v.name in names if names else v.quick)]
