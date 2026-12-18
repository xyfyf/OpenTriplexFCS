# SPDX-License-Identifier: GPL-3.0-or-later
"""Inputs, independent checks and analytic boundary values for the rate estimator."""

from dataclasses import dataclass, replace
import math
from struct import Struct
import sys

from receiver import check
from receiver_trace import SIM

sys.path.insert(0, str(SIM / "distributed"))
try:
    from rate_check import RateCheck
finally:
    del sys.path[0]


INPUT = Struct(">4I4d")
OUTPUT = Struct(">6I6d")


@dataclass(frozen=True)
class Sample:
    tick: int
    valid: bool = True
    trusted: bool = True
    primary: float = 0.
    doppler: float = 0.
    down: float = 0.
    accel: float = 0.

    def pack(self):
        signals = (self.primary, self.doppler, self.down, self.accel)
        check(type(self.tick) is int and 0 <= self.tick < 27600
              and type(self.valid) is type(self.trusted) is bool
              and all(type(x) in (float, int) and -1e20 < x < 1e20 for x in signals),
              "invalid rate stimulus")
        return INPUT.pack(self.tick, self.valid, self.trusted, self.tick == 0, *signals)

    def advance(self, state):
        if self.tick == 0:
            state = RateCheck()
        return state.advance(self.tick, self.primary, self.doppler, self.down, self.accel,
                             self.valid, self.trusted)


@dataclass(frozen=True)
class Reply:
    # The publication bit is intentionally absent.
    anchored: int
    clean: int
    age: int
    ready: int
    refusal: int
    recovered: int
    integrated: float
    output: float
    velocity: float
    down: float
    correction: float
    initial_error: float

    @classmethod
    def unpack(cls, raw):
        check(len(raw) == OUTPUT.size, "invalid rate reply size")
        values = OUTPUT.unpack(raw)
        check(all(x <= high for x, high in zip(values, (1, 40, 1600, 1, 1, 1)))
              and all(map(math.isfinite, values[6:])), "invalid rate reply")
        return cls(*values)

    @property
    def flags(self):
        return self.anchored, self.clean, self.age, self.ready, self.refusal, self.recovered

    def compare(self, state):
        p = state.prediction
        check(self.flags == (state.frame is not None, state.clean, state.age, state.ready,
                             state.refusal, state.recovered), "ARM rate decision mismatch")
        if not self.anchored:
            check(self.integrated == 0., "stale cold integral")
        history = self.output, self.velocity, self.down, self.correction, self.initial_error
        expected = (state.output, p.velocity, p.position, p.correction, p.initial_jump) if p else (0.,)*5
        if not p:
            check(history == expected, "stale rate prediction")
        error = max(abs(self.integrated-state.integrated), *(abs(x-y) for x, y in zip(history, expected)))
        check(error <= 1e-10, "ARM rate prediction mismatch")
        return error


COLD = (0, 0, 0, 0, 0, 0)
CLEAN = (1, 40, 0, 0, 0, 0)
IDLE = (1, 0, 0, 0, 0, 0)
LOST = (0, 0, 0, 0, 1, 0)
REFUSED = (1, 0, 0, 0, 1, 0)
RECOVERED = (1, 0, 0, 0, 0, 1)


def active(age):
    return 1, 40, age, int(age >= 3), 0, 0


def joint(k, speed=.9, **changes):
    return replace(Sample(k, trusted=False, primary=speed, doppler=speed), **changes)


def cases():
    # Synthetic indices start at zero. Expected flags here are independent
    # of the chronological reference and also apply at the selected edges.
    start = [Sample(k) for k in range(40)]
    yield "cold-inclusive", [joint(0, -.05, trusted=True, down=.01)], {0: (1, 1, 0, 0, 0, 0)}
    for name, change in (("imu", dict(valid=False)), ("untrusted", dict(trusted=False)),
                         ("primary", dict(primary=.05001)), ("doppler", dict(doppler=-.05001)),
                         ("tracker", dict(down=.01001)), ("acceleration", dict(accel=-35.))):
        yield "cold-" + name, [replace(start[0], **change), *start[1:], joint(40)], {0: COLD, 40: COLD}
    biased = [joint(k, trusted=True, down=.0045*k) for k in range(60)]
    yield "biased-origin", biased + [joint(60, 0., down=.27), Sample(61)], {0: COLD, 59: COLD, 60: COLD}
    drift = [joint(40+k, .001*k, trusted=True, down=.0000025*k*k) for k in range(300)]
    yield "gradual-common-return", start + drift + [joint(340, 0., down=.225)], {339: IDLE, 340: IDLE}

    yield "clean-39", start[:-1] + [joint(39)], {38: (1, 39, 0, 0, 0, 0), 39: IDLE}
    for name, last in (("positive-edge", joint(40, .205)), ("negative-edge", joint(40, -.205)),
                       ("trusted-jump", joint(40, trusted=True)), ("single-primary", joint(40, doppler=0.)),
                       ("single-doppler", joint(40, primary=0.)), ("unequal", joint(40, doppler=.853)),
                       ("opposing", joint(40, doppler=-.9))):
        yield "no-step-" + name, start + [last], {39: CLEAN, 40: IDLE}

    for name, offset in (("positive", .9), ("negative", -.9), ("small", -.205001)):
        series = [joint(k, offset) for k in range(40, 82)]
        yield "common-" + name, start + series + [Sample(82), Sample(83)], {
            39: CLEAN, 40: active(1), 41: active(2), 42: active(3), 78: active(39),
            79: active(40), 81: active(42), 82: RECOVERED, 83: (1, 1, 0, 0, 0, 0)}
    expiry = [joint(k, .206) for k in range(40, 1642)]
    yield "timeout", start + expiry, {1638: active(1599), 1639: active(1600), 1640: REFUSED, 1641: IDLE}

    ready = start + [joint(k) for k in range(40, 43)]
    for label, event in (("gap", joint(44)), ("imu", joint(43, valid=False)),
                         ("accel", joint(43, accel=35.))):
        rest = [Sample(k) for k in range(event.tick+1, event.tick+42)]
        yield "unanchored-" + label, ready + [event, *rest, joint(event.tick+42)], {
            42: active(3), 43: LOST, 44: COLD, 85: COLD}
    # 25 m/s² at both endpoints gives an exact increment of 0.125 m/s
    # every 5 ms. Exactly 15 m/s is inadmissible.
    ramp = [Sample(k, accel=25.) for k in range(121)]
    yield "integral-limit", ramp + [Sample(121)], {119: IDLE, 120: COLD, 121: COLD}
    yield "restart", ready + [Sample(0, valid=False), Sample(1, valid=False)], {
        42: active(3), 43: COLD, 44: COLD}

    for label, event in (("split", joint(43, primary=.84)), ("changed", joint(43, .96)),
                         ("tracker-step", joint(43, down=.00301))):
        yield "refuse-" + label, ready + [event, Sample(44)], {
            42: active(3), 43: REFUSED, 44: (1, 1, 0, 0, 0, 0)}
    resume = [Sample(40, primary=.08)] + [Sample(k) for k in range(41, 81)]
    yield "clean-again", start + resume + [joint(81)], {40: IDLE, 80: CLEAN, 81: active(1)}
    yield "tracker-cumulative", ready + [joint(43, down=.002), joint(44, down=.004)], {
        43: active(4), 44: REFUSED}
    window = [joint(k) for k in range(40, 240)] + [joint(239+j, down=.002*j) for j in range(1, 5)]
    yield "window-8mm", start + window, {242: active(203), 243: REFUSED}
    # Quantized tracker measurements whose endpoint residuals differ by
    # exactly 7 mm in binary64 at age 92. Reordering the subtraction fails.
    edge = [joint(k, -.045, trusted=True, down=.01) for k in range(40)]
    for age in range(1, 93):
        down = .01-.014*age/51 if age < 52 else -.006-.002*(age-52)/40
        edge.append(joint(39+age, .855, down=round(down*500)/500))
    yield "window-7mm", edge, {131: active(92)}
    correction = [joint(k, down=.002 if k >= 79 else 0.) for k in range(40, 120)]
    yield "tracker-correction", start + correction, {78: active(39), 79: active(40), 119: active(80)}

    # Integrate 1 m/s² switched on at the current endpoint. The very first
    # increment is half a sample. Later increments are full samples.
    down = prior = 0.
    move = list(start)
    for j in range(120):
        velocity = .0025 + .005*j
        down += .0025*(prior+velocity)
        move.append(joint(40+j, .9+velocity, down=down, accel=1.))
        prior = velocity
    yield "acceleration", move, {40: active(1), 42: active(3), 159: active(120)}


def boundaries(name, rows, checkpoints):
    check(all(rows[k].flags == expected for k, expected in checkpoints.items()),
          "unexpected rate boundary in " + name)
    if name == "acceleration":
        for j, row in enumerate(rows[40:]):
            v = .0025 + .005*j
            check(max(abs(row.integrated-v), abs(row.output-v)) <= 1e-12, "acceleration mismatch")
    if name == "tracker-correction":
        for age, row in enumerate(rows[40:], 1):
            value = .01*(1.-.9**max(0, min(40, age-39)))
            if age == 80:
                value *= .9
            check(row.integrated == 0. and abs(row.output-value) <= 1e-12,
                  "rolling correction affected the cold integral or output")
