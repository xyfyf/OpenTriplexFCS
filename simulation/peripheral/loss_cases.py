# SPDX-License-Identifier: GPL-3.0-or-later
"""Loss evidence stimuli, ARM mailbox layout and independent publication history."""

from dataclasses import dataclass, replace
import math
from pathlib import Path
import struct
import sys

from receiver import check

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "distributed"))
try:
    from descent_check import DescentCheck, _History, _coast_height, _coast_step, _feedback
finally:
    del sys.path[0]


MODES = ("sample", "windowed", "integrated", "sustained", "compensated")
REJECTED, PUBLISHED, NO_TRIAL = range(3)
INPUT = struct.Struct(">8I29d")
OUTPUT = struct.Struct(">4I5d6I17d")


@dataclass(frozen=True)
class Sample:
    boot: int = 0  # 0 continues, 1 resets, 3 resets and enables extrapolation
    outcome: int = PUBLISHED
    confirm: int = 3
    mode: str = "sample"
    fresh: bool = False
    paired: bool = False
    valid: int = 3
    inertial: bool = True
    accel: float = 0.
    down: float = -5.
    velocity: float = 1.
    nav_down: float = -12.
    nav_velocity: float = 0.
    rate: float = 0.
    speed: float = 1.
    q: tuple = (1., 0., 0., 0.)
    thrust: tuple = (4000.,) * 6
    tilt: tuple = (0.,) * 6
    sent: tuple = (4000.,) * 6

    def pack(self):
        check(all(type(x) is int for x in (self.boot, self.outcome, self.confirm, self.valid))
              and all(type(x) is bool for x in (self.fresh, self.paired, self.inertial)), "loss input types")
        check(self.boot in (0, 1, 3) and self.outcome in (REJECTED, PUBLISHED, NO_TRIAL)
              and self.confirm in (3, 6) and self.mode in MODES and self.valid in range(4)
              and (self.mode not in MODES[2:] or self.confirm == 6), "loss input flags")
        check(len(self.q) == 4 and len(self.thrust) == len(self.tilt) == len(self.sent) == 6,
              "loss input dimensions")
        values = (self.accel, self.down, self.velocity, self.nav_down, self.nav_velocity,
                  self.rate, self.speed, *self.q, *self.thrust, *self.tilt, *self.sent)
        check(all(type(x) in (int, float) and math.isfinite(x) for x in values), "invalid loss input")
        check(all(0. <= f <= 7000. for f in self.sent), "invalid published thrust")
        return INPUT.pack(self.boot, self.outcome, self.confirm, MODES.index(self.mode),
                          self.fresh, self.paired, self.valid, self.inertial, *values)


@dataclass(frozen=True)
class Reply:
    evidence: tuple
    samples: int
    count: int
    cursor: int
    coast: tuple
    anchors: tuple
    totals: tuple = (0.,)*7

    @classmethod
    def unpack(cls, data):
        check(len(data) == OUTPUT.size, "invalid ARM report size")
        fields = OUTPUT.unpack(data)
        check(all(map(math.isfinite, fields)), "non-finite ARM report")
        return cls(fields[:9], *fields[9:12], fields[12:17], fields[17:25], fields[25:])


class Witness:
    """Use the distributed Python history and an explicit commit/interrupt model."""
    def __init__(self):
        self.settings = None

    def verify(self, x, reply):
        if x.boot:
            self.settings = DescentCheck("endpoint", x.confirm, coast=x.boot == 3,
                                         windowed=x.mode == "windowed",
                                         integrated=x.mode in MODES[2:],
                                         sustained=x.mode in MODES[3:],
                                         compensated=x.mode == "compensated")
            self.prior = _History()
            self.anchor, self.older = (0.,)*6, (0., 0.)
            self.totals = ()
            self.samples = self.cursor = self.count = 0
            self.coast = None
        check(self.settings is not None, "missing initial boot")
        if self.settings.coasts is not None:
            quality = 8 if x.fresh and abs(x.accel) < 35. else 0
            source = 0 if x.paired and x.valid == 3 else 2
            self.coast = _coast_step(self.coast, False, source, (x.down, x.velocity),
                                     (quality, x.accel), list(reply.coast))
        else:
            check(reply.coast == (0,) * 5, "disabled extrapolation")
        e = reply.evidence
        if x.outcome == PUBLISHED:
            feedback = [0.] * 39
            feedback[19:31] = [*x.thrust, *x.tilt]
            packet = [0., 0., x.nav_down, 0., 0., x.nav_velocity, *x.q,
                      x.rate, 0., 0., 1.225, x.speed, *x.sent, *([0.] * 10)]
            ok = int(x.inertial and abs(x.accel) < 35. and not self.prior.active)
            check(e[3:5] == (ok, x.accel if ok else 0.), "acceleration evidence")
            replacement = _coast_height(x.nav_down, self.coast)
            self.prior, used = self.prior.observe(self.settings, packet, _feedback(feedback),
                                                  (8 * ok, x.accel), list(e), replacement)
            check(reply.coast[2] == used, "confirmation height substitution")
            self.samples = min(self.samples + 1, 2)
            if self.settings.integrated and not self.prior.active:
                self.cursor = (self.cursor + 1) % 8
                self.count = min(self.count + 1, 7)
                if self.settings.compensated:
                    self.totals = (*self.totals[-6:], math.fsum(x.sent))
            self.older, self.anchor = (self.anchor[0], self.anchor[3]), tuple(x.sent)
        else:
            check(e == (0, 0, self.prior.active, 0, 0., 0., 0., 0., self.prior.reference)
                  and not reply.coast[2], "interrupted trial leaked")
            self.prior = _History(self.prior.last, self.prior.active, self.prior.reference)
            self.samples = self.cursor = self.count = 0
            self.totals = ()
        check((reply.samples, reply.count, reply.cursor) == (self.samples, self.count, self.cursor)
              and reply.anchors == (*self.anchor, *self.older), "publication history")
        check(len(reply.totals) == 7 and reply.totals[len(self.totals):] == (0.,)*(7-len(self.totals))
              and all(abs(a-b) <= 1e-10 for a, b in zip(self.totals, reply.totals)),
              "published thrust totals")


def decline(k, station=0, *, onset=1, step=360., angle=.0, both=False, rate_sign=1.,
            error=0., **options):
    """Analytic momentum balance for a linear decline at either outer station."""
    elapsed = max(0, k - onset)
    forces = [4000.] * 6
    forces[station] -= step * elapsed
    if both:
        forces[3 - station] -= step * elapsed
    arm = 4 * math.cos(angle) - .08 * math.sin(angle)
    rate = (-1 if station == 0 else 1) * step * elapsed**2 * .0025 * arm / 4800. * rate_sign
    accel = 9.80665 - sum(forces) * math.cos(angle) / 2400. + error
    return Sample(boot=int(k == 0), rate=rate, accel=accel,
                  thrust=tuple(forces), tilt=(angle,) * 6, **options)


def compensation_cases(j):
    """Separate the first midpoint, both tail minima and the decay test."""
    yes = [(7, 1 << j)]

    def pattern(dip=None, boosted=(), extra=0., drive=1):
        samples = []
        for k in range(8):
            sent = [4000.]*6
            if k in boosted:
                sent[drive] += extra
            samples.append(decline(k, j, confirm=6, mode="compensated", step=80.,
                                   error=-.024 if k == dip else 0., sent=tuple(sent)))
        return samples

    yield f"compensated-{j}", pattern(), yes
    # Both beginning samples independently affect the mean. The 900 N
    # change halves the adjustment and cannot bridge the 0.024 m/s² dip.
    for k in (0, 1):
        yield f"mean-{j}-{k}", pattern(2, [k], 1800., 2), yes
        yield f"mean-small-{j}-{k}", pattern(2, [k], 900., 2), []
    for k, drive in ((6, 4), (7, 5)):
        prior = (k-2, k-1)
        yield f"minimum-{j}-{k}", pattern(k, prior, 900., drive), yes
        yield f"self-{j}-{k}", pattern(k, prior, 900., j), []
        for single in (*prior, k):
            yield f"single-{j}-{k}-{single}", pattern(k, (single,), 1800., drive), []

    # The same final decision must hold when only the just-computed
    # proposal changes. This large change is committed after observation.
    steps = pattern(7, (5, 6), 900., 1)
    steps[-1] = replace(steps[-1], sent=(1500., 2700., 1100., 2400., 3333., 4999.))
    yield f"current-{j}", steps, yes
    interrupted = steps.copy()
    interrupted[5] = replace(steps[5], outcome=REJECTED)
    yield f"compensated-gap-{j}", interrupted, []

    # A final 300 N drop follows five 80 N drops. Every individual
    # interval is plausible, but the 21 pairs admit no common decay.
    steps = pattern()
    thrust = list(steps[-1].thrust)
    thrust[j] = 3300.
    rate = steps[-2].rate + (1 if j == 3 else -1)*4.*(400. + 700.)*.0025/4800.
    steps[-1] = replace(steps[-1], thrust=tuple(thrust), accel=9.80665-sum(thrust)/2400., rate=rate)
    yield f"decay-sustained-{j}", [replace(x, mode="sustained") for x in steps], yes
    yield f"decay-compensated-{j}", steps, []


def cases():
    """Yield name, ordered inputs and the expected (frame, station mask) transitions."""
    for j in (0, 3):
        def seq(n, **options):
            return [decline(k, j, **options) for k in range(n)]

        bit = 1 << j
        steps = seq(5, angle=.01)
        steps += [Sample(outcome=REJECTED), Sample(outcome=NO_TRIAL)]
        yield f"sample-{j}", steps + seq(5, angle=.01), [(4, bit), (11, bit)]
        for bias in (0., .08):
            label = "window-bias" if bias else "windowed"
            yield f"{label}-{j}", seq(8, mode="windowed", confirm=6, step=250., error=bias), (
                [] if bias else [(7, bit)])
        steps = seq(27, onset=20, step=80., mode="integrated", confirm=6)
        yield f"integrated-{j}", steps, [(26, bit)]
        sustained = [replace(x, mode="sustained") for x in steps]
        yield f"sustained-{j}", sustained, [(26, bit)]
        # Both changes preserve the ordinary six-interval decision. The
        # optional guard checks the last two accelerations and the other side.
        final = steps[-1]
        thrust = list(final.thrust)
        thrust[3-j] -= 110.
        other = replace(final, thrust=tuple(thrust), accel=final.accel + 110./2400.,
                        rate=final.rate + (1 if j == 0 else -1) * 4. * 110. * .0025 / 4800.)
        weak = replace(final, accel=steps[-2].accel + .01)
        for label, changed in (("tail", weak), ("opposite", other)):
            yield f"integrated-{label}-{j}", steps[:-1] + [changed], [(26, bit)]
            yield f"sustained-{label}-{j}", sustained[:-1] + [replace(changed, mode="sustained")], []
        gap = steps.copy()
        gap[22] = replace(gap[22], outcome=REJECTED)
        yield f"integrated-gap-{j}", gap, []
        yield from compensation_cases(j)
        steps = seq(5)
        steps[4] = replace(steps[4], outcome=REJECTED)
        again = seq(5)
        again[0] = replace(again[0], boot=0)
        yield f"interrupt-before-commit-{j}", steps + again, [(9, bit)]
        for name, options in (("speed", dict(speed=3.)), ("sign", dict(rate_sign=-1.)),
                              ("dual", dict(both=True)), ("accel", dict(error=.071)),
                              ("tilt", dict(angle=.03505)), ("stale", dict(inertial=False))):
            yield f"{name}-{j}", seq(5, **options), []

    anchors = [Sample(boot=int(k == 0), outcome=REJECTED if k == 3 else PUBLISHED,
                      sent=tuple(7000. if k == 3 else 3100. + 10*k + j for j in range(6)))
               for k in range(7)]
    yield "commit-anchors", anchors, []
    # Exercise wrap, rejected publication, sensor interruption and cold
    # reset with distinct totals rather than six identical requests.
    pattern = [Sample(boot=int(k in (0, 26)), mode="compensated", confirm=6,
                      outcome=REJECTED if k == 10 else NO_TRIAL if k == 21 else PUBLISHED,
                      sent=tuple(3100. + 13*k + i*(i+1) for i in range(6))) for k in range(28)]
    yield "compensated-ring", pattern, []
    coast = [replace(decline(k), boot=3 if not k else 0, fresh=True, paired=not k) for k in range(5)]
    yield "coast-at-confirm", coast, [(4, 1)]
    pair = Sample(fresh=True, paired=True, accel=2.)
    drift = replace(pair, paired=False)
    sequence = [replace(pair, boot=3), *([drift] * 101), pair, replace(pair, accel=35.),
                pair, replace(pair, fresh=False), drift, pair, replace(pair, valid=2),
                replace(pair, boot=3, fresh=False)]
    yield "coast-expiry", sequence, []


def boundaries(name, rows):
    if name == "coast-at-confirm":
        check(rows[-1].coast[2] == 1, "missing extrapolated confirmation")
    if name == "coast-expiry":
        for k, row in enumerate(rows[:101]):
            t = k / 200
            valid, age, _, down, speed = row.coast
            check(valid and age == k and abs(down - (-5 + t + t*t)) < 1e-12
                  and abs(speed - (1 + 2*t)) < 1e-12, "constant acceleration trajectory")
        check([r.coast[:2] for r in rows[101:]] ==
              [(0, 0), (1, 0), (0, 0), (1, 0), (0, 0), (0, 0), (1, 0), (1, 1), (0, 0)],
              "coast expiry, reset or reacquisition")
