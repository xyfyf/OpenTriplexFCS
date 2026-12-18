# SPDX-License-Identifier: GPL-3.0-or-later
"""Replay a single sender's optional vertical-rate backup.

Only synchronous, local measurements enter this witness. The independent
cold integral is never reset to a later rate. The recent position history
is chronological and bounded. A telemetry row is checked after the
publication decision and is never used to select a control input.
"""
from dataclasses import dataclass
import math

from profile13 import check_int, require


@dataclass(frozen=True)
class _Reading:
    primary: float
    doppler: float
    tracker: float


@dataclass(frozen=True)
class _Prediction:
    age: int
    initial_jump: float
    velocity: float
    position: float
    correction: float
    endpoints: tuple  # (measured position, predicted position), oldest first


@dataclass(frozen=True)
class RateCheck:
    """Return a new state for each sample so a failed audit commits nothing."""
    frame: int | None = None
    accel: float = 0.
    integrated: float = 0.
    last: _Reading | None = None
    clean: int = 0
    prediction: _Prediction | None = None
    refusal: bool = False
    recovered: bool = False

    @property
    def age(self):
        return self.prediction.age if self.prediction else 0

    @property
    def ready(self):
        return self.age >= 3

    @property
    def output(self):
        p = self.prediction
        return p.velocity + p.correction if p else 0.

    def verify(self, row, used):
        """Require native telemetry types and exact structural zeros."""
        require(type(row) is list and len(row) == 9, "bad rate backup vector")
        for value, high in zip(row[:7], (1, 40, 1600, 1, 1, 1, 1)):
            check_int(value, 0, high)
        require(row[:7] == [int(self.frame is not None), self.clean, self.age, int(self.ready),
                            int(used), int(self.refusal), int(self.recovered)],
                "rate backup decision mismatch")
        for value, expected, live in ((row[7], self.integrated, self.frame is not None),
                                      (row[8], self.output, self.prediction is not None)):
            require(type(value) is float and math.isfinite(value) and
                    (abs(value-expected) <= 1e-10 if live else value == 0.),
                    "rate backup velocity mismatch")

    def advance(self, k, primary, doppler, tracker, accel, fresh, trusted):
        """Advance even when a measured sample produces no publication."""
        check_int(k, 0, 27599)
        require(type(fresh) is bool and type(trusted) is bool and
                all(type(x) in (int, float) and -1e20 < x < 1e20
                    for x in (primary, doppler, tracker, accel)), "bad rate backup measurement")
        invalid = RateCheck(refusal=self.prediction is not None)
        if not fresh or abs(accel) >= 35.:
            return invalid
        increment = .0025 * (self.accel + accel)
        if k == 0:
            if not trusted or max(abs(primary), abs(doppler)) > .05 or abs(tracker) > .01:
                return invalid
            vi = doppler
        elif self.frame != k-1:
            return invalid
        else:
            vi = self.integrated + increment
        if abs(vi) >= 15.:
            return invalid

        # A rate disagreement discards only the recent history. An invalid
        # local sample above also discards the independent cold integral.
        if (max(abs(primary), abs(doppler)) > 15. or abs(tracker) > 250.
                or abs(primary-doppler) > .05):
            return RateCheck(k, accel, vi, refusal=self.prediction is not None)
        reading = _Reading(primary, doppler, tracker)
        previous, prediction = self.last, self.prediction
        if prediction is None:
            follows = False
            if previous is not None:
                dp = primary - previous.primary - increment
                dd = doppler - previous.doppler - increment
                if (self.clean == 40 and not trusted and min(abs(dp), abs(dd)) > .205
                        and abs(dp-dd) <= .045):
                    prediction = _Prediction(0, dd, previous.doppler, previous.tracker, 0.,
                                             ((previous.tracker, previous.tracker),))
                follows = (max(abs(dp), abs(dd)) <= .045 and
                           abs(tracker-previous.tracker-.0025*(doppler+previous.doppler)) <= .003)
            if prediction is None:
                count = 0
                if trusted and abs(vi-doppler) <= .045 and abs(vi-primary) <= .05:
                    count = min(self.clean+1, 40) if follows else 1
                return RateCheck(k, accel, vi, reading, count)

        rejected = RateCheck(k, accel, vi, refusal=True)
        age = prediction.age + 1
        velocity = prediction.velocity + increment
        distance = .0025 * (prediction.velocity + velocity)
        position = prediction.position + distance
        if (age > 1600 or abs(velocity) >= 15. or
                abs(tracker-previous.tracker-distance) > .003 or
                abs(tracker-position) > .003 + .00004*age):
            return rejected
        correction = prediction.correction
        history = prediction.endpoints
        if len(history) == 40:
            # Difference the two endpoint residuals. Subtracting the two
            # displacements instead can round across the 7 mm boundary.
            z0, estimate0 = history[0]
            difference = (tracker-position) - (z0-estimate0)
            if abs(difference) > .007:
                return rejected
            correction += .1 * (difference/.2 - correction)
        output = velocity + correction
        if max(abs(primary-output), abs(doppler-output)) <= .05:
            return RateCheck(k, accel, vi, recovered=True)
        if (abs(output) >= 15. or abs(doppler-output-prediction.initial_jump) > .05
                or abs(primary-output-prediction.initial_jump) > .10):
            return rejected
        track = _Prediction(age, prediction.initial_jump, velocity, position,
                            correction, history[-39:] + ((tracker, position),))
        return RateCheck(k, accel, vi, reading, self.clean, track)
