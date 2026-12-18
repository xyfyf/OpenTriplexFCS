# SPDX-License-Identifier: GPL-3.0-or-later
"""One-step counterfactuals for actuator slices, without C simulation."""
from io import BytesIO
import json
import math
import unittest

if __package__:
    from . import effects as fx
else:
    import effects as fx


class Effects(unittest.TestCase):
    def setUp(self):
        self.body = fx.model.initial()
        self.hold = self.body[16:32]
        self.up = (self.hold[0] + 100.,) + self.hold[1:]

    def test_no_offer_is_not_zero_distance(self):
        with self.assertRaisesRegex(ValueError, "no proposed"):
            fx.difference(self.body, self.hold, {}, 0)

    def test_identity_and_alternatives(self):
        result = fx.difference(self.body, self.hold, {0: self.up, 2: self.hold}, 0)
        self.assertEqual(result, (0., 0., 0.))

    def test_lost_station_cannot_generate_the_extra_load(self):
        force, moment, rate = fx.difference(self.body, self.hold, {1: self.up}, 1)
        self.assertEqual((force, moment, rate), (100., 0., 0.))

    def test_exact_match_cannot_mask_invalid_alternative(self):
        body = self.body[:10] + (3.99999,) + self.body[11:]
        self.assertIsNotNone(fx.model.predict(body, self.hold, 0))
        self.assertIsNone(fx.model.predict(body, self.up, 0))
        with self.assertRaisesRegex(ValueError, "outside numerical domain"):
            fx.difference(body, self.hold, {0: self.hold, 1: self.up}, 0)

    def test_lag_and_arm(self):
        force, moment, rate = fx.difference(self.body, self.hold, {1: self.up}, 0)
        self.assertEqual(force, 100.)
        # A vertical thrust increment at station 0 contributes roll,
        # pitch and reaction torque. Tiny attitude and drag effects remain.
        arm = math.hypot(4., .7, .08)
        analytical = -100. * math.expm1(-.005 / .045) * arm
        self.assertAlmostEqual(moment, analytical, delta=1.e-5)
        self.assertGreater(rate, 0.)
        self.assertLess(rate, .005 * analytical / 4800.)

    def test_different_nearest_sources(self):
        # Source 0 has the closest thrust. Source 1 changes only a
        # failed station. It is the closest in body response.
        other = (self.hold[0], self.hold[1] - 10.) + self.hold[2:]
        values = fx.difference(self.body, self.hold, {0: other, 1: self.up}, 1)
        self.assertEqual(values, (10., 0., 0.))

    def test_no_source_at_start(self):
        case = {"id": "hold", "frames": 1, "events": [
            dict(kind="lane-pause", lanes=7, start=0, end=1)],
            "expect": {"status": "HORIZON", "attempts": 1}}
        ends = [[0, 0, 0, 3, 0, 0, 0, 0, 7, 1, 1, 1, 1,
                 self.hold[i] if i < 6 else 0., 0.] for i in range(10)]
        sample = {"frame": 0, "status": [5]*3, "height_source": [0]*3, "primary_down": [0.]*3,
                  "inertial": [[0, 0.]]*3,
                  "nav_down": [[0., 0.]]*3, "wire": [""]*3, "allocation": [None]*3,
                  "command": self.hold, "plant": [1, 4, 0, *self.body], "end": ends, "pending": 0}
        raw = json.dumps(sample).encode("ascii") + b"\n"
        data = fx.report(case, BytesIO(raw))
        self.assertEqual((data["no_offers"], data["compared"]), (1, 0))
        self.assertTrue(all(v is None for v in data["peak_minima"].values()))
        no_evidence = dict(sample)
        del no_evidence["inertial"]
        for damaged in (raw + raw, b"", raw[:40], json.dumps(no_evidence).encode("ascii")):
            with self.assertRaises(ValueError):
                fx.report(case, BytesIO(damaged))


if __name__ == "__main__":
    unittest.main()
