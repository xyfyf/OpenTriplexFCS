# SPDX-License-Identifier: GPL-3.0-or-later
"""One-step counterfactuals for actuator slices, without C++ simulation."""
from io import BytesIO
import json
import math
import unittest
from unittest.mock import patch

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

    def test_alternative_changes_only_the_tail_of_the_frame(self):
        arm = math.hypot(4., .7, .08)
        for latch in (3200, 3400, 4999):
            with self.subTest(latch=latch):
                tail = (5000-latch) / 1e6
                force, moment, rate = fx.difference(self.body, self.hold, {1: self.up}, 0,
                                                    latch_us=latch, previous_command=self.hold)
                self.assertEqual(force, 100.)
                expected = -100. * math.expm1(-tail/.045) * arm
                self.assertAlmostEqual(moment, expected, delta=1.e-7)
                self.assertGreater(rate, 0.)
                self.assertLess(rate, tail * expected / 4800.)
                self.assertEqual(fx.difference(self.body, self.hold, {1: self.up}, 1,
                                               latch_us=latch, previous_command=self.up),
                                 (100., 0., 0.))

    def test_custom_thrust_lag_on_both_branches(self):
        down = (self.hold[0]-50.,) + self.hold[1:]
        arm = math.hypot(4., .7, .08)
        for ms in (45, 100, 250):
            for latch in (0, 3400, 4999):
                options = dict(latch_us=latch, previous_command=self.hold, thrust_tau_ms=ms)
                force, moment, rate = fx.difference(self.body, down, {2: self.up}, 0, **options)
                self.assertEqual(force, 150.)
                tail = (5000-latch)/1e6
                expected = 150.*(1.-math.exp(-tail/(ms/1000.)))*arm
                self.assertAlmostEqual(moment, expected, delta=1.e-5)
                self.assertGreater(rate, 0.)
                self.assertLess(rate, tail*expected/4800.)
                self.assertEqual(fx.difference(self.body, down, {2: self.up}, 1, **options),
                                 (150., 0., 0.))

    def test_report_uses_scenario_lag_for_alternative(self):
        case = dict(id="slow", frames=1, events=[], latch_us=3400, thrust_tau_ms=250,
                    expect=dict(attempts=1, status="HORIZON"))
        ends = [[0]*13 + [self.hold[i] if i < 6 else 0., 0.] for i in range(10)]
        sample = dict(frame=0, command=self.hold, end=ends, wire=[""]*3,
                      plant=[1, 4, 0, *self.body])
        data = json.dumps(sample).encode("ascii") + b"\n"
        with patch.object(fx, "Observer") as observed, \
                patch.object(fx, "decode", return_value=(0.,)*15 + self.up):
            observer = observed.return_value
            observer.status = "HORIZON"
            observer.network.epoch = [1]*3
            observer.frame.return_value = dict(sent=1, off_vector=1, held=0, different_source=0)
            results = fx.report(case, BytesIO(data))["peak_minima"]
        self.assertEqual(results["thrust_request_norm_n"]["value"], 100.)
        expected = 100.*(1.-math.exp(-.0016/.25))*math.hypot(4., .7, .08)
        self.assertAlmostEqual(results["moment_norm_nm"]["value"], expected, delta=1.e-7)
        with self.assertRaisesRegex(ValueError, "thrust_tau_ms"):
            fx.report(dict(case, thrust_tau_ms=False), BytesIO(data))

    def test_report_preserves_previous_target_across_a_hold(self):
        # Isolate the report's history from the separate ballot decoder.
        # A held request and the thrust reached so far are deliberately distinct.
        timing = 3400
        case = dict(id="held", frames=3, events=[], latch_us=timing,
                    expect=dict(attempts=3, status="HORIZON"))
        rows, state, old = [], self.body, self.hold
        for k, target in enumerate((self.up, self.up, self.hold)):
            state = fx.model.predict(state, target, 0, latch_us=timing, previous_command=old)
            ends = [[0]*13 + [target[j], target[6+j]] for j in range(6)]
            ends += [[0]*13 + [value, 0.] for value in target[12:]]
            rows.append(dict(frame=k, command=target, end=ends, wire=[""]*3,
                             plant=[k+1, 4 if k == 2 else 1, fx.model.limit_mask(state), *state]))
            old = target
        data = BytesIO(b"".join(json.dumps(row).encode("ascii") + b"\n" for row in rows))
        with patch.object(fx, "Observer") as observed, \
                patch.object(fx, "decode", return_value=(0.,)*15 + self.hold), \
                patch.object(fx, "difference", wraps=fx.difference) as compare:
            observer = observed.return_value
            observer.status = "HORIZON"
            observer.network.epoch = [1]*3
            observer.frame.side_effect = [dict(sent=1, off_vector=1, held=0, different_source=0),
                                          dict(sent=0),
                                          dict(sent=1, off_vector=0, held=0, different_source=0)]
            result = fx.report(case, data)
        self.assertEqual(result["no_offers"], 1)
        self.assertEqual([call.kwargs for call in compare.call_args_list],
                         [dict(latch_us=timing, previous_command=cmd) for cmd in (self.hold, self.up)])
        self.assertNotEqual(rows[1]["plant"][19], self.up[0])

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
