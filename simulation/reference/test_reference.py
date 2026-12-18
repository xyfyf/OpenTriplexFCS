# SPDX-License-Identifier: GPL-3.0-or-later
"""Physical special cases and negative tests for the offline trace checker."""
from io import BytesIO
import json
import math
import unittest

if __package__:
    from . import check, dynamics as model
else:
    import check
    import dynamics as model


class Physics(unittest.TestCase):
    def test_level_flow(self):
        # A 90 degree yaw maps east velocity to body forward. At zero angle
        # of attack and no propulsive force the wing alone supplies lift.
        body = (0., 0., 0., 0., 20., 0., math.sqrt(.5), 0., 0., math.sqrt(.5), 0., 0., 0.)
        force, moment, pressure = model.loads(body, (0.,)*16, model.rotation(body[6:10]))
        self.assertAlmostEqual(pressure, 245.)
        self.assertAlmostEqual(force[0], -3430.*(.04 + .065*.22**2) - .95*245.)
        self.assertAlmostEqual(force[1], 0.)
        self.assertAlmostEqual(force[2], -3430.*.22)
        self.assertLess(max(map(abs, moment)), 1e-10)

    def test_station_wrench(self):
        body = model.initial()[:13]
        # Station 0 is 4 m left and 0.7 m forward. Upward force gives
        # positive roll, pitch and yaw, with a 0.08 m reaction arm.
        act = (100.,) + (0.,)*15
        f, m, pressure = model.loads(body, act, model.rotation(body[6:10]))
        self.assertEqual((f, m, pressure), ((0., 0., -100.), (400., 70., 8.), 0.))
        tilted = act[:6] + (math.pi/2,) + act[7:]
        f, m, _ = model.loads(body, tilted, model.rotation(body[6:10]))
        self.assertAlmostEqual(f[0], 100.)
        self.assertAlmostEqual(m[0], -8.)
        self.assertAlmostEqual(m[2], 400.)

    def test_descent(self):
        # Still air with zero thrust gives dv/dt = g - k*v^2.
        state = model.initial()[:16] + (0.,)*20
        k = 1.225 * 2.5 / (2.*2400.)
        for _ in range(150):
            state = model.predict(state, (0.,)*16, 0)
        t = 150 * model.DT
        u = math.sqrt(k*model.G)*t
        self.assertAlmostEqual(state[2], math.log(math.cosh(u))/k, places=9)
        self.assertAlmostEqual(state[5], math.sqrt(model.G/k)*math.tanh(u), places=9)

    def test_yaw(self):
        # Equal-and-opposite offsets cancel lift, roll and pitch increments.
        # The four incremental reaction moments add to 456 N m.
        x = model.initial()
        delta = (850., -2000., 0., -850., 2000., 0.)
        actual = tuple(t + d for t, d in zip(x[16:22], delta)) + (0.,)*10
        x = x[:16] + actual + x[32:]
        for _ in range(200):
            x = model.predict(x, actual, 0)
        self.assertAlmostEqual(x[12], 456./8700., places=11)
        self.assertAlmostEqual(x[35], .5*456./8700., places=11)
        self.assertLess(max(map(abs, x[:6])), 1.e-10)

    def test_physical_loss_and_slew(self):
        start = model.initial()
        command = start[16:32]
        state = model.predict(start, command, 1)
        self.assertAlmostEqual(state[16], command[0]*math.exp(-.005/.045), places=10)
        self.assertEqual(state[17:22], command[1:6])
        self.assertLess(state[10], 0.)
        self.assertGreater(model.predict(state, command, 0)[16], state[16])
        # 0.05 rad above the exponential region at 2.5 rad/s lasts 20 ms.
        for sign in (-1., 1.):
            target = sign*.175
            self.assertAlmostEqual(model.follow(0., target, .01, .05, 2.5), sign*.025)
            self.assertAlmostEqual(model.follow(0., target, .02, .05, 2.5), sign*.05)
            self.assertAlmostEqual(model.follow(0., target, .07, .05, 2.5),
                                   target - sign*.125/math.e)

    def test_convergence_under_asymmetric_loss(self):
        start = model.initial()
        command = start[16:32]
        outcomes = []
        for substeps in (1, 2, 4, 16):
            state = start
            for _ in range(20):
                state = model.predict(state, command, 1, substeps)
            outcomes.append(state[2])
        errors = [abs(d - outcomes[-1]) for d in outcomes[:-1]]
        self.assertGreater(errors[0], 5.*errors[1])
        self.assertGreater(errors[1], 5.*errors[2])


def sample(frame, status, state, command, step=None):
    outputs = [[0]*13 + [command[i], command[6+i]] for i in range(6)]
    outputs += [[0]*13 + [s, 0.] for s in command[12:16]]
    return {"frame": frame, "end": outputs, "command": list(command),
            "plant": [frame + 1 if step is None else step, status, model.limit_mask(state), *state]}


def hover(n):
    state = model.initial()
    return [sample(i, 4 if i+1 == n else 1, state, state[16:32]) for i in range(n)]


def verify(rows, frames=None, events=None):
    data = b"".join(json.dumps(r).encode("ascii") + b"\n" for r in rows)
    case = {"id": "unit", "frames": frames or len(rows), "events": events or []}
    return check.verify(case, BytesIO(data))


class Trace(unittest.TestCase):
    def test_complete_and_partial_windows(self):
        rows = hover(225)
        rows[0].update(height_source=[0, 0, 0], primary_down=[0., 0., 0.])
        report = verify(rows)
        self.assertEqual(report["compared"], 225)
        self.assertEqual(report["windows"], 3)
        self.assertEqual(set(report["max_abs_at_window_step"]), {"1", "10", "50", "100"})

    def test_tampering(self):
        for column, error, message in ((13, .001, "omega_radps"), (19, 1., "thrust_N"),
                                       (6, .05, "velocity_mps"), (35, 1., "pressure_Pa")):
            with self.subTest(column=column):
                rows = hover(3)
                rows[1]["plant"][column] += error
                with self.assertRaisesRegex(ValueError, "frame 1: single " + message):
                    verify(rows)
        rows = hover(3)
        rows[1]["command"][0] += 1.
        with self.assertRaisesRegex(ValueError, "mixed command"):
            verify(rows)

    def test_accumulation(self):
        # Each local thrust residual is below the single-step tolerance.
        # The 100-step replay has no access to the injected intermediate drift.
        rows = hover(100)
        drift = 0.
        for r in rows:
            drift = drift*math.exp(-.005/.045) + .00018
            r["plant"][19] += drift
        with self.assertRaisesRegex(ValueError, "window thrust_N"):
            verify(rows)

    def test_station_mask_and_traces(self):
        events = [{"kind": "station-loss", "stations": i, "start": 1, "end": 2}
                  for i in (1, 2, 2)]
        self.assertEqual([check.failure_mask(events, k) for k in range(3)], [0, 3, 0])
        with self.assertRaisesRegex(ValueError, "frame 1: single"):
            verify(hover(3), events=events)
        rows = hover(2)
        with self.assertRaisesRegex(ValueError, "missing"):
            verify(rows[:1], frames=2)
        with self.assertRaisesRegex(ValueError, "follows terminal"):
            verify(rows + rows, frames=2)
        for index, bad in ((0, 5), (1, 3), (2, 8), (3, math.nan), (9, 0.), (19, True),
                           (35, -1e-8), (37, math.tau)):
            with self.subTest(index=index):
                rows = hover(2)
                rows[0]["plant"][index] = bad
                with self.assertRaises(ValueError):
                    verify(rows)

    def test_numeric_preservation(self):
        # A synthetic differential request reaches the body-rate ceiling.
        command = (0.,)*3 + (7000.,)*3 + (0.,)*10
        state = model.initial()
        rows = []
        for frame in range(120):
            next_state = model.predict(state, command, 0)
            if next_state is None:
                rows.append(sample(frame, 3, state, command, step=frame))
                break
            state = next_state
            rows.append(sample(frame, 1, state, command))
        report = verify(rows, frames=120)
        self.assertEqual(report["status"], "NUMERIC")
        self.assertEqual(report["attempts"], report["compared"] + 1)
        rows[-1]["plant"][3] += .001
        with self.assertRaisesRegex(ValueError, "changed the saved sample"):
            verify(rows, frames=120)


if __name__ == "__main__":
    unittest.main()
