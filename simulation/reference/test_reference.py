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

    def test_latch_boundaries_full_request_and_frame_start_loss(self):
        start = model.initial()
        prior = (5100.,)*6 + (.5,)*6 + (.6,)*4
        command = (2400.,)*6 + (0.,)*6 + (-.6,)*4
        for latch in (3200, 4000, 4999):
            with self.subTest(latch=latch):
                state = model.predict(start, command, 1, latch_us=latch, previous_command=prior)
                a, b = latch / 1e6, (5000-latch) / 1e6
                # The failed station decays from the beginning of the old
                # command interval. All other stations keep their old targets.
                self.assertAlmostEqual(state[16], start[16]*math.exp(-.005/.045), places=10)
                before = 5100. + (start[17]-5100.)*math.exp(-a/.045)
                for thrust in state[17:22]:
                    self.assertAlmostEqual(thrust, 2400. + (before-2400.)*math.exp(-b/.045), places=10)
                for tilt in state[22:28]:
                    self.assertAlmostEqual(tilt, .45*a*math.exp(-b/.18), places=14)
                for surface in state[28:32]:
                    self.assertAlmostEqual(surface, 2.5*(a-b), places=14)

    def test_latch_requires_previous_request_and_valid_time(self):
        x = model.initial()
        cmd = model.HOVER_REQUEST
        for invalid in (True, False, 3200., 0.5, -1, 1, 3199, 5000, None):
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, "latch"):
                model.predict(x, cmd, 0, latch_us=invalid, previous_command=cmd)
        for prior in (None, cmd[:-1], cmd + (0.,)):
            with self.assertRaisesRegex(ValueError, "previous command"):
                model.predict(x, cmd, 0, latch_us=3500, previous_command=prior)
        self.assertEqual(model.predict(x, cmd, 1), model.predict(x, cmd, 1, latch_us=0,
                                                                previous_command=(0.,)*16))

    def test_thrust_time_constant_range_and_default(self):
        initial = model.HOVER_REQUEST
        request = (6500.,)*6 + (.3,)*6 + (-.1,)*4
        baseline = model.effectors(initial, request, 1, .005)
        for ms in range(45, 251):
            actual = model.effectors(initial, request, 1, .005, thrust_tau_ms=ms)
            decay = math.exp(-5./ms)
            self.assertAlmostEqual(actual[0], initial[0]*decay, places=10)
            self.assertAlmostEqual(actual[1], 6500. + (initial[1]-6500.)*decay, places=10)
            self.assertEqual(actual[6:], baseline[6:])
        self.assertEqual(baseline, model.effectors(initial, request, 1, .005, thrust_tau_ms=45))
        start = model.initial()
        for invalid in (False, True, None, "45", 45., 44, 251, math.nan):
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, "thrust_tau_ms"):
                model.predict(start, request, 1, thrust_tau_ms=invalid)
        for latch in (0, 3500):
            opts = dict(latch_us=latch, previous_command=initial)
            self.assertEqual(model.predict(start, request, 1, **opts),
                             model.predict(start, request, 1, thrust_tau_ms=45, **opts))

    def test_slow_thrust_lag_both_sides_of_latch(self):
        start = model.initial()
        old, new = ((x,)*6 + (0.,)*10 for x in (6100., 1200.))
        for ms in (46, 127, 250):
            for latch in (3200, 3500, 4999):
                before = 6100. + (start[16]-6100.)*math.exp(-latch/(1000*ms))
                expected = 1200. + (before-1200.)*math.exp(-(5000-latch)/(1000*ms))
                for n in (1, 2, 8):
                    x = model.predict(start, new, 1, n, latch_us=latch, previous_command=old,
                                      thrust_tau_ms=ms)
                    self.assertAlmostEqual(x[16], start[16]*math.exp(-5./ms), places=10)
                    self.assertAlmostEqual(x[17], expected, places=10)
                    recovered = model.predict(x, new, 0, n, thrust_tau_ms=ms)
                    self.assertAlmostEqual(recovered[16], 1200. + (x[16]-1200.)*math.exp(-5./ms),
                                           places=10)


def sample(frame, status, state, command, step=None):
    outputs = [[0]*13 + [command[i], command[6+i]] for i in range(6)]
    outputs += [[0]*13 + [s, 0.] for s in command[12:16]]
    return {"frame": frame, "end": outputs, "command": list(command),
            "plant": [frame + 1 if step is None else step, status, model.limit_mask(state), *state]}


def hover(n):
    state = model.initial()
    return [sample(i, 4 if i+1 == n else 1, state, state[16:32]) for i in range(n)]


def verify(rows, frames=None, events=None, **options):
    data = b"".join(json.dumps(r).encode("ascii") + b"\n" for r in rows)
    case = {"id": "unit", "frames": frames or len(rows), "events": events or [], **options}
    return check.verify(case, BytesIO(data))


class Trace(unittest.TestCase):
    def test_independent_lagged_yaw_across_windows(self):
        # This differential pattern preserves lift, roll and pitch. Exact
        # integration of the exponentially changing 456 N m yaw moment gives
        # attitude and rate without using the prediction or actuator code.
        trim = model.HOVER_REQUEST
        change = (850., -2000., 0., -850., 2000., 0.) + (0.,)*10
        for ms, latch in ((100, 0), (250, 3500)):
            tau = ms / 1000.
            x = old = yaw = rate = 0.
            rows = []
            for k in range(205):
                request = 1. if k % 50 < 25 else -.5
                for target, dt in ((old, latch/1e6), (request, (5000-latch)/1e6)):
                    area = tau*(1. - math.exp(-dt/tau))
                    impulse = target*dt + (x-target)*area
                    integral = target*dt**2/2. + (x-target)*tau*(dt-area)
                    yaw += dt*rate + 456./8700.*integral
                    rate += 456./8700.*impulse
                    x = target + (x-target)*math.exp(-dt/tau)
                cmd = tuple(a + request*b for a, b in zip(trim, change))
                actual = tuple(a + x*b for a, b in zip(trim, change))
                state = ((0.,)*6 + (math.cos(yaw/2.), 0., 0., math.sin(yaw/2.), 0., 0., rate,
                                   0., 0., -model.G) + actual + (0., 0., 0., yaw))
                rows.append(sample(k, 4 if k == 204 else 1, state, cmd))
                old = request
            result = verify(rows, latch_us=latch, thrust_tau_ms=ms)
            self.assertEqual((result["windows"], result["compared"]), (3, 205))
            self.assertLess(result["peaks"]["window"]["thrust_N"]["max_abs"], 1.e-9)
            self.assertLess(result["peaks"]["window"]["omega_radps"]["max_abs"], 1.e-9)
            with self.assertRaisesRegex(ValueError, "frame 0: single"):
                verify(rows, latch_us=latch)

    def test_analytic_hover_slew_across_window_reset(self):
        # At hover the surfaces produce no loads. This trace uses the exact
        # first-order solution without calling the reference integrator.
        neutral = model.initial()
        for latch in (3200, 4999):
            x, old = 0., 0.
            rows = []
            for k in range(205):
                request = .06 if k % 2 == 0 else -.04
                mid = old + (x-old)*math.exp(-latch/50000.)
                x = request + (mid-request)*math.exp(-(5000-latch)/50000.)
                command = model.HOVER_REQUEST[:12] + (request,)*4
                state = neutral[:28] + (x,)*4 + neutral[32:]
                rows.append(sample(k, 4 if k == 204 else 1, state, command))
                old = request
            result = verify(rows, latch_us=latch)
            self.assertEqual(result["windows"], 3)
            self.assertLess(result["peaks"]["window"]["surface_rad"]["max_abs"], 1e-15)
            with self.assertRaisesRegex(ValueError, "frame 0: single surface_rad"):
                verify(rows)
            # Simulate resetting the previous request to actual feedback at
            # frame 100. The current command and both endpoint words agree.
            prev = rows[99]["plant"][31]
            wrong = .06 + (prev-.06)*math.exp(-(5000-latch)/50000.)
            rows[100]["plant"][31] = wrong
            with self.assertRaisesRegex(ValueError, "frame 100: single surface_rad"):
                verify(rows, latch_us=latch)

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
