# SPDX-License-Identifier: GPL-3.0-or-later
"""Independent synthetic input and tamper tests. No native build required."""
from copy import deepcopy
import math
import unittest

from audit import Observer
from descent_check import DescentCheck
from rate_check import RateCheck
import test_descent_check as fixtures


def _idle_rate():
    return [0, 0, 0, 0, 0, 0, 0, 0., 0.]


def _stationary(count=40):
    state = RateCheck()
    for k in range(count):
        state = state.advance(k, 0., 0., 0., 0., True, True)
    return state


def _stepped(age=3, value=.9):
    state = _stationary()
    for k in range(40, 40+age):
        state = state.advance(k, value, value, 0., 0., True, False)
    return state


class RateMeasurements(unittest.TestCase):
    def test_static_start_and_permanent_loss_of_anchor(self):
        for p, d, z, accel, fresh, trusted in (
                (.051, .05, 0., 0., True, True), (.05, .051, 0., 0., True, True),
                (0., 0., -.0101, 0., True, True), (0., 0., 0., 35., True, True),
                (0., 0., 0., 0., False, True), (0., 0., 0., 0., True, False)):
            state = RateCheck().advance(0, p, d, z, accel, fresh, trusted)
            state.verify(_idle_rate(), False)
            state.advance(1, 0., 0., 0., 0., True, True).verify(_idle_rate(), False)
        edge = RateCheck().advance(0, -.05, -.05, .01, 0., True, True)
        edge.verify([1, 1, 0, 0, 0, 0, 0, -.05, 0.], False)
        for k, accel, valid in ((44, 0., True), (43, 0., False), (43, -35., True)):
            state = _stepped().advance(k, .9, .9, 0., accel, valid, False)
            state.verify([0, 0, 0, 0, 0, 1, 0, 0., 0.], False)
            state.advance(k+1, 0., 0., 0., 0., True, True).verify(_idle_rate(), False)

    def test_joint_step_requires_two_innovations_and_forty_trusted_samples(self):
        for count, p, d, trusted in ((39, .9, .9, False), (40, .9, .9, True),
                                      (40, .205, .205, False), (40, -.205, -.205, False),
                                      (40, .9, 0., False), (40, 0., -.9, False),
                                      (40, .9, .853, False), (40, .9, -.9, False)):
            with self.subTest(count=count, primary=p, doppler=d):
                step = _stationary(count).advance(count, p, d, 0., 0., True, trusted)
                self.assertEqual((step.age, step.clean), (0, 0))
        for value in (-.9, -.205001, .205001, .9):
            for age in (1, 2, 3, 4):
                state = _stepped(age, value)
                state.verify([1, 40, age, int(age >= 3), 0, 0, 0, 0., 0.], False)

    def test_joint_recovery_does_not_authorize_a_new_step(self):
        state = RateCheck()
        for k in range(90):
            # Both rates biased from launch, with coherent tracker motion.
            state = state.advance(k, .9, .9, .0045*k, 0., True, True)
        state.advance(90, 0., 0., .405, 0., True, False).verify(_idle_rate(), False)
        state = _stationary()
        for k in range(40, 340):
            speed = .001*(k-40)
            state = state.advance(k, speed, speed, speed*(k-40)*.0025, 0., True, True)
        self.assertEqual(state.clean, 0)
        self.assertEqual(state.advance(340, 0., 0., .225, 0., True, False).age, 0)

    def test_short_rate_disagreement_preserves_cold_imu_history(self):
        state = _stationary().advance(40, .08, 0., 0., 0., True, True)
        state.verify([1, 0, 0, 0, 0, 0, 0, 0., 0.], False)
        for k in range(41, 81):
            state = state.advance(k, 0., 0., 0., 0., True, True)
        self.assertEqual(state.clean, 40)
        self.assertEqual(state.advance(81, .9, .9, 0., 0., True, False).age, 1)

    def test_acceleration_during_step_and_independent_rolling_correction(self):
        state = _stationary()
        for age in (1, 2, 3):
            # Acceleration changes from zero to two m/s² at the step.
            velocity = .01*age - .005
            state = state.advance(39+age, .9+velocity, .9+velocity, 0., 2., True, False)
            state.verify([1, 40, age, int(age == 3), 0, 0, 0, velocity, velocity], False)
        state = _stepped(39)
        # One 2 mm tracker count in 200 ms, filtered at 0.1 per frame.
        for age in range(40, 80):
            state = state.advance(39+age, .9, .9, .002, 0., True, False)
            expected = .01*(1.-.9**(age-39))
            self.assertAlmostEqual(state.output, expected, places=13)
            self.assertEqual(state.integrated, 0.)
        state = state.advance(119, .9, .9, .002, 0., True, False)
        self.assertAlmostEqual(state.output, .9*expected, places=13)

    def test_refusal_recovery_and_expiry_are_distinct_pulses(self):
        state = _stepped()
        for p, d, z in ((.9, .9, .004), (.9, .81, 0.), (.96, .96, 0.), (0., .9, 0.)):
            rejected = state.advance(43, p, d, z, 0., True, False)
            rejected.verify([1, 0, 0, 0, 0, 1, 0, 0., 0.], False)
            self.assertFalse(rejected.advance(44, 0., 0., 0., 0., True, False).refusal)
        recovered = state.advance(43, 0., 0., 0., 0., True, False)
        recovered.verify([1, 0, 0, 0, 0, 0, 1, 0., 0.], False)
        self.assertFalse(recovered.advance(44, 0., 0., 0., 0., True, False).recovered)
        last = _stepped(1600)
        self.assertTrue(last.ready)
        last.advance(1640, .9, .9, 0., 0., True, False).verify(
            [1, 0, 0, 0, 0, 1, 0, 0., 0.], False)

    def test_tracker_cumulative_and_window_disagreement(self):
        state = _stepped(3)
        for k, z in ((43, .002), (44, .004)):
            state = state.advance(k, .9, .9, z, 0., True, False)
        self.assertTrue(state.refusal)  # Single increments both stayed under 3 mm.
        state = _stepped(200)
        for k, z in enumerate((.002, .004, .006, .008), 240):
            state = state.advance(k, .9, .9, z, 0., True, False)
        self.assertTrue(state.refusal)  # 8 mm exceeds only the 40-frame check.

    def test_inclusive_seven_mm_window_edge_with_quantized_positions(self):
        # At age 92 the two position residuals differ by exactly 0.007
        # in binary64. Differencing the displacements first gives the next
        # representable value and would incorrectly reject this sample.
        state = RateCheck()
        for k in range(40):
            state = state.advance(k, -.045, -.045, .01, 0., True, True)
        for age in range(1, 93):
            z = .01-.014*age/51 if age < 52 else -.006-.002*(age-52)/40
            state = state.advance(39+age, .855, .855, round(z*500)/500, 0., True, False)
        self.assertEqual(state.age, 92)
        self.assertTrue(state.ready)

    def test_telemetry_types_ranges_and_structural_zeros(self):
        state = _stepped()
        valid = [1, 40, 3, 1, 1, 0, 0, 0., 0.]
        state.verify(valid, True)
        for row in (None, valid[:-1], valid+[0], tuple(valid)):
            with self.assertRaises(ValueError):
                state.verify(row, True)
        for index in range(9):
            wrong = (False, -1, 1., 2, 41, 1601, None) if index < 7 else (
                0, True, math.nan, math.inf, 2e-10, None, "0")
            for value in wrong:
                row = valid.copy()
                row[index] = value
                with self.subTest(index=index, value=value), self.assertRaises(ValueError):
                    state.verify(row, True)
        for column in (7, 8):
            row = _idle_rate()
            row[column] = 1e-15
            with self.assertRaises(ValueError):
                RateCheck().verify(row, False)


def _backup_checker():
    return DescentCheck("endpoint", 6, coast=True, integrated=True, sustained=True,
                        coast_control=True, rate_backup=True)


def _rate_publication(k, *, loss=None, prediction=(0., 0., 0.), code=0, reset=0,
                      used=False, row=None, tracker_valid=True):
    """Only lane zero is sampled. All estimates are in NED."""
    item, offers, _, plant = loss if loss is not None else fixtures.sample(error=.19335)
    if loss is None:
        item["inertial"][0][1] = item["descent"][0][4] = 0.
    age = max(0, k-39)
    rate = .9 if age else 0.
    offers[0][5] = rate
    velocity, position, output = prediction
    source = 2 if age or reset else 0
    item.update(frame=k, status=[code, 5, 5], height_source=[source, 0, 0],
                coast_control=[None]*3)
    if row is None:
        row = [1, min(k+1, 40), age, int(age >= 3), int(used), 0, 0, velocity, output]
    item["rate_backup"] = [row, _idle_rate(), _idle_rate()]
    coast = [1, age, 0, position, velocity] if age <= 100 else [0]*5
    if code:
        offers = {}
        item["descent"][0] = item["allocation"][0] = None
    if code in (1, 5) or reset:
        coast = [0]*5
    if code in (1, 5):
        item["inertial"][0] = [0, 0.]
    item["coast"] = [coast, [0]*5, [0]*5]
    return (item, offers, reset, plant, [(0., rate), (0., 0.), (0., 0.)],
            [(rate, tracker_valid), (0., True), (0., True)])


def _rate_history(frames):
    check = _backup_checker()
    for k in range(frames):
        check.frame(*_rate_publication(k))
    return check


def _rate_loss_frames(start):
    # Six equal 160 N losses. Prior acceleration and tracker height are
    # zero. When start=140 the last 40 past endpoints also have zero height.
    accel = speed = position = filtered = 0.
    series = fixtures.IntegratedDetection.series(step=160.)[2:]
    series.append(fixtures.sample(measured=3040., active=1, ref=1.1))
    for j, frame in enumerate(series):
        next_accel = frame[0]["inertial"][0][1]
        next_speed = speed + .0025*(accel+next_accel)
        position += .0025*(speed+next_speed)
        if start == 140:
            filtered += .1*(-position/.2-filtered)
            if j >= 5:
                frame[1][0][2] = -12.
                frame[0]["descent"][0][8] = 2.557492091283274
        speed, accel = next_speed, next_accel
        yield _rate_publication(start+j, loss=frame, prediction=(speed, position, speed+filtered),
                                used=j >= 5)


class RatePublications(unittest.TestCase):
    def test_reference_at_confirmation_and_active_collective_only(self):
        for start in (40, 140):
            check = _rate_history(start)
            for j, args in enumerate(_rate_loss_frames(start)):
                item, offers = args[:2]
                packet_before = offers[0].copy()
                wrong = deepcopy(args)
                wrong[0]["rate_backup"][0][4] ^= 1
                with self.assertRaisesRegex(ValueError, "rate backup decision"):
                    check.frame(*wrong)
                if j == 5 and start == 140:
                    # The raw 0.9 m/s gives this other reference at -12 m.
                    wrong = deepcopy(args)
                    wrong[0]["descent"][0][8] = 2.713252378271533
                    with self.assertRaisesRegex(ValueError, "descent evidence"):
                        check.frame(*wrong)
                if j >= 5 and start == 40:
                    wrong = deepcopy(args)
                    # Demand evaluated with the raw 0.9 m/s instead of
                    # the local backup. The yaw cap changes as well.
                    wrong[0]["allocation"][0][1] = 22575.96
                    wrong[0]["allocation"][0][4] = 0.
                    with self.assertRaisesRegex(ValueError, "descent control"):
                        check.frame(*wrong)
                check.frame(*args)
                self.assertEqual(offers[0], packet_before)
                self.assertEqual(item["height_source"][0], 2)
                self.assertEqual(item["rate_backup"][0][4], int(j >= 5))

    def test_control_rejection_and_veto_advance_but_never_use_rate(self):
        check = _rate_history(40)
        for args in _rate_loss_frames(40):
            check.frame(*args)
        # Keep the last acceleration fixed and continue the extrapolation.
        speed, z = args[0]["coast"][0][4], args[0]["coast"][0][3]
        for k, code in ((47, 2), (48, 3)):
            following = speed+.005*.20665
            z += .0025*(speed+following)
            speed = following
            frame = _rate_publication(k, code=code, prediction=(speed, z, speed))
            frame[0]["inertial"][0][1] = .20665
            frame[0]["rate_backup"][0][4] = 1
            with self.assertRaisesRegex(ValueError, "rate backup decision"):
                check.frame(*frame)
            frame[0]["rate_backup"][0][4] = 0
            check.frame(*frame)
        self.assertTrue(check.rates[0].ready)

    def test_pause_restart_and_sensor_failure(self):
        check = _rate_history(43)
        with self.assertRaisesRegex(ValueError, "rate backup decision"):
            check.frame(*_rate_publication(43, code=5))
        check.frame(*_rate_publication(43, code=5, row=_idle_rate()))
        check.frame(*_rate_publication(44, reset=1, row=_idle_rate()))
        args = _rate_publication(45, row=_idle_rate())
        args[0]["coast"][0] = [0]*5
        check.frame(*args)
        forged = _rate_publication(46)
        forged[0]["coast"][0] = [0]*5
        with self.assertRaisesRegex(ValueError, "rate backup decision"):
            check.frame(*forged)
        check = _rate_history(43)
        refusal = [0, 0, 0, 0, 0, 1, 0, 0., 0.]
        check.frame(*_rate_publication(43, code=1, row=refusal))
        self.assertIsNone(check.rates[0].frame)

    def test_enabled_shape_and_lane_atomicity(self):
        for bad in (None, True, 1, "on"):
            with self.assertRaises(ValueError):
                DescentCheck("endpoint", coast=True, rate_backup=bad)
        for bad in (None, 1, "on"):
            with self.assertRaises(ValueError):
                DescentCheck("endpoint", coast=True, coast_control=True, rate_backup=bad)
        frame = _rate_publication(0)
        disabled = DescentCheck("endpoint", coast=True, coast_control=True)
        with self.assertRaisesRegex(ValueError, "unexpected rate backup"):
            disabled.frame(*frame[:-1])
        check = _backup_checker()
        for value in (None, [], [_idle_rate()]*4):
            bad = deepcopy(frame)
            bad[0]["rate_backup"] = value
            with self.assertRaises(ValueError):
                check.frame(*bad)
        with self.assertRaises(ValueError):
            check.frame(*frame[:-1])
        check.frame(*frame)
        second = _rate_publication(1)
        second[0]["rate_backup"][2][0] = 1
        with self.assertRaisesRegex(ValueError, "rate backup decision"):
            check.frame(*second)
        self.assertEqual(check.rates[0].frame, 0)
        second[0]["rate_backup"][2][0] = 0
        check.frame(*second)

    def test_vertical_audit_uses_perturbed_rates_and_preserves_packet(self):
        events = [dict(kind=kind, start=40, end=50, lanes=1, mmps=900)
                  for kind in ("primary-drift", "doppler-bias")]
        events.append(dict(kind="tracker-drop", start=43, end=44, lanes=1))
        case = dict(frames=50, events=events, height_check=True, rate_guard=True,
                    inertial_guard=True, dual_window=True, descent="endpoint",
                    confirm_frames=6, evidence_policy="sustained", coast_ms=500,
                    coast_control=True, rate_backup=True)
        witness = Observer(case)
        self.assertIn("rate_backup", witness.keys)
        self.assertNotIn("rate_backup", Observer(dict(case, rate_backup=False)).keys)
        with self.assertRaises(ValueError):
            Observer(dict(case, coast_control=False))
        for k in range(44):
            item, offers, reset, plant, _, _ = _rate_publication(k)
            witness.prior = plant
            item["nav_down"] = [[0., 0.] for _ in range(3)]
            position = max(0, k-40)*900/200000
            item["primary_down"] = [position, 0., 0.]
            offers[0][2] = position
            if k == 42:
                bad = deepcopy(offers)
                bad[0][5] = 0.
                with self.assertRaisesRegex(ValueError, "packet differs"):
                    witness.vertical(k, item, bad, reset)
            if k == 43:
                # The coasting position remains available briefly, while
                # a missing tracker invalidates the new backup immediately.
                item["rate_backup"][0] = [0, 0, 0, 0, 0, 1, 0, 0., 0.]
            witness.vertical(k, item, offers, reset)
            self.assertEqual(offers[0][5], .9 if k >= 40 else 0.)
            self.assertEqual(witness.descent.rates[0].ready, k == 42)


if __name__ == "__main__":
    unittest.main()
