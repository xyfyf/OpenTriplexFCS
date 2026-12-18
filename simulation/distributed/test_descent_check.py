# SPDX-License-Identifier: GPL-3.0-or-later
"""Synthetic publication sequences. No simulator, fixtures or native library."""
from copy import deepcopy
import math
import unittest

from descent_check import DescentCheck, _feedback, _uniform


def sample(station=0, measured=4000., *, count=0, active=0, ref=0., predicted=0.,
           observed=None, rate=None, sent=None, down=0., velocity=0., speed=0., error=0.):
    """Level attitude, zero tilt and arbitrary readback on one rotor."""
    plant = [0.] * 39
    plant[19:25] = [4000.] * 6
    plant[19+station] = measured
    accel = 9.80665 - (20000. + math.floor(measured*2. + .5)/2.) / 2400. + error
    observed = predicted if observed is None else observed
    p = observed if rate is None else rate
    cmd = list(sent) if sent is not None else [4000.] * 6
    if active:
        cmd[station] = 0.
    packet = [0., 0., down, 0., 0., velocity, 1., 0., 0., 0., p, 0., 0., 1.225, speed,
              *cmd, *([0.] * 10)]
    valid = int(not active or count > 0)
    row = [1 << station if count else 0, count, active, valid, accel*valid,
           abs(error)*valid, predicted, observed, ref]
    allocation = [0, 18735.96, -48000.*p, 0., (-1 if station == 0 else 1)*318.3377454545456,
                  0., 0., 0., 0.]
    item = dict(descent=[row, None, None], inertial=[[8, accel], [0, 0], [0, 0]],
                allocation=[allocation, None, None])
    return item, {0: packet}, 0, plant


def gap(reset=0):
    return dict(descent=[None]*3, inertial=[[0, 0]]*3, allocation=[None]*3), {}, reset, None


def coasting(args, source=0, evidence=None, instruments=(-12., .25)):
    item, offers, reset, plant = args
    item["height_source"] = [source, 2, 2]
    if evidence is None:
        evidence = [1, 0, 0, *instruments]
    item["coast"] = [evidence, [0]*5, [0]*5]
    return item, offers, reset, plant, [instruments, (0., 0.), (0., 0.)]


def prime(check, **kw):
    for _ in range(2):
        check.frame(*sample(**kw))


def confirmation(station=0, ref=1.1, **kw):
    # The lost thrust is 400, 760, 1084 N. The sums of the trapezoid
    # endpoints are 400, 1560 and 3404 N. Each unit contributes 1/480000 rad/s.
    sign = -1 if station == 0 else 1
    return sample(station, 2916., count=3, predicted=sign*3404/480000.,
                  active=1 << station, ref=ref, **kw)


def suspect(policy, station=0):
    check = DescentCheck(policy)
    prime(check)
    sign = -1 if station == 0 else 1
    check.frame(*sample(station, 3600., count=1, predicted=sign*400/480000.))
    check.frame(*sample(station, 3240., count=2, predicted=sign*1560/480000.))
    return check


class Detection(unittest.TestCase):
    def test_six_frames_and_no_early_confirmation(self):
        for j in (0, 3):
            check = DescentCheck("endpoint", confirm_frames=6)
            prime(check)
            sign = -1 if j == 0 else 1
            readings = (3600., 3240., 2916., 2624., 2362., 2126.)
            totals = (400, 1560, 3404, 5864, 8878, 12390)
            for n, (reading, total) in enumerate(zip(readings, totals), 1):
                if n == 3:
                    with self.assertRaises(ValueError):
                        check.frame(*confirmation(j))
                active = 1 << j if n == 6 else 0
                check.frame(*sample(j, reading, count=n, predicted=sign*total/480000.,
                                    active=active, ref=1.1 if active else 0.))

    def test_mirrored_trigger_and_frozen_reference(self):
        for policy in ("isolate", "direct", "local", "endpoint"):
            for j in (0, 3):
                with self.subTest(policy=policy, station=j):
                    check = suspect(policy, j)
                    ref = 0. if policy == "isolate" else 2.5929094522539167
                    check.frame(*confirmation(j, ref, down=-12., velocity=.25))
                    check.frame(*sample(j, active=1 << j, ref=ref))
                    bad = sample(j, active=1 << j, ref=1.1)
                    with self.assertRaises(ValueError):
                        check.frame(*bad)

    def test_no_evidence_for_interior_or_ambiguous_station(self):
        for j in (1, 2, 4, 5):
            check = DescentCheck("direct")
            prime(check)
            for actual in (3600., 3240., 2916.):
                check.frame(*sample(j, actual))
        check = DescentCheck("local")
        prime(check)
        item, offers, reset, plant = sample(measured=3600.)
        plant[22] = 3600.
        item["inertial"][0][1] = item["descent"][0][4] = 9.80665 - 23200./2400.
        check.frame(item, offers, reset, plant)

    def test_identity_change_starts_new_interval(self):
        check = DescentCheck("direct")
        prime(check)
        check.frame(*sample(0, 3600., count=1, predicted=-1/1200.))
        # Equal opposite moments cancel in this interval.
        check.frame(*sample(3, 3600., count=1, observed=1/1200., rate=0.))

    def test_gap_and_restart(self):
        check = suspect("local")
        check.frame(*gap())
        check.frame(*sample(measured=2916.))
        check.frame(*sample(measured=2624.))
        check = suspect("local")
        check.frame(*confirmation())
        check.frame(*gap())
        with self.assertRaises(ValueError):
            check.frame(*sample())
        item, offers, _, plant = sample()
        check.frame(item, offers, 1, plant)
        check.frame(*sample(measured=3600.))
        check.frame(*gap(reset=1))
        check.frame(*sample(measured=3240.))

    def test_rate_and_torque_agreement_required(self):
        for observed in (-.0007, 0., .007, -.005, -.01):
            check = suspect("direct")
            check.frame(*sample(measured=2916., count=3, predicted=-3404/480000.,
                                observed=observed))
            check.frame(*sample(measured=2624., count=4, predicted=-5864/480000.,
                                active=1, ref=1.1))

    def test_strict_confirmation_thresholds(self):
        # All three cases meet the agreement tolerance. Crossing just one
        # threshold leaves the detector unconfirmed.
        for loss, observed, active in ((280., -.00071, 0), (281., -.0007, 0), (281., -.00071, 1)):
            check = DescentCheck("direct")
            prime(check)
            for count, actual, total in ((1, 3920., 80.), (2, 3836., 324.)):
                check.frame(*sample(measured=actual, count=count, predicted=-total/480000.,
                                    observed=0.))
            check.frame(*sample(measured=4000.-loss, count=3, predicted=-(488.+loss)/480000.,
                                observed=observed, active=active, ref=active*1.1))

    def test_half_newton_gate_and_demand_floor(self):
        for old, actual, count in ((2000., 1967.75, 0), (2000., 1967.74, 1), (1500., 1450., 1)):
            check = DescentCheck("isolate")
            prime(check, measured=old, sent=[old] + [4000.]*5)
            now = 1967.5 if old == 2000. else 1450.
            predicted = -(8000. - old - now)/480000. if count else 0.
            check.frame(*sample(measured=actual, count=count, predicted=predicted))

    def test_tilt_gate_and_reaction_moment(self):
        for raw, encoded, count in ((.035024, .035, 1), (.035026, .03505, 0)):
            check = DescentCheck("direct")
            prime(check)
            moment = -1600.*math.cos(encoded) + 32.*math.sin(encoded)
            args = sample(measured=3600., count=count, predicted=moment*count/1920000.)
            item, _, _, plant = args
            plant[25:31] = [raw] * 6
            accel = 9.80665 - 23600.*math.cos(encoded)/2400.
            item["inertial"][0][1] = item["descent"][0][4] = accel
            check.frame(*args)

    def test_two_publication_floor_and_strict_gates(self):
        for measured, speed, error, low in ((3000., 0., 0., 4000.), (3960., 0., 0., 4000.),
                                            (3600., 3., 0., 4000.), (3600., 0., .071, 4000.),
                                            (3800., 0., 0., 3000.), (3100., 0., 0., 1499.)):
            check = DescentCheck("direct")
            check.frame(*sample(sent=[low] + [4000.]*5))
            check.frame(*sample())
            check.frame(*sample(measured=measured, speed=speed, error=error))

    def test_invalid_acceleration_and_independent_inertial_sample(self):
        check = DescentCheck("direct")
        prime(check)
        item, offers, reset, plant = sample(measured=3600.)
        item["descent"][0][3:6] = [0, 0., 0.]
        with self.assertRaises(ValueError):
            check.frame(item, offers, reset, plant)
        item["inertial"][0] = [0, 0.]
        check.frame(item, offers, reset, plant)
        item, offers, reset, plant = sample(measured=3240., count=1, predicted=-1160/480000.)
        item["inertial"][0] = [0, 0.]
        check.frame(item, offers, reset, plant)

    def test_first_frame_and_quantized_tilt_projection(self):
        check = DescentCheck("isolate")
        item, offers, reset, _ = sample()
        item["inertial"][0][1] = item["descent"][0][4] = .0004
        check.frame(item, offers, reset, None)
        item, offers, reset, plant = sample()
        plant[19:25] = [3999.75] * 6
        plant[25:31] = [.035021] * 6
        offers[0][6:10] = [math.cos(.05), 0., math.sin(.05), 0.]
        item["inertial"][0][1] = item["descent"][0][4] = 9.80665 - 10.*math.cos(.1-.035)
        check.frame(item, offers, reset, plant)


class Control(unittest.TestCase):
    def test_step_uses_last_sent_including_across_gap(self):
        for policy in ("local", "endpoint"):
            check = suspect(policy)
            sent = [4000., 4800., 3200., 4000., 4000., 4000.]
            check.frame(*confirmation(sent=sent))
            check.frame(*gap())
            sent[1:3] = [5600., 2400.]
            check.frame(*sample(active=1, ref=1.1, sent=sent))
            for j, value in ((1, 6400.001), (2, 1599.999)):
                bad = sample(active=1, ref=1.1, sent=sent)
                bad[1][0][15+j] = value
                with self.assertRaises(ValueError):
                    check.frame(*bad)

    def test_first_step_and_policy_distinctions(self):
        for policy in ("local", "endpoint", "direct", "isolate"):
            check = suspect(policy)
            args = confirmation(ref=0. if policy == "isolate" else 1.1)
            args[1][0][20] = 6000.
            if policy == "isolate":
                args[1][0][21] = .01
                args[0]["allocation"][0][1] = 1000.
            if policy in ("direct", "isolate"):
                check.frame(*args)
            else:
                with self.assertRaises(ValueError):
                    check.frame(*args)

    def test_each_target_and_each_tilt(self):
        check = suspect("direct", 3)
        for field in range(1, 5):
            args = confirmation(3)
            args[0]["allocation"][0][field] += .01
            with self.assertRaises(ValueError):
                check.frame(*args)
        for j in (18, *range(21, 27)):
            args = confirmation(3)
            args[1][0][j] = .001
            with self.assertRaises(ValueError):
                check.frame(*args)
        check.frame(*confirmation(3))

    def test_original_bounds_and_upper_reference(self):
        check = suspect("direct")
        for j, value in ((16, 7000.1), (20, -.01), (27, -.6001)):
            args = confirmation()
            args[1][0][j] = value
            with self.assertRaises(ValueError):
                check.frame(*args)
        check.frame(*confirmation(ref=3.8, down=-60., velocity=-1.))
        item, offers, reset, plant = sample(active=1, ref=3.8, velocity=3.3)
        item["allocation"][0][1:5] = [21135.96, 0., 0., 0.]
        check.frame(item, offers, reset, plant)

    def test_attitude_rates_speed_gain_and_force_cap(self):
        check = suspect("direct")
        check.frame(*confirmation())
        for speed, blend in ((12., 0.), (22., .5), (34., 1.)):
            item, offers, reset, plant = sample(active=1, ref=1.1, velocity=2., speed=speed)
            packet = offers[0]
            # Orientation Rz(.1) Ry(-.2) Rx(.3).
            packet[6:10] = [.981856172866081, .15343930202422357,
                            -.09115754934299071, .06407134770607116]
            packet[10:13] = [.01, -.02, .03]
            yaw = -8700.*((1.08 + 2.72*blend)*.1 + (1.8 + 1.4*blend)*.03) - .28
            item["allocation"][0][1:5] = [23500., -52320., 45880., yaw]
            check.frame(item, offers, reset, plant)

    def test_lane_isolation_and_atomic_validation(self):
        check = suspect("local")
        item, offers, reset, plant = confirmation()
        other, other_offers, _, _ = sample(measured=2916.)
        for key in item:
            item[key][1] = other[key][0]
        offers[1] = other_offers[0]
        bad = deepcopy(item)
        bad["descent"][1][0] = 1
        with self.assertRaises(ValueError):
            check.frame(bad, offers, reset, plant)
        check.frame(item, offers, reset, plant)


class Coast(unittest.TestCase):
    def ready(self):
        check = DescentCheck("direct", coast=True)
        for args in (sample(), sample(), sample(0, 3600., count=1, predicted=-400/480000.),
                     sample(0, 3240., count=2, predicted=-1560/480000.)):
            check.frame(*coasting(args))
        return check

    def test_confirmation_corrects_only_position_once(self):
        # The first predicted position and velocity follow from the previous
        # tracker (-12 m), doppler (.25 m/s) and the last two accelerations.
        z, v = -11.998747614791666, .25095408333333336
        for position, used, ref in ((-11., 1, 2.629596448339527), (-13., 1, 2.6387361487051657),
                                    (z+.1, 0, 2.61891069401877)):
            check = self.ready()
            args = confirmation(ref=ref, down=position, velocity=.5)
            row = [1, 1, used, z, v]
            bad = coasting(deepcopy(args), 2, [1, 1, 1-used, z, v])
            with self.assertRaises(ValueError):
                check.frame(*bad)
            check.frame(*coasting(args, 2, row))
            self.assertEqual((args[1][0][2], args[1][0][5]), (position, .5))
            # After confirmation the inertial history still advances, while
            # the reference and used bit are no longer reconsidered.
            next_row = [1, 2, 0, -11.997489615416667, .2522456666666667]
            after = sample(0, 2916., active=1, ref=ref, down=-10.)
            check.frame(*coasting(after, 2, next_row))

    def test_sixth_frame_and_strict_fifteen_centimetre_threshold(self):
        for offset, used in ((.15, 0), (-.15, 0), (.150001, 1), (-.150001, 1)):
            check = DescentCheck("endpoint", confirm_frames=6, coast=True)
            check.frame(*coasting(sample()))
            check.frame(*coasting(sample()))
            for n, (force, total) in enumerate(((3600., 400), (3240., 1560), (2916., 3404),
                                                (2624., 5864)), 1):
                check.frame(*coasting(sample(0, force, count=n, predicted=-total/480000.)))
            # The two acceleration samples reverse the sign of the initial
            # velocity, leaving the trapezoidal displacement at zero.
            anchor = sample(0, 2362., count=5, predicted=-8878/480000.)
            final = sample(0, 2126., count=6, predicted=-12390/480000., active=1,
                           ref=1.1, down=offset)
            for args, accel in ((anchor, .50), (final, .54)):
                row = args[0]["descent"][0]
                row[4:6] = [accel, abs(row[4]-accel)]
                args[0]["inertial"][0][1] = accel
            check.frame(*coasting(anchor, instruments=(0., -.0013)))
            check.frame(*coasting(final, 2, [1, 1, used, 0., .0013]))

    def test_no_substitution_on_fresh_anchor_or_expired_history(self):
        check = self.ready()
        check.frame(*coasting(confirmation(ref=2.4794699687758612, down=-11., velocity=.5), 1))
        check = DescentCheck("local", coast=True)
        for args in (sample(), sample(), sample(0, 3600., count=1, predicted=-400/480000.),
                     sample(0, 3240., count=2, predicted=-1560/480000.), confirmation()):
            check.frame(*coasting(args, 2, [0]*5))

    def test_unpublished_measurements_and_exact_half_second(self):
        check = DescentCheck("endpoint", coast=True)
        # Constant acceleration has a closed-form position at each tick.
        for n in range(103):
            args = gap()
            args[0]["inertial"][0] = [8, 2.]
            t = n/200.
            row = [1, n, 0, -2.+.25*t+t*t, .25+2.*t] if n <= 100 else [0]*5
            if n in (1, 100):
                forged = [*row[:2], 1, *row[3:]]
                with self.assertRaises(ValueError):
                    check.frame(*coasting(deepcopy(args), 2, forged))
            check.frame(*coasting(args, 2 if n else 0, row, (-2., .25)))
        check.frame(*coasting(sample(), 1))

    def test_missing_acceleration_clears_history_and_restart_is_permanent(self):
        check = DescentCheck("local", coast=True)
        check.frame(*coasting(sample()))
        check.frame(*coasting(gap(), 2, [0]*5))
        check.frame(*coasting(sample(), 2, [0]*5))
        check.frame(*coasting(sample(), 1))
        check.frame(*coasting(gap(reset=1), 0, [0]*5))
        for source in (0, 1, 2):
            with self.assertRaises(ValueError):
                check.frame(*coasting(sample(), source))
            args = coasting(sample(), source, [0]*5)
            args[0]["inertial"][1] = [8, .1]
            args[0]["height_source"][1] = 0
            args[0]["coast"][1] = [1, 0, 0, 0., 0.]
            check.frame(*args)

    def test_invalid_fields_and_mode_combinations(self):
        for frames in (None, False, 3., 0, 4, 7):
            with self.assertRaises(ValueError):
                DescentCheck("direct", frames)
        for policy, value in (("isolate", True), ("local", 500), ("direct", None)):
            with self.assertRaises(ValueError):
                DescentCheck(policy, coast=value)
        with self.assertRaises(ValueError):
            DescentCheck("local").frame(*coasting(sample()))
        check = DescentCheck("local", coast=True)
        with self.assertRaises(ValueError):
            check.frame(*sample())
        for j, wrong in enumerate((0, 1, 1, -10., .251)):
            for value in (wrong, True, None, float("nan"), float("inf")):
                args = coasting(sample())
                args[0]["coast"][0][j] = value
                with self.assertRaises(ValueError):
                    check.frame(*args)
        for bad in ([], [None]*3, [(0., None)]*3, [(0.,)]*3):
            with self.assertRaises(ValueError):
                check.frame(*coasting(sample())[:4], bad)


class ReadbackNoise(unittest.TestCase):
    @staticmethod
    def frame(total, **settings):
        args = sample(**settings)
        args[0]["status"] = [0, 1, 1]
        args[0]["descent"][0][5] = abs(total-24000.)/2400.
        return args

    def test_counter_words_and_prequantization_clipping(self):
        # Independent unsigned 32-bit vectors at the first and last ticks.
        for lane, tick, words in (
                (0, 0, (639218475, 1238719078, 1476846795, 612073146, 1712683782, 369484709)),
                (2, 27599, (2948770162, 839612635, 953369919, 2515974647, 3339529213, 3853694834))):
            actual = tuple((_uniform(lane, tick, j)+1.) * 2**31 for j in range(6))
            self.assertEqual(actual, words)
        # Initial hover is 3922.66 N per station before the encoder.
        self.assertEqual(_feedback(None, 0, 0, 50)[0],
                         (3887.5, 3901.5, 3907., 3887., 3912.5, 3881.5))
        plant = sample()[3]
        plant[19:25] = [7000., 0.]*3
        self.assertEqual(_feedback(plant, 1, 0, 50)[0], (7000., 0., 7000., 44., 7000., 39.5))

    def test_noise_levels_and_independent_lane_readback(self):
        for amplitude, total in ((0, 24000.), (5, 23984.5), (25, 23920.5), (50, 23841.5)):
            DescentCheck("direct", 3, False, amplitude).frame(*self.frame(total))
        check = DescentCheck("local", noise_n=50)
        item, offers, reset, plant = self.frame(23841.5)
        for i, total in ((1, 24162.), (2, 23984.5)):
            frame = self.frame(total)
            for key in item:
                item[key][i] = frame[0][key][0]
            offers[i] = frame[1][0]
        wrong = deepcopy(item)
        wrong["descent"][2] = wrong["descent"][0]
        with self.assertRaises(ValueError):
            check.frame(wrong, offers, reset, plant)
        check.frame(item, offers, reset, plant)

    def test_missing_publications_pause_and_generation_reset(self):
        check = DescentCheck("endpoint", noise_n=50)
        check.frame(*self.frame(23841.5))
        for code in (5, 5):
            args = gap()
            args[0]["status"] = [code, 1, 1]
            check.frame(*args)
        check.frame(*self.frame(24103.5))  # local tick 1
        for code in (1, 2, 3):
            args = gap()
            args[0]["status"] = [code, 1, 1]
            check.frame(*args)
        check.frame(*self.frame(23956.5))  # local tick 5
        item, offers, _, plant = self.frame(23841.5)
        check.frame(item, offers, 1, plant)
        args = gap(reset=1)
        args[0]["status"] = [1, 1, 1]
        check.frame(*args)
        check.frame(*self.frame(24103.5))

    def test_noise_affects_candidate_and_integrated_roll(self):
        check = DescentCheck("local", noise_n=50)
        check.frame(*self.frame(23841.5))
        check.frame(*self.frame(24103.5))
        # Actual thrust stays level. Station zero reads 4048 then 4002 N.
        # The two measured moments are +156.65 and -135.5 Nm.
        with self.assertRaises(ValueError):
            check.frame(*self.frame(24158.5))
        check.frame(*self.frame(24158.5, count=1, predicted=21.15/1920000., observed=0.))

    def test_invalid_amplitude_or_release_codes(self):
        for noise in (True, False, 5., -5, 1, 10, 51, "25", None):
            with self.assertRaises(ValueError):
                DescentCheck("local", noise_n=noise)
        check = DescentCheck("direct", noise_n=5)
        for status in (None, [], [0, 1], [False, 1, 1], [0, 1, 4], [0, 0, 1], [5, 1, 1]):
            args = self.frame(23984.5)
            args[0]["status"] = status
            with self.assertRaises(ValueError):
                check.frame(*args)
        check.frame(*self.frame(23984.5))


class WindowedDetection(unittest.TestCase):
    def test_entry_margin_and_continuation(self):
        # The two alpha branches give 121.3445 and 131.54525 N start margins.
        for floor, measured, count in ((4000., 3879., 0), (4000., 3878.5, 1),
                                       (4100., 3870.5, 0), (4100., 3870., 1)):
            check = DescentCheck("local", windowed=True)
            prime(check, sent=[floor]*6)
            check.frame(*sample(measured=measured, count=count,
                                predicted=count*(measured-4000.)/480000.))
        check = DescentCheck("local", windowed=True)
        prime(check)
        check.frame(*sample(measured=3800., count=1, predicted=-200/480000.))
        check.frame(*sample(measured=3750., count=2, predicted=-650/480000.))

    def test_opposite_outer_station_gate(self):
        for j in (0, 3):
            for opposite, count in ((800., 0), (800.5, 1)):
                check = DescentCheck("direct", windowed=True)
                prime(check)
                sign = 1 if j == 0 else -1
                args = sample(j, 3600., count=count, predicted=sign*count*2799.5/480000.)
                args[3][19+3-j] = opposite
                accel = 9.80665 - (19600. + opposite)/2400.
                args[0]["descent"][0][4] = args[0]["inertial"][0][1] = accel
                check.frame(*args)

    def test_ambiguity_ends_continuation(self):
        check = DescentCheck("direct", windowed=True)
        prime(check)
        check.frame(*sample(measured=3600., count=1, predicted=-400/480000.))
        args = sample(measured=3500.)
        args[3][22] = 3800.
        args[0]["descent"][0][4] = args[0]["inertial"][0][1] = 9.80665 - 23300./2400.
        check.frame(*args)
        # A 100 N drop passes the continuation gate, but cannot start again.
        check.frame(*sample(measured=3400.))

    def test_strict_single_sample_and_roll_gates(self):
        for error, count in ((.15, 0), (-.15, 0), (.149999, 1), (-.149999, 1)):
            check = DescentCheck("isolate", windowed=True)
            prime(check)
            check.frame(*sample(measured=3600., count=count, predicted=-400*count/480000.,
                                error=error))
        for mismatch, active in ((.0013001, 0), (.0012999, 1)):
            check = DescentCheck("isolate", windowed=True)
            prime(check)
            check.frame(*sample(measured=3600., count=1, predicted=-400/480000.))
            check.frame(*sample(measured=3240., count=2, predicted=-1560/480000.))
            check.frame(*sample(measured=2916., count=3, predicted=-3404/480000.,
                                observed=-3404/480000.+mismatch, active=active))

    def test_signed_average_over_the_entire_continuous_interval(self):
        readings = (3600., 3240., 2916., 2624., 2362., 2126.)
        totals = (400, 1560, 3404, 5864, 8878, 12390)
        # At frame four of the long three-frame example a sliding mean
        # would pass. The full mean remains .07625 until the fifth frame.
        for threshold, errors, trigger in ((3, [.07]*3, 3), (3, [.070001]*3, None),
                                           (3, [.14, -.14, .1], 3),
                                           (3, [.135]*3 + [-.1]*2, 5),
                                           (6, [.14, -.14]*3, 6)):
            for sign in (-1, 1):
                check = DescentCheck("direct", threshold, False, 0, True)
                prime(check)
                for n, (force, total, error) in enumerate(zip(readings, totals, errors), 1):
                    active = int(n == trigger)
                    check.frame(*sample(measured=force, count=n, predicted=-total/480000.,
                                        error=sign*error, active=active, ref=1.1*active))

    def test_candidate_change_or_interruption_discards_accumulated_error(self):
        for interrupted in (False, True):
            check = DescentCheck("direct", windowed=True)
            prime(check)
            check.frame(*sample(measured=3600., count=1, predicted=-400/480000.,
                                observed=0., error=.14))
            if interrupted:
                check.frame(*sample())
            # A direct switch cancels the opposite roll moments on the
            # first interval. A quiet intervening frame contributes zero.
            offset = 0 if interrupted else 400
            for n, (force, total) in enumerate(((3600., 400), (3240., 1560), (2916., 3404)), 1):
                check.frame(*sample(3, force, count=n, predicted=(total-offset)/480000.,
                                    active=8 if n == 3 else 0, ref=1.1 if n == 3 else 0., error=.06))

    def test_new_margin_rejects_noise_only_candidate(self):
        check = DescentCheck("local", noise_n=50, windowed=True)
        for total in (23841.5, 24103.5, 24158.5):
            check.frame(*ReadbackNoise.frame(total))
        for invalid in (0, 1, None, "true"):
            with self.assertRaises(ValueError):
                DescentCheck("direct", windowed=invalid)


class IntegratedDetection(unittest.TestCase):
    @staticmethod
    def series(j=0, step=40., candidate=True, confirmed=True, mismatch=0., errors=(0.,)*6):
        # For a linear loss, mean thrust deficit over six intervals is
        # exactly three steps. The four-metre roll arm has opposite signs.
        frames = [sample(j), sample(j)]
        predicted = (-1 if j == 0 else 1)*4.*3.*step*.030/4800.
        for i in range(1, 7):
            selected = candidate and i == 6
            active = selected and confirmed
            frames.append(sample(j, 4000.-i*step, count=6 if selected else 0,
                                 predicted=predicted if selected else 0.,
                                 observed=predicted+mismatch if selected else 0.,
                                 active=1 << j if active else 0, ref=1.1 if active else 0.,
                                 error=errors[i-1]))
        return frames

    @staticmethod
    def run_frames(frames):
        check = DescentCheck("local", 6, integrated=True)
        for args in frames:
            check.frame(*args)
        return check

    def test_slow_mirrored_loss_and_onset_alternatives(self):
        for j in (0, 3):
            check = self.run_frames(self.series(j))
            check.frame(*sample(j, active=1 << j, ref=1.1))
        self.run_frames(self.series(step=30., candidate=False))  # initial acceleration rise too small
        self.run_frames(self.series(step=160., errors=(-.08,) + (0.,)*5))  # demand deficit suffices
        self.run_frames(self.series(errors=(.14, -.14)*3))
        self.run_frames(self.series(errors=(.08,)*6, candidate=False))
        self.run_frames(self.series(errors=(.15,) + (0.,)*5, candidate=False))

    def test_sliding_prediction_and_origin_after_unconfirmed_sample(self):
        frames = self.series(confirmed=False, mismatch=.003)
        frames[2][1][0][10] = .017
        check = self.run_frames(frames)
        # The next six intervals start at a 40 N loss and end at 280 N.
        # Count remains six and the previous interval's prediction is gone.
        check.frame(*sample(measured=3720., count=6, predicted=-.004, observed=-.004,
                            rate=.013, active=1, ref=1.1))
        self.run_frames(self.series(mismatch=.0017999))
        self.run_frames(self.series(mismatch=.0018001, confirmed=False))

    def test_eligibility_of_each_point_and_previous_demand_floor(self):
        for i in range(8):
            frames = self.series(candidate=i == 0)
            frames[i][0]["inertial"][0] = [0, 0.]
            frames[i][0]["descent"][0][3:6] = [0, 0., 0.]
            self.run_frames(frames)
            frames = self.series(candidate=i < 2)
            frames[i][1][0][14] = 3.
            self.run_frames(frames)
        for i in range(7):
            frames = self.series(candidate=False)
            frames[i][1][0][15] = 1499.
            self.run_frames(frames)

    def test_drop_margin_propagated_lower_bound_and_ratios(self):
        for final in (3867.5, 3867.):
            frames = [sample(), sample()] + [sample(measured=x) for x in
                                              (3960., 3940., 3930., 3910., 3890.)]
            selected = final == 3867.
            frames.append(sample(measured=final, count=6 if selected else 0,
                                 predicted=-436.5/240000. if selected else 0., observed=0.))
            self.run_frames(frames)
        frames = self.series(candidate=False)
        for args in frames:
            args[1][0][15] = 3000.  # conservative healthy estimate now below the measured force
        self.run_frames(frames)
        for force in (3980., 2750.):
            frames = self.series(candidate=False)
            frames[4] = sample(measured=force)
            self.run_frames(frames)

    def test_ambiguous_or_low_opposite_readback(self):
        for dual in (False, True):
            frames = self.series(candidate=False)
            for i in (range(2, 8) if dual else (4,)):
                item, _, _, plant = frames[i]
                plant[22] = plant[19] if dual else 800.
                accel = 9.80665 - sum(plant[19:25])/2400.
                item["descent"][0][4] = item["inertial"][0][1] = accel
            self.run_frames(frames)

    def test_missing_publication_restart_and_invalid_options(self):
        for restart in (False, True):
            check = self.run_frames(self.series()[:-1])
            if not restart:
                check.frame(*gap())
            item, offers, _, plant = sample(measured=3760.)
            check.frame(item, offers, int(restart), plant)
            for args in self.series():
                check.frame(*args)
        for length, windowed, integrated in ((3, False, True), (6, True, True),
                                             (6, False, 1), (6, False, None)):
            with self.assertRaises(ValueError):
                DescentCheck("local", length, windowed=windowed, integrated=integrated)


class CoastControl(unittest.TestCase):
    @staticmethod
    def level(position, age, value):
        # A valid zero acceleration keeps this anchor at zero exactly.
        args = sample(down=position)
        item = args[0]
        row = item["descent"][0]
        row[4:6] = [0., abs(row[4])]
        item["inertial"][0][1] = 0.
        item["coast_control"] = [value, None, None]
        return coasting(args, 2 if age else 0, [1, age, 0, 0., 0.], (0., 0.))

    def test_override_requires_a_publication_and_strict_position_error(self):
        check = DescentCheck("local", coast=True, coast_control=True)
        check.frame(*self.level(1., 0, None))
        for age, (position, value) in enumerate(((.15, None), (-.15, None), (.151, .03),
                                                  (-.151, -.03), (10., .03)), 1):
            for bad in ((.03,) if value is None else (None, -value, value+2e-10, True, math.nan)):
                with self.assertRaises(ValueError):
                    check.frame(*self.level(position, age, bad))
            args = self.level(position, age, value)
            check.frame(*args)
            self.assertEqual(args[1][0][2], position)
            self.assertEqual(args[0]["height_source"][0], 2)
        args = coasting(gap(), 2, [1, 6, 0, 0., 0.])
        args[0]["inertial"][0] = [8, 0.]
        args[0]["coast_control"] = [.03, None, None]
        with self.assertRaises(ValueError):
            check.frame(*args)
        args[0]["coast_control"][0] = None
        check.frame(*args)

    def test_confirmation_and_active_frames_keep_separate_usage_bits(self):
        check = DescentCheck("endpoint", 6, coast=True, integrated=True, coast_control=True)
        frames = IntegratedDetection.series()
        for args in frames[:-1]:
            args[0]["coast_control"] = [None]*3
            check.frame(*coasting(args, instruments=(0., 0.)))
        a, b = (args[0]["inertial"][0][1] for args in frames[-2:])
        v = .0025*(a+b)
        z = .0025*v
        for age, args in enumerate((frames[-1], sample(measured=3760., active=1, ref=1.1)), 1):
            args[1][0][2] = .25
            args[0]["coast_control"] = [z+.03, None, None]
            frame = coasting(args, 2, [1, age, int(age == 1), z, v])
            with self.assertRaises(ValueError):
                check.frame(*frame)
            args[0]["coast_control"][0] = None
            check.frame(*frame)
            z, v = z + .0025*(2.*v+.005*b), v + .005*b

    def test_mode_shape_and_invalid_coast(self):
        for coast, control in ((False, True), (True, 1), (True, None)):
            with self.assertRaises(ValueError):
                DescentCheck("direct", coast=coast, coast_control=control)
        args = self.level(1., 0, None)
        with self.assertRaises(ValueError):
            DescentCheck("direct", coast=True).frame(*args)
        check = DescentCheck("direct", coast=True, coast_control=True)
        args = coasting(sample(down=1.), 2, [0]*5)
        with self.assertRaises(ValueError):
            check.frame(*args)
        for bad in (None, [], [None]*4, [.03, None, None], [None, .03, None]):
            args[0]["coast_control"] = bad
            with self.assertRaises(ValueError):
                check.frame(*args)
        args[0]["coast_control"] = [None]*3
        check.frame(*args)


class Format(unittest.TestCase):
    def test_illegal_values_and_forged_evidence(self):
        for policy in ("", "disabled", None, True, []):
            with self.assertRaises(ValueError):
                DescentCheck(policy)
        check = suspect("direct")
        for index, value in enumerate((8, 4, 0, 0, 0., .01, .01, .01, 2.)):
            for bad in (value, True, float("nan"), float("inf"), 10**500, None, "0"):
                args = confirmation()
                args[0]["descent"][0][index] = bad
                with self.assertRaises(ValueError):
                    check.frame(*args)
        for row in ([], None, [0.]*8, [0.]*10):
            args = confirmation()
            args[0]["descent"][0] = row
            with self.assertRaises(ValueError):
                check.frame(*args)
        check.frame(*confirmation())

    def test_unpublished_or_stale_observations(self):
        check = suspect("direct")
        args = confirmation()
        with self.assertRaises(ValueError):
            check.frame(args[0], {}, 0, args[3])
        check.frame(*args)
        with self.assertRaises(ValueError):
            check.frame(*args)


if __name__ == "__main__":
    unittest.main()
