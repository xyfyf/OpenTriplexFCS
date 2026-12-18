# SPDX-License-Identifier: GPL-3.0-or-later
"""Sustained and compensated diagnosis, including D307 process counterexamples."""
import argparse
from dataclasses import replace
import io
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import unittest

from audit import audit
from descent_check import _Point, _integrated
from execute import ABI, HELLO, simulate
from profile13 import SCHEMA, lane_index, load

BINARY = None


def points(station, interval=6, delta=.03, *, first=4000., anchor=4000., final=4000.):
    """Synthetic sensor intervals, with one difference exactly equal to delta."""
    result = []
    rate = prior = 0.
    for k in range(8):
        age = max(k-1, 0)
        measured = [4000.]*6
        measured[station] -= 80.*age
        measured[3-station] = anchor if k == 1 else final if k == 7 else 4000.
        sent = [4000.]*6
        sent[3-station] = first if k == 0 else 3949.75
        moment = 4.*(measured[0]-measured[3])
        rate += (prior+moment)*.0025/4800.
        prior = moment
        accel = ((age+1-interval)/32. if age < interval else delta+(age-interval)/32.)
        error = accel - (9.80665-sum(measured)/2400.)
        result.append(_Point(tuple(sent), tuple(measured), moment, rate, accel, error, 0., 0.))
    return result


def case(policy="sustained", station=0, k=507, *, span=0, tau=45, noise=0,
         extra=(), n=535, confirm=6, latch=None, feedforward=False, backup=False):
    events = [dict(kind="station-loss", start=k, end=k+span if span else n,
                   stations=1 << station), *extra]
    data = dict(schema=SCHEMA, id="sustained-check", frames=n, events=events,
                descent="endpoint", confirm_frames=confirm, evidence_policy=policy,
                thrust_tau_ms=tau, height_check=True, rate_guard=True, inertial_guard=True,
                dual_window=True, coast_ms=500, coast_control=True, climb_feedforward=feedforward,
                expect=dict(status="HORIZON", attempts=n,
                            checkpoints=[dict(frame=0, check=dict(sent=7))]))
    if noise:
        data["feedback_noise_n"] = noise
    if latch is not None:
        data["latch_us"] = latch
    if backup:
        data["rate_backup"] = True
    return load(json.dumps(data).encode("ascii"))


def rate_step(station, begin, mmps, **options):
    extra = [dict(kind=kind, lanes=7, start=begin, end=944, mmps=mmps)
             for kind in ("primary-drift", "doppler-bias")]
    return case("compensated", station, 917, n=944, backup=True, extra=extra, **options)


def stream(rows):
    return io.BytesIO(b"".join(json.dumps(row, separators=(",", ":")).encode("ascii")+b"\n"
                               for row in rows))


def active(row):
    return tuple(None if d is None else d[2] for d in row["descent"])


def first(rows):
    return tuple(next((r["frame"] for r in rows if active(r)[i]), None) for i in range(3))


class Boundaries(unittest.TestCase):
    def test_final_two_increments_are_strict_and_independent(self):
        for station in (0, 3):
            for interval in (5, 6):
                for value in (math.nextafter(.015, 0.), .015, math.nextafter(.015, 1.)):
                    with self.subTest(station=station, interval=interval, value=value):
                        data = points(station, interval, value)
                        self.assertEqual(data[interval+1].accel-data[interval].accel, value)
                        self.assertEqual(_integrated(data)[0], 1 << station)
                        self.assertEqual(_integrated(data, True)[0],
                                         1 << station if value > .015 else 0)

    def test_opposite_current_reading_anchor_and_oldest_publication(self):
        for station in (0, 3):
            with self.subTest(station=station):
                # Repeating 3949.75 keeps the bound at the anchor minus half-width.
                self.assertEqual(_integrated(points(station, final=3899.5), True)[0], 1 << station)
                self.assertEqual(_integrated(points(station, final=3899.), True)[0], 0)
                self.assertEqual(_integrated(points(station, final=3899.))[0], 1 << station)
                self.assertEqual(_integrated(points(station, anchor=4000.5, final=3899.5), True)[0], 0)
                self.assertEqual(_integrated(points(station, first=3800., final=3899.), True)[0],
                                 1 << station)

    def test_six_publications_and_worker_selection(self):
        for policy in ("sustained", "compensated"):
            with self.assertRaises(ValueError):
                case(policy, confirm=3)
        with self.assertRaises(ValueError):
            case("compensated", latch=5000)
        for lane in range(3):
            self.assertEqual(lane_index(case(), lane) ^ lane_index(case("integrated"), lane), 32)
            self.assertEqual(lane_index(case(), lane) & 15, lane)
            flags = lane_index(case("compensated", latch=4999), lane)
            self.assertEqual(flags ^ lane_index(case(), lane), 8)
            self.assertEqual(flags & 7, lane)
            self.assertEqual(flags ^ lane_index(case("compensated", backup=True), lane), 16)

    def test_compensation_uses_first_mean_and_final_minima(self):
        def detect(station, dip, boosted, extra, *, drive=None):
            data = points(station)
            for k, point in enumerate(data):
                sent = [4000.]*6
                if k in boosted:
                    sent[1 if drive is None else drive] += extra
                error = -.024 if k == dip else 0.
                accel = 9.80665 - sum(point.measured)/2400. + error
                data[k] = replace(point, sent=tuple(sent), accel=accel, error=error)
            self.assertEqual(_integrated(data, True)[0], 0)
            return _integrated(data, True, True)[0]

        for station in (0, 3):
            with self.subTest(station=station):
                for k in (0, 1):
                    self.assertEqual(detect(station, 2, [k], 1800.), 1 << station)
                    self.assertEqual(detect(station, 2, [k], 900.), 0)
                for k in (6, 7):
                    both = (k-2, k-1)
                    self.assertEqual(detect(station, k, both, 900.), 1 << station)
                    self.assertEqual(detect(station, k, both, 900., drive=station), 0)
                    for one in (*both, k):
                        self.assertEqual(detect(station, k, [one], 1800.), 0)

    def test_compensation_requires_one_decay_for_all_intervals(self):
        for station in (0, 3):
            data = points(station)
            self.assertEqual(_integrated(data, True, True)[0], 1 << station)
            # Each single drop looks plausible. No common ratio can fit
            # both the preceding five intervals and the last 300 N drop.
            old = data[-1]
            measured = list(old.measured)
            measured[station] = 3300.
            moment = 4.*(measured[0] - measured[3])
            rate = data[-2].rate + .0025*(moment + data[-2].moment)/4800.
            accel = 9.80665 - sum(measured)/2400.
            data[-1] = replace(old, measured=tuple(measured), moment=moment, rate=rate,
                               accel=accel, error=0.)
            self.assertEqual(_integrated(data, True)[0], 1 << station)
            self.assertEqual(_integrated(data, True, True)[0], 0)


class Process(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if BINARY is None:
            raise unittest.SkipTest("use --build to run process tests")

    def simulate(self, settings):
        rows = list(simulate(BINARY, settings))
        self.assertEqual(len(rows), settings["frames"])
        return rows, audit(settings, stream(rows))

    def test_inconsistent_worker_selection_is_rejected(self):
        flags = lane_index(case("compensated"), 0)
        for missing in (32, 128, 8 << 8):
            with self.subTest(missing=missing):
                result = subprocess.run([BINARY, "lane"], capture_output=True, timeout=5,
                                        input=HELLO.pack(ABI | (flags & ~missing), 1, 0))
                self.assertEqual((result.returncode, result.stdout), (2, b""))
        result = subprocess.run([BINARY, "plant"], capture_output=True, timeout=5,
                                input=HELLO.pack(ABI | 944, 5000, 250))
        self.assertEqual((result.returncode, result.stdout), (2, b""))

    def test_permanent_loss_on_either_side(self):
        for station in (0, 3):
            with self.subTest(station=station):
                settings = case(station=station, tau=250, noise=50)
                rows, report = self.simulate(settings)
                self.assertEqual(first(rows), (513,)*3)
                self.assertTrue(all(active(r) == (1 << station,)*3 for r in rows[513:]))
                self.assertEqual(report["frames"]["held"], 0)
                self.assertEqual(rows[-1]["command"][station], 0.)

    def test_only_publications_can_commit_a_latch(self):
        events = [dict(kind="monitor-veto", lanes=1, start=513, end=514)]
        rows, _ = self.simulate(case(extra=events))
        self.assertEqual(active(rows[513]), (None, 1, 1))
        self.assertEqual(rows[513]["wire"][0], "")
        self.assertIsNone(rows[513]["allocation"][0])
        self.assertEqual(first(rows), (None, 513, 513))
        # A sensor interruption after confirmation preserves the latch on
        # the next publication. A restart discards the evidence instead.
        for kind in ("imu-drop", "restart"):
            with self.subTest(event=kind):
                extra = [dict(kind=kind, lanes=1, start=515, end=516)]
                rows, _ = self.simulate(case(extra=extra))
                self.assertEqual(active(rows[514]), (1, 1, 1))
                if kind == "imu-drop":
                    self.assertEqual(active(rows[515]), (None, 1, 1))
                    self.assertEqual(active(rows[516]), (1, 1, 1))
                else:
                    self.assertEqual(active(rows[515]), (0, 1, 1))
                    self.assertTrue(all(active(r) == (0, 1, 1) for r in rows[515:]))
                    self.assertEqual(rows[515]["end"][0][7], 1)

    def test_recovery_before_restart_and_permanent_control(self):
        # Only the physical loss ends at frame 922. The surviving proposal
        # pair and its eligibility after a single restart matter separately.
        opts = dict(k=917, span=5, n=944, tau=250, noise=50,
                    extra=[dict(kind="restart", lanes=2, start=924, end=925)])
        before, baseline = self.simulate(case("integrated", **opts))
        after, tested = self.simulate(case(**opts))
        self.assertEqual(before[:923], after[:923])
        self.assertEqual(active(before[923]), (1, 0, 0))
        self.assertEqual(before[923]["end"][0][2], 6)
        self.assertEqual(before[924]["end"][0][1:3], (4, 0))
        self.assertEqual(baseline["frames"]["held"], 20)
        self.assertEqual(first(after), (None,)*3)
        self.assertEqual(tested["frames"]["held"], 0)
        self.assertTrue(all(r["command"][0] > 0. for r in after[922:]))
        with self.assertRaises(ValueError):
            audit(case(**opts), stream(before))
        permanent, report = self.simulate(case(**dict(opts, span=0)))
        self.assertEqual(first(permanent), (923,)*3)
        self.assertEqual(report["frames"]["held"], 0)
        self.assertEqual(permanent[-1]["command"][0], 0.)

    def test_expiring_height_support_can_delay_a_real_loss(self):
        # Negative regression. The first change in the control demand may
        # fall inside the six-interval diagnostic window. Keep this failure
        # visible even when the short-pulse and ordinary controls pass.
        def settings(policy, begin, tau):
            return case(policy, k=917, n=980, tau=tau, extra=[
                dict(kind="tracker-drop", lanes=7, start=begin, end=980),
                dict(kind="down-bias", lanes=7, start=begin, end=980, mm=6000)])

        prior, _ = self.simulate(settings("integrated", 822, 250))
        delayed, adverse = self.simulate(settings("sustained", 822, 250))
        adjacent, clean = self.simulate(settings("sustained", 823, 250))
        self.assertEqual(first(prior), (923,)*3)
        self.assertEqual(first(adjacent), (923,)*3)
        self.assertEqual(first(delayed), (967, 970, None))
        self.assertEqual(adverse["first"]["held"], 970)
        self.assertEqual(clean["frames"]["held"], 0)
        missed, _ = self.simulate(settings("sustained", 822, 45))
        self.assertEqual(first(missed), (None,)*3)
        for tau in (45, 250):
            with self.subTest(tau=tau):
                restored, report = self.simulate(settings("compensated", 822, tau))
                self.assertEqual(first(restored), (925,)*3)
                self.assertEqual(report["frames"]["held"], 0)

    def test_compensation_at_first_interval_after_height_expiry(self):
        opts = dict(k=501, tau=227, noise=5, feedforward=True, backup=True, extra=[
            dict(kind="tracker-drop", lanes=7, start=401, end=535),
            dict(kind="down-bias", lanes=7, start=401, end=535, mm=6000)])
        original, _ = self.simulate(case("sustained", **opts))
        rows, report = self.simulate(case("compensated", **opts))
        self.assertEqual(original[:507], rows[:507])
        self.assertEqual(rows[500]["coast"][0][:2], (1, 100))
        self.assertIsNotNone(rows[500]["coast_control"][0])
        self.assertEqual(rows[501]["coast"][0][:2], (0, 0))
        self.assertIsNone(rows[501]["coast_control"][0])
        self.assertGreater(rows[501]["command"][0] - rows[500]["command"][0], 500.)
        changes = [b[4]-a[4] for a, b in zip(rows[501]["descent"], rows[502]["descent"])]
        self.assertEqual([x > .015 for x in changes], [True, False, False])
        self.assertEqual(first(original), (None, 532, None))
        self.assertEqual(first(rows), (507,)*3)
        self.assertEqual(report["frames"]["held"], 0)
        with self.assertRaises(ValueError):
            audit(case("sustained", **opts), stream(rows))
        recovered, _ = self.simulate(case("compensated", span=5, **opts))
        self.assertEqual(first(recovered), (None,)*3)

    def test_positive_rate_steps_and_last_legal_latch(self):
        for station, start in ((0, 921), (3, 922)):
            with self.subTest(station=station, step=start):
                rows, report = self.simulate(rate_step(station, start, 900))
                self.assertEqual(first(rows), (start+3,)*3)
                self.assertEqual(active(rows[start+3]), (1 << station,)*3)
                self.assertEqual(report["frames"]["held"], 0)

                # The newest publication has only one microsecond to act.
                # A five-frame pulse and a permanent loss differ in the
                # plant after step 922 and at the next sensor acquisition.
                opts = dict(latch=4999, tau=250)
                lost, a = self.simulate(rate_step(station, 922, 900, **opts))
                pulse, b = self.simulate(rate_step(station, 922, 900, span=5, **opts))
                self.assertEqual(lost[:922], pulse[:922])
                self.assertEqual(lost[922]["wire"], pulse[922]["wire"])
                self.assertLess(lost[922]["plant"][19+station], pulse[922]["plant"][19+station])
                self.assertEqual(first(lost), (923,)*3)
                self.assertEqual(active(lost[923]), (1 << station,)*3)
                self.assertEqual(first(pulse), (None,)*3)
                self.assertEqual((a["frames"]["held"], b["frames"]["held"]), (0, 0))

    def test_six_frame_loss_is_indistinguishable_at_confirmation(self):
        opts = dict(k=917, n=944, tau=250, noise=50)
        permanent, _ = self.simulate(case("compensated", **opts))
        pulse, _ = self.simulate(case("compensated", span=6, **opts))
        self.assertEqual(permanent[:923], pulse[:923])
        # At sample 923 no sender can see the effect of recovery during
        # that interval. The plant record follows the sender decisions.
        for key in ("descent", "wire", "end", "command"):
            self.assertEqual(permanent[923][key], pulse[923][key])
        self.assertLess(permanent[923]["plant"][19], pulse[923]["plant"][19])
        self.assertEqual(first(pulse), (923,)*3)
        self.assertTrue(all(active(row) == (1, 1, 1) for row in pulse[923:]))
        self.assertEqual(pulse[-1]["command"][0], 0.)

    def test_negative_steps_can_still_split_confirmations(self):
        rows, report = self.simulate(rate_step(3, 922, -900, latch=3500, tau=250, noise=50))
        self.assertEqual(first(rows), (928, 925, 926))
        self.assertEqual(active(rows[925]), (0, 8, 0))
        self.assertEqual(rows[925]["end"][3][2], 5)
        self.assertEqual(rows[926]["end"][3][1:3], (5, 0))
        self.assertEqual(report["first"]["held"], 926)
        self.assertEqual(report["frames"]["held"], 7)
        height = case("compensated", 3, 917, tau=250, noise=50, n=944, backup=True, extra=[
            dict(kind="tracker-drop", lanes=7, start=822, end=944),
            dict(kind="down-bias", lanes=7, start=822, end=944, mm=-6000)])
        partial, clean = self.simulate(height)
        self.assertEqual(first(partial), (923, 923, None))
        self.assertEqual(partial[-1]["end"][3][1:3], (3, 3))
        self.assertEqual(clean["frames"]["held"], 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--build", type=Path)
    args, other = parser.parse_known_args()
    if args.build is not None:
        BINARY = args.build.resolve() / ("triplex_node.exe" if os.name == "nt" else "triplex_node")
    unittest.main(argv=[sys.argv[0], *other])
