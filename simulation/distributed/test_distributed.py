# SPDX-License-Identifier: GPL-3.0-or-later
"""Negative controls for the scenario language, interprocess experiment and independent audit."""
import argparse
import base64
from copy import deepcopy
import io
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

from audit import altitude, audit
from ballot import crc32c, pick
from execute import ABI, HELLO, route, simulate
from profile13 import SCHEMA, Stimulus, load
import run

HERE = Path(__file__).resolve().parent
BINARY = None


def example():
    return {"schema": SCHEMA, "id": "small", "frames": 48,
            "events": [{"kind": "down-bias", "lanes": 7, "start": 25, "end": 48, "mm": 500}],
            "height_check": True,
            "expect": {"status": "HORIZON", "attempts": 48, "checkpoints": [
                {"frame": 25, "check": {"reference": 7, "held": 0, "measured": 7}}]}}


def validated(case):
    return load(json.dumps(case).encode())


def short_loss():
    case = example()
    case.update(descent="endpoint", confirm_frames=6, evidence_policy="integrated",
                coast_ms=500, coast_control=True, rate_guard=True, inertial_guard=True,
                dual_window=True, thrust_tau_ms=100, feedback_noise_n=50)
    case["events"].extend([dict(kind="tracker-drop", start=25, end=48, lanes=7),
                           dict(kind="station-loss", start=25, end=48, stations=1)])
    case["expect"]["checkpoints"] = [dict(frame=25, check=dict(sent=7))]
    return validated(case)


def records(case):
    # Use the exact JSON value types seen by the audit process.
    return [json.loads(json.dumps(item)) for item in simulate(BINARY, case)]


def stream(rows):
    return (json.dumps(x).encode() + b"\n" for x in rows)


def drift(kind, start, end, rate):
    return dict(kind=kind, lanes=7, start=start, end=end, mmps=rate)


def rate_case(start=60):
    case = short_loss()
    case.update(rate_backup=True, frames=100, thrust_tau_ms=45)
    case["expect"]["attempts"] = 100
    case["events"] = [drift(kind, start, 85, 900) for kind in ("primary-drift", "doppler-bias")]
    case["events"].append(dict(kind="station-loss", start=60, end=100, stations=1))
    return validated(case)


def reference_ramps(end, *starts):
    return [drift(kind, start, end, 39) for start in starts
            for kind in ("tracker-drift", "doppler-bias")]


def sequence(frames, events, points):
    case = validated(dict(example(), frames=frames, events=events, rate_guard=True,
                          inertial_guard=True, dual_window=True, expect=dict(
                              status="HORIZON", attempts=frames,
                              checkpoints=[dict(frame=k, check=p) for k, p in points.items()])))
    return audit(case, stream(records(case)))


class Format(unittest.TestCase):
    def test_backup_requires_complete_active_descent_configuration(self):
        case = rate_case()
        for field in ("coast_ms", "coast_control", "descent", "rate_guard", "height_check",
                      "inertial_guard", "dual_window"):
            copy = dict(case)
            del copy[field]
            with self.subTest(field=field), self.assertRaises(ValueError):
                validated(copy)
        for changes in (dict(coast_control=False), dict(descent="isolate"), dict(rate_backup=1),
                        dict(rate_backup=None), dict(rate_backup="on"),
                        dict(evidence_policy="sustained", confirm_frames=3)):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                validated(dict(case, **changes))

    def test_descent_configuration_is_explicit(self):
        options = dict(descent="endpoint", confirm_frames=6, evidence_policy="integrated",
                       coast_ms=500, coast_control=True, rate_guard=True, inertial_guard=True,
                       dual_window=True, thrust_tau_ms=250, feedback_noise_n=50)
        self.assertEqual(validated(dict(example(), **options))["confirm_frames"], 6)
        for change in (dict(descent="all"), dict(descent="isolate"), dict(confirm_frames=3),
                       dict(confirm_frames=6.), dict(evidence_policy="auto"), dict(coast_ms=501),
                       dict(dual_window=False), dict(coast_control=1), dict(thrust_tau_ms=44),
                       dict(thrust_tau_ms=251), dict(thrust_tau_ms=100.), dict(feedback_noise_n=0),
                       dict(feedback_noise_n=True), dict(feedback_noise_n=49)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                validated(dict(example(), **(options | change)))
        for field in ("confirm_frames", "coast_control", "coast_ms", "evidence_policy"):
            with self.assertRaises(ValueError):
                validated(dict(example(), **{field: options[field]}))

    def test_public_inputs(self):
        for file in [*HERE.glob("cases/*.json"), *HERE.glob("missions/*.json")]:
            self.assertEqual(load(file.read_bytes())["id"], file.stem)

    def test_reject_malformed(self):
        for field, value in (("id", "../copy"), ("id", "com3"), ("frames", True),
                             ("frames", 27601), ("events", None), ("height_check", 1),
                             ("climb_feedforward", "off"), ("gap_policy", "always")):
            with self.subTest(field=field), self.assertRaises(ValueError):
                validated(dict(example(), **{field: value}))
        with self.assertRaisesRegex(ValueError, "duplicate"):
            load(b'{"id":"a","id":"b"}')
        with self.assertRaises(ValueError):
            load(b" " * 131073)
        for bad in ([1, 0], [0, float("inf")], [True, 1], [0, float("nan")]):
            case = example()
            case["expect"]["checkpoints"][0]["check"]["height_m"] = bad
            with self.assertRaises(ValueError):
                validated(case)

    def test_conflicting_events(self):
        for additions in (
            [dict(kind="restart", lanes=1, start=6, end=7),
             dict(kind="lane-pause", lanes=3, start=5, end=10)],
            [dict(kind="receiver-drift", start=3, end=30, receiver=7, ppm=10000)],
            [dict(kind="delay", start=8, end=10, receiver=0, lanes=5, path="b", extra_us=5001)] * 2,
            [dict(kind="down-bias", lanes=2, start=20, end=48, mm=10000)],
        ):
            case = example()
            case["events"].extend(additions)
            with self.assertRaises(ValueError):
                validated(case)

    def test_physical_cutoff_range(self):
        for value in (True, None, 0, 3199, 5000, 3500., "3500"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                validated(dict(example(), latch_us=value))
        for value in (3200, 3300, 3400, 3500, 4999):
            self.assertEqual(validated(dict(example(), latch_us=value))["latch_us"], value)
        with self.assertRaises(ValueError):
            validated(dict(example(), gap_policy="two-clean"))

    def test_local_stamp_at_a_frame_boundary(self):
        # The virtual receiver moves back 50 us at the frame boundary.
        # A deferred arrival retains its old stamp. Sort by local time only
        # after deciding which copies were physically present by cutoff.
        pending = [[] for _ in range(10)]
        pending[0] = [(4999, 0, 0, b"a"), (5000, 0, 1, b"b"),
                      (8400, 1, 0, b"c"), (8401, 1, 1, b"d")]
        data = route(1, {"rx": [-50] * 10}, [(), (), ()], pending, 3400, [0] * 10)
        self.assertEqual(data[0], struct.pack("=2I", 1, 3) + HELLO.pack(0, 1, 4950) + b"b"
                         + HELLO.pack(0, 0, 4999) + b"a" + HELLO.pack(1, 0, 8350) + b"c")
        self.assertEqual(pending[0], [(8401, 1, 1, b"d")])

    def test_measurement_units_and_ballot(self):
        self.assertEqual([altitude(k) for k in (400, 1600, 2800, 23800, 25100, 26400)],
                         [0., 6., 12., 12., 7., 2.])
        self.assertEqual(crc32c(b"123456789"), 0xe3069283)
        self.assertEqual(pick({(0, 2): 1., (1, 2): 2.}, 7), (5, 2, 2))
        self.assertEqual(pick({(0, 1): 3., (0, 2): 3., (1, 2): 1.}, 7), (7, 1, 3))
        self.assertEqual(pick({(0, 1): 1.}, 5), (0, 3, 0))

    def test_height_mode_dependencies(self):
        for changes in (dict(height_check=False, rate_guard=True), dict(inertial_guard=True),
                        dict(dual_window=True, rate_guard=True), dict(rate_guard=1),
                        dict(rate_guard=True, inertial_guard=1), dict(dual_window="false")):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                validated(dict(example(), **changes))
        for kind in ("tracker-drop", "tracker-bias", "tracker-drift", "doppler-bias"):
            event = dict(kind=kind, start=1, end=4, lanes=2)
            if kind != "tracker-drop":
                event["mm" if kind == "tracker-bias" else "mmps"] = 40
            with self.subTest(kind=kind), self.assertRaises(ValueError):
                validated(dict(example(), events=[event], height_check=False))

    def test_ramp_and_rate_envelopes(self):
        p = dict(kind="primary-drift", lanes=2, start=10, end=20, mmps=1000)
        tracker = dict(kind="tracker-drift", lanes=2, start=10, end=20, mmps=-1000)
        speed = dict(tracker, kind="doppler-bias")
        offset = dict(kind="tracker-bias", lanes=2, start=10, end=20, mm=-9955)
        case = validated(dict(example(), events=[p, tracker, speed, offset]))
        runner = Stimulus(case)
        bias = [runner.frame(k)["bias"] for k in range(21)]
        self.assertEqual(bias[10][1], (0., 1., -9.955, -1.))
        self.assertEqual(bias[19][1], (.045, 1., -10., -1.))
        self.assertEqual(bias[20], [(0.,)*4]*3)
        self.assertTrue(all(rows[0] == rows[2] == (0.,)*4 for rows in bias))
        for events in ([tracker, dict(offset, mm=-9956)], [speed, speed], [p, p],
                       [dict(p, mmps=True)], [dict(p, mmps=-1001)],
                       [p, dict(offset, kind="down-bias", mm=9956)]):
            with self.subTest(events=events), self.assertRaises(ValueError):
                validated(dict(example(), events=events))


class Integration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if BINARY is None:
            raise unittest.SkipTest("use --build to run process tests")
        cls.case = validated(example())
        cls.rows = records(cls.case)

    def test_private_input_contract(self):
        for role, hello in (("lane", (0, 1, 0)), ("end", (1, 0, 0)), ("plant", (10, 0, 0)),
                            ("end", (ABI, 3, 0)), ("plant", (ABI | 10, 3199, 0)),
                            ("plant", (ABI | 10, 5000, 0)), ("plant", (0xD305000A, 0, 0)),
                            ("plant", (0xD306000A, 0, 0)), ("lane", (0xD3060000, 1, 0)),
                            ("lane", (ABI | 0x0410, 1, 0)), ("lane", (ABI | 0x0c20, 1, 0)),
                            ("plant", (ABI | 10, 0, 44)), ("plant", (ABI | 10, 0, 251)),
                            ("end", (ABI, 0, 2)), ("lane", (ABI | 0x0500, 1, 0)),
                            ("lane", (ABI | 0x0840, 1, 0)), ("lane", (ABI | 0x0480, 1, 0))):
            result = subprocess.run([BINARY, role], input=struct.pack("=3I", *hello),
                                    capture_output=True, timeout=5)
            self.assertEqual((result.returncode, result.stdout), (2, b""))
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "invalid.json"
            path.write_text('{"not":"a scenario"}', encoding="utf-8")
            worker = subprocess.run([sys.executable, "-B", HERE / "execute.py", BINARY, path],
                                    capture_output=True, timeout=10)
            self.assertNotEqual(worker.returncode, 0)
            self.assertNotIn(b"Traceback", worker.stderr)
            self.assertNotIn(os.fsencode(d), worker.stderr)

    def test_integrated_station_loss_and_unavailable_tracker(self):
        case = short_loss()
        rows = records(case)
        audit(case, stream(rows))
        for k in range(25, 31):
            self.assertEqual(rows[k]["height_source"], [2, 2, 2])
            self.assertTrue(all(v is not None for v in rows[k]["coast_control"]))
            self.assertTrue(all(d[2] == 0 for d in rows[k]["descent"]))
        self.assertEqual(rows[31]["coast_control"], [None]*3)
        self.assertTrue(all(d[1:3] == [6, 1] for d in rows[31]["descent"]))
        self.assertTrue(all(c[:3] == [1, 7, 1] for c in rows[31]["coast"]))
        self.assertEqual(rows[31]["command"][0], rows[30]["command"][0] - 800.)
        for field, k, i, j in (("coast", 28, 1, 1), ("coast", 31, 2, 2),
                               ("descent", 31, 2, 2), ("descent", 31, 0, 7),
                               ("descent", 31, 1, 8), ("end", 31, 0, 13)):
            with self.subTest(field=field, index=j), self.assertRaisesRegex(ValueError, f"frame {k}:"):
                wrong = deepcopy(rows)
                wrong[k][field][i][j] += 1
                audit(case, stream(wrong))
        wrong = deepcopy(rows)
        wrong[29]["coast_control"][1] = None
        with self.assertRaisesRegex(ValueError, "frame 29:"):
            audit(case, stream(wrong))
        # Changing a receiver and its echo together still cannot change a vote.
        wrong = deepcopy(rows)
        wrong[31]["end"][0][13] = wrong[31]["command"][0] = 0.
        with self.assertRaisesRegex(ValueError, "endpoint 0"):
            audit(case, stream(wrong))

    def test_disposition_and_wiring(self):
        result = audit(self.case, stream(self.rows), io.StringIO())
        self.assertEqual(result["frames"]["reference"], 23)
        self.assertIsNone(result["height_peaks_m"]["conversion"])
        self.assertIsNone(result["height_peaks_m"]["descent"])
        for field, k, slot, wrong in (("height_source", 10, 1, 2), ("primary_down", 27, 2, 9.),
                                      ("command", 15, 0, 1.), ("status", 7, 1, True),
                                      ("plant", 34, 0, 34), ("plant", 8, 5, float("nan"))):
            with self.subTest(field=field):
                rows = deepcopy(self.rows)
                rows[k][field][slot] = wrong
                with self.assertRaisesRegex(ValueError, f"frame {k}:"):
                    audit(self.case, stream(rows))
        for index in (0, 1, 2, 3, 4, 7, 8, 9, 10, 13, 14):
            rows = deepcopy(self.rows)
            rows[26]["end"][4][index] += 1
            with self.assertRaisesRegex(ValueError, "endpoint 4"):
                audit(self.case, stream(rows))
        for rows in (self.rows[:-1], self.rows[1:], self.rows + self.rows[:1]):
            with self.assertRaises(ValueError):
                audit(self.case, stream(rows))

    def test_same_frame_rate_and_loss_cannot_hide_a_missed_confirmation(self):
        for mode, start, first in (("integrated", 60, 66), ("sustained", 60, None),
                                   ("sustained", 69, 71)):
            case = validated(dict(rate_case(start), evidence_policy=mode))
            rows = records(case)
            audit(case, stream(rows))
            for i in range(3):
                backup = [r["rate_backup"][i] for r in rows]
                self.assertEqual(backup[start][:7], [1, 40, 1, 0, 0, 0, 0])
                self.assertEqual(backup[start+2][3], 1)
                self.assertEqual([k for k, a in enumerate(backup) if a[4]],
                                 list(range(first, 85)) if first is not None else [])
                self.assertEqual(backup[85][:7], [1, 0, 0, 0, 0, 0, 1])
                self.assertEqual(rows[66]["descent"][i][2], int(first is not None))
            if start == 69:
                for j in range(9):
                    bad = deepcopy(rows)
                    bad[71]["rate_backup"][1][j] += 1
                    with self.subTest(field=j), self.assertRaisesRegex(ValueError, "frame 71:"):
                        audit(case, stream(bad))
                del rows[20]["rate_backup"]
                with self.assertRaisesRegex(ValueError, "frame 20:"):
                    audit(case, stream(rows))

    def test_allocation_residuals(self):
        for slot in range(9):
            rows = deepcopy(self.rows)
            rows[19]["allocation"][2][slot] += 1
            with self.subTest(slot=slot), self.assertRaisesRegex(ValueError, "allocation"):
                audit(self.case, stream(rows))
        rows = deepcopy(self.rows)
        rows[19]["allocation"][2] = None
        with self.assertRaisesRegex(ValueError, "frame 19"):
            audit(self.case, stream(rows))

    def test_corrupt_wire(self):
        for offset in (0, 15, 20, 135, 270, 280, 543):
            rows = deepcopy(self.rows)
            data = bytearray(base64.b64decode(rows[33]["wire"][2]))
            data[offset] ^= 1
            rows[33]["wire"][2] = base64.b64encode(data).decode()
            with self.assertRaisesRegex(ValueError, "frame 33"):
                audit(self.case, stream(rows))

    def test_bias_under_veto(self):
        case = example()
        case["events"].append(dict(kind="monitor-veto", start=25, end=26, lanes=7))
        case["expect"]["checkpoints"][0]["check"] = dict(
            sent=0, held=1023, measured=7, raw_error_m=[.45, .55], reference=7)
        case = validated(case)
        self.assertEqual(audit(case, stream(records(case)))["max_hold_frames"], 23)

    def test_profile_boundary_and_lost_tracker(self):
        case = example()
        case["events"][0]["mm"] = 100
        case["events"].append(dict(kind="tracker-drop", start=40, end=41, lanes=7))
        case["expect"]["checkpoints"] = [
            dict(frame=33, check=dict(reference=0)),
            dict(frame=34, check=dict(reference=7)),
            dict(frame=40, check=dict(unavailable=7, reference=0)),
            dict(frame=47, check=dict(unavailable=7))]
        case = validated(case)
        audit(case, stream(records(case)))

    def test_gap_cannot_identify_the_cause(self):
        case = example()
        case["gap_policy"] = "one-frame"
        case["events"] = [dict(kind="imu-drop", start=20, end=21, lanes=7)]
        case["expect"]["checkpoints"] = [
            dict(frame=20, check=dict(measured=0, held=1023)),
            dict(frame=21, check=dict(sent=7, revalidated=1023, held=0))]
        case = validated(case)
        audit(case, stream(records(case)))

    def test_physical_cutoff_before_and_at_first_arrival(self):
        # At 3300 the A path arrives exactly at the cutoff. B never
        # participates, including when rejected in the next interval.
        for latch in (3200, 3299, 3300, 3399, 3400, 4999):
            pending = 60 if latch < 3300 else 30 if latch < 3400 else 0
            votes = 0 if latch < 3300 else 7
            case = validated(dict(example(), latch_us=latch, events=[],
                                  expect=dict(status="HORIZON", attempts=48, checkpoints=[
                                      dict(frame=0, check=dict(pending=pending, late=0, votes0=votes)),
                                      dict(frame=1, check=dict(pending=pending, late=pending, votes0=votes)),
                                      dict(frame=47, check=dict(late=pending, votes9=votes))])))
            with self.subTest(latch=latch):
                result = audit(case, stream(records(case)))
                self.assertEqual(result["late_copies"], pending * 47)
                self.assertEqual(result["frames"]["held"], 0 if votes else 48)

    def test_deferred_copies_do_not_vote_or_mask_an_interruption(self):
        case = load((HERE / "cases/latch-recover.json").read_bytes())
        rows = records(case)
        self.assertEqual(audit(case, stream(rows))["frames"]["held"], 3)
        # Replacing a 3401 arrival by 3400 changes what was available
        # despite both passing OT12 age tests on the receiver's own clock.
        earlier = deepcopy(case)
        earlier["events"][-1]["extra_us"] = 100
        with self.assertRaisesRegex(ValueError, "frame 200"):
            audit(earlier, stream(rows))
        with self.assertRaisesRegex(ValueError, "frame 203"):
            audit(dict(case, gap_policy="one-frame"), stream(rows))
        for local in (dict(kind="receiver-cut", start=202, end=203, path="a", lanes=7, receiver=4),
                      dict(kind="imu-drop", start=203, end=204, lanes=4),
                      dict(kind="receiver-drift", start=201, end=202, receiver=4, ppm=400)):
            altered = deepcopy(case)
            altered["events"].append(local)
            if local["kind"] == "receiver-cut":
                altered["events"].append(dict(local, path="b"))
            altered["expect"]["checkpoints"] = [
                dict(frame=203, check=dict(held=16, revalidated=0)),
                dict(frame=224, check=dict(holds4=25, votes4=0))]
            with self.subTest(kind=local["kind"]):
                audit(validated(altered), stream(records(altered)))

    def test_age_failure_and_zero_survivors_are_ineligible(self):
        for update in (dict(extra_us=102), dict(lanes=7)):
            case = load((HERE / "cases/latch-recover.json").read_bytes())
            case["events"][-1].update(update)
            if "lanes" in update:
                case["events"][-2].update(update)
            case["expect"]["checkpoints"] = [
                dict(frame=201, check=dict(late=3 if "lanes" in update else 2)),
                dict(frame=224, check=dict(holds4=25, votes4=0))]
            with self.subTest(update=update):
                audit(validated(case), stream(records(case)))

    def test_inertial_checks_and_silent_measurements(self):
        sample = dict(kind="primary-drift", lanes=1, start=22, end=48, mmps=80)
        case = validated(dict(example(), rate_guard=True, inertial_guard=True,
                              events=[sample, dict(kind="monitor-veto", start=21, end=22, lanes=1)],
                              expect=dict(status="HORIZON", attempts=48, checkpoints=[
                                  dict(frame=24, check=dict(primary_step=1, pair_used=0, sent=6)),
                                  dict(frame=41, check=dict(pair_used=1, reference=1, sent=6))])))
        rows = records(case)
        audit(case, stream(rows))
        for value in ([12, 0.], [8, 35.], [False, 0.], [7, 0.], [8, float("nan")]):
            altered = deepcopy(rows)
            altered[24]["inertial"][0] = value
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "frame 24"):
                audit(case, stream(altered))

    def test_old_long_window_cannot_renew_permission(self):
        # The 1 s interval at 409 starts in the first primary fault.
        # The short interval covers only the new reference drift.
        events = [drift("primary-drift", 200, 250, 120), *reference_ramps(1000, 100, 390)]
        result = sequence(1000, events, {
            219: dict(pair_used=7), 288: dict(pair_used=7), 289: dict(pair_used=0),
            409: dict(primary_step=7, doppler_step=0, pair_used=0, unavailable=7),
            999: dict(votes0=7, unavailable=7, peak_down_error_m=[0, .005])})
        self.assertEqual(result["frames"]["pair_used"], 70)
        self.assertLess(result["peak_down_error_m"], .04)

    def test_overlapping_faults_reverse_the_disagreement(self):
        # The two sources never agree long enough to end the substitution.
        # A reversal is observable even though the auxiliary jumps are small.
        events = [drift("primary-drift", 200, 650, 80), *reference_ramps(1400, 350, 560, 770)]
        result = sequence(1400, events, {
            219: dict(pair_used=7), 668: dict(pair_used=7, peak_down_error_m=[.08, .09]),
            669: dict(pair_used=0, unavailable=7), 1399: dict(unavailable=7, votes0=7)})
        self.assertEqual(result["frames"]["doppler_step"], 0)
        self.assertEqual(result["frames"]["pair_used"], 450)

    def test_reversal_can_also_discard_a_healthy_reference(self):
        # A second primary fault starts after 19 or 20 qualifying samples.
        # The first run loses a healthy reference. Keep the adverse outcome.
        first = drift("primary-drift", 200, 250, 80)
        early = sequence(560, [first, drift("primary-drift", 289, 360, -80)], {
            289: dict(pair_used=7), 307: dict(pair_used=7), 308: dict(unavailable=7),
            559: dict(pair_used=0, unavailable=7)})
        late = sequence(560, [first, drift("primary-drift", 290, 360, -80)], {
            288: dict(pair_used=7), 289: dict(pair_used=0), 308: dict(pair_used=0),
            309: dict(pair_used=7), 559: dict(unavailable=0)})
        self.assertEqual(early["first"]["unavailable"], 308)
        self.assertIsNone(late["first"]["unavailable"])

    def test_long_fault_position_latch_and_new_permission(self):
        events = [drift("primary-drift", 200, 640, 80), drift("primary-drift", 915, 1050, -80),
                  dict(kind="down-bias", start=880, end=890, lanes=7, mm=200)]
        result = sequence(1050, events, {
            858: dict(pair_used=7), 859: dict(pair_used=0, reference=0, unavailable=0),
            880: dict(unavailable=7, reference=0, peak_down_error_m=[.19, .21]),
            933: dict(pair_used=0), 934: dict(pair_used=7)})
        self.assertGreater(result["peak_down_error_m"], .20)

    def test_tracker_bias_and_common_step(self):
        case = example()
        case["events"].append(dict(kind="tracker-bias", start=25, end=48, lanes=7, mm=500))
        case["expect"]["checkpoints"] = [dict(frame=25, check=dict(
            reference=0, unavailable=7, peak_down_error_m=[.48, .52], votes0=7))]
        case = validated(case)
        self.assertEqual(audit(case, stream(records(case)))["frames"]["unavailable"], 23)

    def test_record_mutations(self):
        case = self.case
        data = json.dumps(case).encode()
        base = {"schema": run.RECEIPT, "engine_sha256": run.file_hash(BINARY)}
        with tempfile.TemporaryDirectory() as d:
            args = BINARY, base, data, case, Path(d)
            run.run(*args, False)
            run.run(*args, True)
            with self.assertRaises(FileExistsError):
                run.run(*args, False)
            for name in ("receipt.json", "scenario.json", "summary.csv", "trace.jsonl"):
                path = Path(d) / case["id"] / name
                original = path.read_bytes()
                path.write_bytes(original + b"\n")
                with self.assertRaises(ValueError):
                    run.run(*args, True)
                path.write_bytes(original)
            # A perturbation to angular rate evades the ballot check, but
            # the second integrator must find it before digest comparison.
            rows = deepcopy(self.rows)
            rows[12]["plant"][13] += .001
            audit(case, stream(rows))
            path.write_bytes(b"".join(stream(rows)))
            with self.assertRaisesRegex(ValueError, "motion reference failed"):
                run.run(*args, True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--build", type=Path)
    args, other = parser.parse_known_args()
    if args.build is not None:
        BINARY = args.build.resolve() / ("triplex_node.exe" if os.name == "nt" else "triplex_node")
    unittest.main(argv=[sys.argv[0], *other])
