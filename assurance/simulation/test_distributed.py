# SPDX-License-Identifier: GPL-3.0-or-later
"""Negative tests on in-memory copies of reviewed distributed SIL records."""

from copy import deepcopy
import base64
import io
import json
import math
import struct
import unittest
from unittest.mock import patch

import distributed as review


class DistributedReview(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = review.catalog(cls.options.full)
        cls.results = review.review(cls.options.run, cls.options.full)
        cls.tools = review.tool_hashes()

    def load(self, name):
        folder = self.options.run / name
        self.row = self.rows[name]
        self.receipt = review.parse((folder / "receipt.json").read_bytes())
        self.scenario = (folder / "scenario.json").read_bytes()
        self.summary = (folder / "summary.csv").read_bytes()
        self.trace = (folder / "trace.jsonl").read_bytes()
        self.case = self.check_inputs()

    def check_inputs(self):
        return review.inputs(self.row, self.scenario, self.receipt, self.summary, self.tools)

    def reject(self, reason):
        with self.assertRaisesRegex(review.ReviewError, reason):
            review.measure(self.case, self.summary, io.BytesIO(self.trace), self.receipt)

    def edit_frame(self, k, mutate):
        lines = self.trace.splitlines(keepends=True)
        row = review.parse(lines[k])
        mutate(row)
        lines[k] = json.dumps(row).encode() + b"\n"
        self.trace = b"".join(lines)
        self.receipt["trace_sha256"] = review.digest(self.trace)

    def edit_summary(self, k, **changes):
        lines = self.summary.splitlines()
        cells = lines[k + 1].split(b",")
        for field, value in changes.items():
            cells[review.HEADER.index(field)] = str(value).encode("ascii")
        lines[k + 1] = b",".join(cells)
        self.summary = b"\n".join(lines) + b"\n"
        self.receipt["summary_sha256"] = review.digest(self.summary)
        self.check_inputs()

    def test_relabelled_case(self):
        self.load("station-split")
        self.scenario = (self.options.run / "isolated-view" / "scenario.json").read_bytes()
        self.receipt["scenario_sha256"] = review.digest(self.scenario)
        with self.assertRaisesRegex(review.ReviewError, "public scenario"):
            self.check_inputs()

    def test_incomplete_or_false_receipt(self):
        for field, value in (("passed", 1), ("tools_sha256", {}), ("summary_sha256", "0" * 64),
                             ("layer", "other"), ("engine_sha256", "unknown")):
            self.load("isolated-view")
            self.receipt[field] = value
            with self.subTest(field=field), self.assertRaises(review.ReviewError):
                self.check_inputs()
        self.load("loss-during-climb")
        self.receipt["motion_reference"]["status"] = "HORIZON"
        with self.assertRaisesRegex(review.ReviewError, "motion reference"):
            self.check_inputs()
        self.load("station-split")
        self.receipt["motion_reference"]["peaks"]["single"]["thrust_N"]["max_abs"] = .01
        with self.assertRaisesRegex(review.ReviewError, "motion reference peak"):
            self.check_inputs()

    def test_fabricated_completion(self):
        self.load("loss-during-climb")
        self.receipt["observed"]["status"] = "HORIZON"
        self.reject("receipt observations")
        self.edit_frame(1527, lambda item: item["plant"].__setitem__(1, 4))
        self.reject("ground crossing")

    def test_missing_phase_is_not_zero(self):
        self.load("single-bias")
        self.receipt["observed"]["height_peaks_m"]["descent"] = 0.
        self.reject("receipt observations")

    def test_rehashed_summary(self):
        self.load("station-split")
        self.edit_summary(200, off_vector=0)
        self.reject("frame 200 off_vector")

    def test_rehashed_false_attitude_and_underreported_limit(self):
        self.load("loss-during-climb")
        self.edit_frame(1100, lambda item: item["plant"].__setitem__(36, .50))
        self.edit_summary(1100, roll_rad=.50)
        self.reject("motion attitude")

        def tilt(item):
            plant = item["plant"]
            plant[9:13] = [math.cos(.25), math.sin(.25), 0., 0.]
            plant[35] = .5 * 1.225 * max(0., plant[6]) ** 2
            plant[36:39] = [.50, 0., 0.]

        self.edit_frame(1100, tilt)
        self.edit_summary(1100, pitch_rad=0.)
        self.reject("motion limit flags")

    def test_seen_must_be_sent_in_this_frame(self):
        self.load("late-task")

        def invent_sender(item):
            self.assertEqual(item["status"][1], 3)
            for end in item["end"]:
                self.assertEqual(end[0], 5)
                end[0] = 7

        self.edit_frame(205, invent_sender)
        self.edit_summary(205, **{f"seen{i}": 7 for i in range(10)})
        self.reject("ballot provenance")

    def test_unreported_nonfinite_values(self):
        self.load("loss-during-climb")
        self.edit_frame(1100, lambda item: item["plant"].__setitem__(13, math.nan))
        self.reject("non-finite motion sample")
        self.load("isolated-view")
        self.edit_frame(7, lambda item: item["command"].__setitem__(12, math.inf))
        self.reject("non-finite command")

        def nonfinite_offer(item):
            data = bytearray(base64.b64decode(item["wire"][0]))
            for start in (20, 292):
                struct.pack_into(">d", data, start, -math.inf)
            item["wire"][0] = base64.b64encode(data).decode("ascii")

        self.load("isolated-view")
        self.edit_frame(7, nonfinite_offer)
        self.reject("non-finite proposal")

    def test_primary_height_injection(self):
        self.load("common-bias-reference")
        self.edit_frame(205, lambda item: item["nav_down"][0].__setitem__(0, 123.456))
        self.reject("height injection")

    def test_inconsistent_inertial_evidence(self):
        for name, frame, value in (("gradual-dual", 282, [13, 0.]), ("clean-inertial", 0, [0, 0.]),
                                   ("shared-inertial", 205, [8, math.inf]),
                                   ("primary-drift", 340, [8, 0.])):
            self.load(name)
            self.edit_frame(frame, lambda item: item["inertial"].__setitem__(0, value))
            with self.subTest(name=name):
                self.reject("inertial flags")

    def test_reference_rate_as_reported(self):
        def change(item):
            raw = bytearray(base64.b64decode(item["wire"][1]))
            for offset in (20 + 40, 292 + 40):
                struct.pack_into(">d", raw, offset, .4)
            item["wire"][1] = base64.b64encode(raw).decode()

        self.load("primary-inertial")
        self.edit_frame(223, change)
        self.reject("vertical offer")

    def test_disagreement_is_not_recovery(self):
        records = deepcopy(self.results)
        records["gradual-dual"]["trajectory"] = "0" * 64
        with self.assertRaisesRegex(review.ReviewError, "drift blind spots"):
            review.compare(records, self.options.full)

    def test_motion_limits_and_body_axes(self):
        plant = [0.] * 39
        plant[9] = 1.
        # Strict angular boundaries and both signs, one body rotation at a time.
        for axis, limit in enumerate((.40, .40, .70)):
            for angle in (limit, -limit, limit + .001, -limit - .001):
                sample = plant.copy()
                sample[9] = math.cos(angle / 2)
                sample[10 + axis] = math.sin(angle / 2)
                sample[36 + axis] = angle
                self.assertEqual(review.motion_limits(sample), (1 << axis) if abs(angle) > limit else 0)

        for speed, down, flags in ((20., 5., 0), (20., -6., 24), (19., 6., 16), (-20., 6., 16)):
            sample = plant.copy()
            sample[6:9] = [speed, 0., down]
            sample[35] = .5 * 1.225 * max(0., speed)**2
            self.assertEqual(review.motion_limits(sample), flags)
        # At 90 degrees of yaw the forward axis points east.
        plant[6:9] = [0., 20., 6.]
        plant[9] = plant[12] = math.sqrt(.5)
        plant[35] = 245.
        plant[38] = math.pi / 2
        self.assertEqual(review.motion_limits(plant), 4 | 8 | 16)
        plant[35] = 225.
        with self.assertRaisesRegex(review.ReviewError, "motion pressure"):
            review.motion_limits(plant)
        plant[9] = 0.
        with self.assertRaisesRegex(review.ReviewError, "motion quaternion"):
            review.motion_limits(plant)

    def test_false_hold_even_when_endpoint_agrees(self):
        self.load("gap-strict")

        def change(item):
            item["command"][4] += 1
            item["end"][4][13] += 1

        self.edit_frame(202, change)
        self.reject("applied command or hold")

    def test_rehashed_allocation(self):
        self.load("isolated-view")

        def change(item):
            item["allocation"][1][0] ^= 1

        self.edit_frame(99, change)
        self.reject("allocation residual flags")

    def test_allocation_thresholds(self):
        record = [0, 1., 0., 0., 0., -150., 150., -150., 50.]
        limited = [9, 1., 0., 0., 0., 150.01, 0., 0., -50.01]
        projected = review.allocation([record, None, limited], {0, 2}, [0., 1., 1.1, 6998.9, 6999., 7000.])
        self.assertEqual(projected["allocation_limited"], 4)
        self.assertEqual(projected["thrust_bound"], 51)

    def test_short_or_changed_trace(self):
        self.load("gap-reboot")
        self.receipt["trace_sha256"] = "0" * 64
        self.reject("trace hash")
        self.trace = self.trace.splitlines(keepends=True)[0]
        self.reject("short or malformed")

    def test_cross_case_regressions(self):
        changes = [
            ("station-split", "frames", "off_vector", 0),
            ("gap-reboot", "frames", "revalidated", 1),
            ("common-bias-tracker-lost", "final", "height_m", 0.),
            ("reference-drift", "frames", "reference", 0),
            ("primary-inertial", "frames", "pair_used", 780),
            ("gradual-dual", "frames", "unavailable", 0),
            ("successive-faults", "frames", "pair_used", 71),
            ("stepped-reference", "first", "unavailable", 630),
            ("abrupt-then-gap-inertial", "final", "votes7", 7),
            ("receiver-drift", "first", "held", 212),
            ("loss-during-climb", "frames", "limits", 1),
            ("loss-feedforward", "first", "allocation_limited", None),
            ("latch-edge", "frames", "held", 1),
            ("latch-miss", "frames", "held", 3),
            ("latch-recover", "frames", "revalidated", 0),
            ("latch-common", "frames", "held", 2),
            ("latch-reboot", "frames", "revalidated", 1),
            ("loss-latched", "first", "thrust_bound", 1039),
            ("loss-latched-feedforward", "frames", "held", 3),
        ]
        if self.options.full:
            changes.append(("conversion-feedforward", "height_peaks_m", "conversion", 0.))
            changes.append(("conversion-latched", "frames", "tracking_alert", 1014))
        for name, group, key, value in changes:
            records = deepcopy(self.results)
            records[name][group][key] = value
            with self.subTest(case=name), self.assertRaises(review.ReviewError):
                review.compare(records, self.options.full)

    def test_mixed_engines(self):
        def different_engine(folder, row, tools):
            return self.results[row["id"]], ("a" if row["id"] == "gap-strict" else "b") * 64

        with patch.object(review, "assess", different_engine), self.assertRaisesRegex(
                review.ReviewError, "mixed engine"):
            review.review(self.options.run, self.options.full)


if __name__ == "__main__":
    DistributedReview.options = review.arguments()
    unittest.main(argv=["test_distributed.py"])
