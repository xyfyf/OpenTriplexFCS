# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit tests. No build, recorded flight data or network required."""
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import run as study
else:
    import run as study


class Detector(unittest.TestCase):
    def test_windows_persistence_and_strict_boundary(self):
        detector = study.Residual()
        flagged = {limit: [] for limit in study.THRESHOLDS}
        for k in range(223):
            for limit in detector.observe(.045 if k >= 20 else 0., 0.):
                flagged[limit].append(k)
        # At 20 and 200 the left endpoint is the first old sample.
        self.assertEqual(flagged[45], [])
        self.assertEqual(flagged[12], list(range(22, 40)) + list(range(202, 220)))
        self.assertEqual(flagged[2], flagged[12])
        detector = study.Residual()
        alarms = [detector.observe(math.nextafter(.045, 1.) if k >= 20 else 0., 0.)
                  for k in range(23)]
        self.assertNotIn(45, alarms[21])
        self.assertIn(45, alarms[22])

    def test_no_pooling_between_lanes_or_windows(self):
        monitors = [study.Residual(), study.Residual()]
        for k in range(230):
            for i, device in enumerate(monitors):
                # At 200..201 the long window sees the first two high samples.
                # At 202 only the short window sees the high sample at 182.
                high = k in ((0, 1, 182) if i == 0 else (2, 3))
                self.assertFalse(device.observe(.08 if high else 0., 0.))

    def test_real_acceleration_and_invalid_samples(self):
        detector = study.Residual()
        for k in range(400):
            self.assertFalse(detector.observe(.4 + k * .005, 1.))
        for bad in ((float("nan"), 0.), (0., float("inf"))):
            with self.assertRaises(study.StudyError):
                detector.observe(*bad)

    def test_two_indistinguishable_vertical_histories(self):
        # Units are mm/s and micrometres. Unknown initial speed, zero acceleration.
        def samples(k, speed, offsets):
            return tuple(((speed + bias) * 5 * k, speed + bias) for bias in offsets), 0

        for k in range(3001):
            self.assertEqual(samples(k, 0, (39, 39)), samples(k, 39, (0, 0)))
            # The same observations can even exchange the healthy source.
            self.assertEqual(samples(k, 0, (0, 39)), samples(k, 39, (-39, 0)))
        self.assertEqual(39 * 5 * 3000, 585000)


class Study(unittest.TestCase):
    def test_profiles(self):
        scenarios = {name: study.load(raw) for name, raw in study.cases().items()}
        self.assertEqual(len(scenarios), 10)
        self.assertTrue(all(case["frames"] == 3000 and case["dual_window"]
                            and all(e["lanes"] == 7 for e in case["events"])
                            for case in scenarios.values()))
        for kind in ("repeat", "reverse"):
            a, b = (scenarios[f"{kind}-{gap}"]["events"] for gap in (19, 20))
            self.assertEqual(a[0], b[0])
            self.assertEqual(a[1]["start"], 289)
            self.assertEqual(dict(a[1], start=290), b[1])
        for name, count in (("common-39", 5), ("common-8", 11), ("constant-39", 1)):
            events = scenarios[name]["events"]
            self.assertEqual(len(events), count * 3)
            for start in {e["start"] for e in events}:
                same = [e for e in events if e["start"] == start]
                self.assertEqual({e["kind"] for e in same},
                                 {"primary-drift", "tracker-drift", "doppler-bias"})
                self.assertEqual(len({e["mmps"] for e in same}), 1)

    def test_record_changes_rejected_before_invocation(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(study, "distributed") as runner:
            root = Path(tmp)
            for name, raw in study.cases().items():
                folder = root / "runs" / name
                folder.mkdir(parents=True)
                for field in study.records.FILES:
                    (folder / field).write_bytes(raw if field == "scenario.json" else b"")
            original = root / "runs" / "clean" / "scenario.json"
            original.write_bytes(original.read_bytes() + b" ")
            with self.assertRaisesRegex(study.StudyError, "changed study scenario"):
                study.study(root, root, True)
            runner.assert_not_called()

    def test_no_overwrite_or_repository_output(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(study, "distributed") as runner:
            with self.assertRaises(FileExistsError):
                study.study(Path(tmp), Path(tmp), False)
            with self.assertRaises(study.StudyError):
                study.study(Path(tmp), study.HERE, False)
            runner.assert_not_called()

    def test_no_integration_across_missing_telemetry(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            receipt = dict(id=folder.name, passed=True,
                           observed=dict(status="HORIZON", attempts=study.FRAMES))
            (folder / "receipt.json").write_text(json.dumps(receipt), encoding="ascii")
            row = dict(frame=0, status=[0, 0, 0], end=[[7, 7, 7]] * 10,
                       inertial=[[0, 0.], [8, 0.], [8, 0.]])
            (folder / "trace.jsonl").write_text(json.dumps(row), encoding="ascii")
            with self.assertRaisesRegex(study.StudyError, "missing acceleration"):
                study.measure(folder)


if __name__ == "__main__":
    unittest.main()
