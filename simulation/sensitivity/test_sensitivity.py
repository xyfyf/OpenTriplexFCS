# SPDX-License-Identifier: GPL-3.0-or-later
"""Negative controls for paired scenarios, plane interpolation and replay."""
from copy import deepcopy
import csv
import hashlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import run as sweep
else:
    import run as sweep


class Design(unittest.TestCase):
    def test_pairing(self):
        short, full = sweep.cases(False), sweep.cases(True)
        self.assertEqual(list(short), [400, 1000])
        self.assertEqual(len(full), 13)
        self.assertEqual(short, {k: full[k] for k in short})
        for start, ((a, _), (b, _)) in full.items():
            with self.subTest(start=start):
                self.assertIs(a["climb_feedforward"], False)
                self.assertIs(b["climb_feedforward"], True)
                for case in (a, b):
                    self.assertEqual(case["events"], [
                        dict(kind="station-loss", stations=1, start=start, end=case["frames"])])
                    self.assertEqual(case["expect"]["status"], "GROUND")
                    self.assertGreater(case["expect"]["attempts"], start)
                self.assertEqual({k: v for k, v in a.items() if k not in
                                  ("id", "expect", "climb_feedforward")},
                                 {k: v for k, v in b.items() if k not in
                                  ("id", "expect", "climb_feedforward")})

    def test_existing_climb_cases(self):
        names = ("loss-during-climb", "loss-feedforward")
        for (case, _), name in zip(sweep.cases(False)[1000], names):
            source = sweep.load((sweep.DISTRIBUTED / "cases" / (name + ".json")).read_bytes())
            for key in ("climb_feedforward", "gap_policy", "height_check", "schema"):
                self.assertEqual(case[key], source[key])
            for key in ("attempts", "status"):
                self.assertEqual(case["expect"][key], source["expect"][key])
            self.assertEqual(source["events"], [dict(case["events"][0], end=source["frames"])])

    def test_interface_change(self):
        for key, value in (("SCHEMA", "future"), ("ABI", 0), ("PERIOD", 10000)):
            with self.subTest(key=key), patch.object(sweep, key, value), self.assertRaises(ValueError):
                sweep.cases(False)

    def test_output_location(self):
        with self.assertRaisesRegex(ValueError, "outside"):
            sweep.study(Path("."), sweep.HERE, False, False)
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(FileExistsError):
                sweep.study(Path("."), Path(directory), False, False)
            with self.assertRaisesRegex(ValueError, "wrong study"):
                (Path(directory) / "cases").mkdir()
                sweep.study(Path("."), Path(directory), True, True)

    def test_replay_input_and_comparison(self):
        # Isolate the wrapper's extra checks. The distributed runner tests
        # cover trace mutations and failed reference integration separately.
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "cases").mkdir()
            (root / "runs").mkdir()
            for pair in sweep.cases(False).values():
                for case, raw in pair:
                    (root / "runs" / case["id"]).mkdir()
                    source = root / "cases" / (case["id"] + ".json")
                    source.write_bytes(raw)
            source.write_bytes(raw + b"\n")
            with patch.object(sweep.subprocess, "run") as runner:
                with self.assertRaisesRegex(ValueError, "changed study input"):
                    sweep.study(Path("."), root, False, True)
                runner.assert_not_called()
                source.write_bytes(raw)
                (root / "comparison.csv").write_bytes(b"changed")
                runner.return_value.returncode = 0
                with patch.object(sweep, "compare", return_value=b"verified"):
                    with self.assertRaisesRegex(ValueError, "comparison differs"):
                        sweep.study(Path("."), root, False, True)
                self.assertIn("--verify", runner.call_args.args[0])
                self.assertEqual((root / "comparison.csv").read_bytes(), b"changed")

    def test_runner_failure_prevents_report(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(sweep.subprocess, "run") as runner:
            runner.return_value.returncode = 1
            root = Path(directory) / "failed-study"
            with self.assertRaisesRegex(ValueError, "distributed regression"):
                sweep.study(Path("."), root, False, False)
            self.assertFalse((root / "comparison.csv").exists())


class Interpolation(unittest.TestCase):
    def setUp(self):
        self.rows = [dict(frame=0, height_m=-.625, down_mps=1.),
                     dict(frame=1, height_m=-1.125, down_mps=3.)]

    def test_sample_clock(self):
        # Crossing a quarter of the way through input interval 1.
        self.assertEqual(sweep.crossing(self.rows, 2), (.00625, 1.5))
        self.rows[1]["height_m"] = -.75
        self.assertEqual(sweep.crossing(self.rows, 2), (.01, 3.))

    def test_invalid_terminal_segment(self):
        for index, key, value in ((1, "frame", 2), (0, "frame", 1), (0, "height_m", -.75),
                                  (1, "height_m", -.749), (1, "height_m", float("-inf")),
                                  (0, "down_mps", float("nan"))):
            rows = deepcopy(self.rows)
            rows[index][key] = value
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                sweep.crossing(rows, 2)
        with self.assertRaises(ValueError):
            sweep.crossing(self.rows[1:], 2)

    def test_difference_keeps_both_signs(self):
        def metrics(speed, time):
            return dict(down_mps=speed, crossing_s=time)
        data = [metrics(2., 4.), metrics(1., 5.), metrics(1., 3.), metrics(2., 2.)]
        with patch.object(sweep, "measure", side_effect=data), patch("builtins.print"):
            report = sweep.compare(sweep.cases(False), Path("."))
        rows = list(csv.DictReader(io.StringIO(report.decode("ascii"))))
        self.assertEqual([float(r["delta_down_mps"]) for r in rows], [-1., 1.])
        self.assertEqual([float(r["delta_crossing_s"]) for r in rows], [1., -1.])


class Evidence(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.folder = Path(d.name)
        self.case = dict(id="unit", expect=dict(status="GROUND", attempts=2))
        self.raw = json.dumps(self.case).encode()
        csv_data = b"frame,height_m,down_mps\n0,-.74,1.\n1,-.76,3.\n"
        (self.folder / "summary.csv").write_bytes(csv_data)
        self.receipt = dict(
            schema="opentriplex-distributed-receipt-1", layer="host-process-sil",
            passed=True, id="unit", scenario_sha256=hashlib.sha256(self.raw).hexdigest(),
            summary_sha256=hashlib.sha256(csv_data).hexdigest(),
            observed=dict(status="GROUND", attempts=2, frames=dict(
                limits=0, allocation_limited=1, thrust_bound=2)),
            motion_reference=dict(schema="opentriplex-motion-reference-1", id="unit",
                                  status="GROUND", attempts=2, compared=2))

    def read(self, receipt):
        (self.folder / "receipt.json").write_bytes(json.dumps(receipt).encode())
        return sweep.measure(self.folder, self.case, self.raw)

    def test_separate_event_counts(self):
        result = self.read(self.receipt)
        self.assertEqual([result[k + "_frames"] for k in sweep.COUNTS], [0, 1, 2])
        self.assertEqual(result["down_mps"], 2.)

    def test_changed_receipt(self):
        for key, value in (("passed", 1), ("schema", "future"), ("layer", "wrong"),
                           ("id", "other"), ("scenario_sha256", "0"), ("summary_sha256", "0")):
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.read(dict(self.receipt, **{key: value}))
        for section in ("observed", "motion_reference"):
            for field, value in (("attempts", 1), ("status", "NUMERIC"), ("status", "HORIZON")):
                changed = deepcopy(self.receipt)
                changed[section][field] = value
                with self.subTest(section=section, field=field), self.assertRaises(ValueError):
                    self.read(changed)
        for key, value in (("schema", "future"), ("compared", 1), ("id", "other")):
            changed = deepcopy(self.receipt)
            changed["motion_reference"][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.read(changed)

    def test_out_of_range_diagnostics(self):
        for key in sweep.COUNTS:
            for value in (True, -1, 3):
                changed = deepcopy(self.receipt)
                changed["observed"]["frames"][key] = value
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    self.read(changed)


if __name__ == "__main__":
    unittest.main()
