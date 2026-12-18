# SPDX-License-Identifier: GPL-3.0-or-later
"""Negative controls for paired scenarios, plane interpolation and replay."""
from copy import deepcopy
import csv
import hashlib
import io
import json
import os
from pathlib import Path
import stat
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

if __package__:
    from . import run as sweep
else:
    import run as sweep


class Design(unittest.TestCase):
    def test_fixed_timing_matrix(self):
        plain = sweep.cases(True)
        self.assertEqual(set(sweep.LATCHED_ENDPOINTS), set(plain))
        for full, runs, intervals in ((False, 8, 8450), (True, 52, 114017)):
            groups = sweep.cases(full, True)
            self.assertEqual(len({c["id"] for group in groups.values() for c, _ in group}), runs)
            self.assertEqual(sum(c["expect"]["attempts"] for group in groups.values()
                                 for c, _ in group), intervals)
            for start, group in groups.items():
                self.assertEqual(group[:2], plain[start])
                for i in (0, 1):
                    old, raw = group[i]
                    new, latched = group[i+2]
                    self.assertNotIn("latch_us", json.loads(raw))
                    self.assertEqual(json.loads(latched)["latch_us"], 3500)
                    self.assertEqual(new["expect"]["attempts"], sweep.LATCHED_ENDPOINTS[start][i])
                    self.assertEqual(new["expect"]["checkpoints"][-1]["frame"],
                                     new["expect"]["attempts"] - 1)
                    self.assertEqual({k: v for k, v in old.items() if k not in ("id", "expect")},
                                     {k: v for k, v in new.items() if k not in
                                      ("id", "expect", "latch_us")})
        self.assertEqual(sweep.LATCHED_ENDPOINTS[400], (581, 587))
        self.assertEqual(sweep.LATCHED_ENDPOINTS[1000], (1526, 1529))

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
        names = ("loss-during-climb", "loss-feedforward", "loss-latched", "loss-latched-feedforward")
        for (case, _), name in zip(sweep.cases(False, True)[1000], names, strict=True):
            source = sweep.load((sweep.DISTRIBUTED / "cases" / (name + ".json")).read_bytes())
            self.assertEqual(case.get("latch_us"), source.get("latch_us"))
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
                    folder = root / "runs" / case["id"]
                    folder.mkdir()
                    for file in sweep.records.FILES:
                        (folder / file).touch()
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

    def test_timing_replay_checks_every_case_and_delta(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(sweep.subprocess, "run") as runner:
            root = Path(directory)
            (root / "cases").mkdir()
            for group in sweep.cases(False, True).values():
                for case, raw in group:
                    (root / "cases" / (case["id"] + ".json")).write_bytes(raw)
                    folder = root / "runs" / case["id"]
                    folder.mkdir(parents=True)
                    for file in sweep.records.FILES:
                        (folder / file).touch()
            report = root / "comparison.csv"
            report.write_bytes(b"delta_held_frames\n0\n")
            with self.assertRaisesRegex(ValueError, "wrong study"):
                sweep.study(Path("."), root, False, True)
            runner.assert_not_called()
            runner.return_value.returncode = 0
            with patch.object(sweep, "compare", return_value=b"delta_held_frames\n2\n"):
                with self.assertRaisesRegex(ValueError, "comparison differs"):
                    sweep.study(Path("."), root, False, True, True)
            self.assertEqual(runner.call_args.args[0].count("--case"), 8)
            self.assertIn("--verify", runner.call_args.args[0])
            self.assertEqual(report.read_bytes(), b"delta_held_frames\n0\n")


class LocalFiles(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.data = self.root / "comparison.csv"
        self.data.write_bytes(b"123")

    def test_size_link_and_directory(self):
        self.assertEqual(sweep.read_local(self.data, 3), b"123")
        with self.assertRaisesRegex(ValueError, "oversized"):
            sweep.read_local(self.data, 2)
        with self.assertRaisesRegex(ValueError, "unsafe"):
            sweep.read_local(self.root, 3)
        (self.root / "other").hardlink_to(self.data)
        with self.assertRaisesRegex(ValueError, "unsafe"):
            sweep.read_local(self.data, 3)

    def test_windows_reparse_point(self):
        original = Path.lstat

        def as_link(path):
            if path == self.data:
                return SimpleNamespace(st_mode=stat.S_IFREG, st_nlink=1,
                                       st_file_attributes=stat.FILE_ATTRIBUTE_REPARSE_POINT)
            return original(path)

        with patch.object(Path, "lstat", as_link), self.assertRaisesRegex(ValueError, "unsafe"):
            sweep.read_local(self.data, 3)

    @unittest.skipIf(os.name == "nt", "POSIX links")
    def test_parent_input_and_report_links(self):
        folder = self.root / "outside"
        folder.mkdir()
        alias = self.root / "alias"
        alias.symlink_to(folder, target_is_directory=True)
        with patch.object(sweep.subprocess, "run") as runner:
            with self.assertRaisesRegex(ValueError, "unsafe"):
                sweep.study(Path("."), alias / "new", False, False, True)
            self.assertFalse((folder / "new").exists())
            with self.assertRaisesRegex(ValueError, "unsafe"):
                sweep.study(Path("."), alias, False, True, True)
            dangling = self.root / "dangling"
            dangling.symlink_to(folder / "missing", target_is_directory=True)
            with self.assertRaisesRegex(ValueError, "unsafe"):
                sweep.study(Path("."), dangling, False, False, True)
            for name in ("comparison.csv", "unit.json"):
                link = folder / name
                link.symlink_to(self.data)
                with self.assertRaisesRegex(ValueError, "unsafe"):
                    sweep.read_local(link, 3)
            runner.assert_not_called()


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

    def test_timing_delta_holds_profile_fixed(self):
        def metrics(folder, case, raw, timing):
            self.assertTrue(timing)
            latched = "latch_us" in case
            base = 2 if case["climb_feedforward"] else 1
            return dict(attempts=case["expect"]["attempts"], held_frames=base + int(latched),
                        allocation_limited_frames=10 - int(latched), down_mps=base + .25 * latched,
                        crossing_s=4. - .5 * latched)
        with patch.object(sweep, "measure", side_effect=metrics), patch("builtins.print"):
            report = sweep.compare(sweep.cases(False, True), Path("."), True)
        rows = list(csv.DictReader(io.StringIO(report.decode("ascii"))))
        self.assertEqual([r["profile"] for r in rows], ["baseline", "feedforward"] * 2)
        self.assertEqual([int(r["delta_attempts"]) for r in rows], [0, -1, -2, -1])
        for row in rows:
            self.assertEqual(int(row["latch_us"]), 3500)
            self.assertEqual(float(row["delta_down_mps"]), .25)
            self.assertEqual(float(row["delta_crossing_s"]), -.5)
            self.assertEqual(int(row["delta_held_frames"]), 1)
            self.assertEqual(int(row["delta_allocation_limited_frames"]), -1)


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

    def read(self, receipt, timing=False):
        (self.folder / "receipt.json").write_bytes(json.dumps(receipt).encode())
        return sweep.measure(self.folder, self.case, self.raw, timing)

    def test_holds_are_full_frame_events(self):
        obs = self.receipt["observed"]
        for held, longest in ((0, 0), (1, 1), (2, 1), (2, 2)):
            obs["frames"]["held"] = held
            obs["max_hold_frames"] = longest
            result = self.read(self.receipt, True)
            self.assertEqual((result["held_frames"], result["max_hold_frames"]), (held, longest))
        for held, longest in ((True, 1), (3, 1), (1, False), (1, 2), (1, 0), (0, -1)):
            obs["frames"]["held"] = held
            obs["max_hold_frames"] = longest
            with self.subTest(held=held, longest=longest), self.assertRaises(ValueError):
                self.read(self.receipt, True)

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
