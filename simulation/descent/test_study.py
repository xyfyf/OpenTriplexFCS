# SPDX-License-Identifier: GPL-3.0-or-later
"""Matrix, layout, report regeneration and safe offline rendering regressions."""
from collections import Counter
import csv
import io
import json
import os
from pathlib import Path
import re
import tempfile
import unittest
from unittest.mock import patch

import conditions as matrix
import run
from test_metrics import sample
import view


class Matrix(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.full = matrix.select(full=True)
        cls.quick = matrix.select()
        with (matrix.HERE / "conditions.csv").open(encoding="ascii", newline="") as f:
            reader = csv.reader(f)
            next(reader)
            cls.first = next(reader)

    def test_population(self):
        for subset, count, attempts, results in (
            (self.quick, 29, 56976, (25, 2, 2)),
            (self.full, 339, 706381, (317, 17, 5)),
        ):
            self.assertEqual(len(subset), count)
            self.assertEqual(sum(v.case["expect"]["attempts"] for v in subset), attempts)
            actual = Counter(v.case["expect"]["status"] for v in subset)
            self.assertEqual(actual, dict(zip(view.TERMINALS, results)))
            self.assertEqual(len({v.name for v in subset}), count)
        self.assertEqual({v.family for v in self.full}, set(matrix.FAMILIES))
        self.assertEqual(tuple(v for v in self.full if v.quick), tuple(self.quick))
        self.assertEqual(len(view.PAIRS), 18)
        self.assertEqual(view.NAMES, {v.name for v in self.quick})
        self.assertEqual(len(run.INPUTS)+len(run.metrics.FIELDS), 70)

    def test_selection_and_canonical_input(self):
        self.assertEqual(len(matrix.select(family="response")), 80)
        sample = matrix.select(names=("pulse-1-6", "base-1000"))
        self.assertEqual([v.name for v in sample], ["base-1000", "pulse-1-6"])
        for v in self.full:
            self.assertEqual(matrix.load(v.source), v.case)
            # Decoding also fills optional defaults absent from the source.
            raw = json.loads(v.source)
            self.assertEqual(v.source, (json.dumps(raw, sort_keys=True, indent=2)+"\n").encode())
        for selection in (dict(family="other"), dict(names=["nonexistent"]), dict(names=["../out"]),
                          dict(full=True, family="response"), dict(names=["base-1000"]*2)):
            with self.assertRaises(ValueError):
                matrix.select(**selection)

    def test_malformed_inputs(self):
        for key, value in (("family", "custom"), ("quick", "01"), ("id", "../file"),
                           ("stations", "64"), ("onset", "-1"), ("attempts", "03"),
                           ("vertical", "external"), ("policy", "missing"), ("tau_ms", "251"),
                           ("confirm", "6"), ("diagnostic", "integrated"), ("first_p2", "0"),
                           ("noise_n", "1"), ("disturbance", "unknown"), ("holds", "99999"),
                           ("duration", "99999"), ("terminal", "DONE")):
            row = self.first.copy()
            row[matrix.COLUMNS.index(key)] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                matrix.compile_row(row)
        with self.assertRaises(ValueError):
            matrix.compile_row(self.first[:-1])

    def test_disturbance_scope(self):
        for code, kind in (("imu", "imu-drop"), ("boot", "restart"), ("veto", "monitor-veto"),
                           ("pause", "lane-pause")):
            events = matrix.events(code+"-3-11", 50, 10)
            self.assertEqual(events, [dict(kind=kind, lanes=3, start=11, end=12+(code=="pause"))])
        self.assertEqual(matrix.events("gap-88", 200, 90)[1]["start"], 88)
        self.assertEqual(matrix.events("cold", 200, 90)[2]["start"], 67)
        self.assertEqual(matrix.events("shared", 200, 90)[1]["kind"], "tracker-bias")
        for token in ("boot-8-0", "veto-2-01", "gap--1", "gap-0009"):
            with self.assertRaises(ValueError):
                matrix.events(token, 100, 10)

    def test_report_never_relearns_outcomes(self):
        target = next(v for v in self.quick if v.name == "endpoint-400")
        stats = dict.fromkeys(run.metrics.FIELDS, 0)
        stats.update(target.expected)
        with patch.object(run.metrics, "measure", return_value=stats):
            result = run.extract([target], Path())
            self.assertEqual(len(next(csv.reader(io.StringIO(result.decode())))), 70)
            for key in (*target.expected, "peak_request_step_n", "switch_over_800_n_station_frames"):
                with self.subTest(key=key), patch.dict(stats, {key: 801}), self.assertRaises(ValueError):
                    run.extract([target], Path())


class Study(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.build = self.root / "host"
        self.build.mkdir()
        self.out = self.root / "study"
        self.path = self.root / "review.html"
        case = dict(id="fixture", frames=2, events=[], climb_feedforward=False, thrust_tau_ms=45,
                    expect=dict(status="HORIZON", attempts=2))
        self.v = matrix.Experiment("allocation", False, b"{}\n", case, {"limits_frames": 0})

    def simulate(self, build, runs, sources, inputs, check, replay):
        self.assertEqual(build, self.build)
        if check:
            return
        folder = runs / self.v.name
        folder.mkdir(parents=True)
        (folder / "scenario.json").write_bytes(self.v.source)
        (folder / "receipt.json").write_bytes(b"{}")
        with (folder / "trace.jsonl").open("w", encoding="ascii") as trace, \
                (folder / "summary.csv").open("w", encoding="ascii", newline="") as summary:
            for k in range(2):
                item, row = sample(k, status=1 if k==0 else 4)
                item.pop("descent")
                if not k:
                    writer = csv.DictWriter(summary, fieldnames=list(row))
                    writer.writeheader()
                trace.write(json.dumps(item)+"\n")
                writer.writerow(row)

    def execute(self, check=False):
        with patch.object(run, "invoke", self.simulate):
            return run.study(self.build, self.out, [self.v], check)

    def test_report_reconstructed_and_missing_crossing(self):
        raw = self.execute()
        self.assertEqual(self.execute(True), raw)
        row, = csv.DictReader(io.StringIO(raw.decode()))
        self.assertEqual([row[x] for x in run.metrics.CROSSING], [""]*3)
        file = self.out / run.REPORT
        file.write_bytes(raw+b"\n")
        with self.assertRaisesRegex(ValueError, "report differs"):
            self.execute(True)
        self.assertEqual(file.read_bytes(), raw+b"\n")

    def test_nonempty_output_and_input_changes(self):
        self.execute()
        with self.assertRaises(FileExistsError):
            self.execute()
        src = self.out / "cases" / "fixture.json"
        src.write_bytes(b"{ }")
        with patch.object(run, "invoke") as invocation, self.assertRaisesRegex(ValueError, "changed study"):
            run.study(self.build, self.out, [self.v], True)
        invocation.assert_not_called()
        src.write_bytes(self.v.source)
        (self.out / "runs" / "unselected").mkdir()
        with self.assertRaisesRegex(ValueError, "wrong study selection"):
            self.execute(True)

    def test_trace_changed_during_verification(self):
        self.execute()
        def change(*args):
            (self.out / "runs" / self.v.name / "trace.jsonl").write_bytes(b"{}\n")
        with patch.object(run, "invoke", change), self.assertRaisesRegex(ValueError, "records changed"):
            run.study(self.build, self.out, [self.v], True)

    def test_repository_and_build_overlap(self):
        for directory, build in ((matrix.HERE / "out", self.build), (self.root, self.build)):
            with self.assertRaises(ValueError):
                run.verify_location(build, directory)
        for vectors in ([], [self.v, self.v]):
            with self.assertRaisesRegex(ValueError, "empty or duplicate"):
                run.study(self.build, self.out, vectors, False)
        with self.assertRaisesRegex(ValueError, "29 standard cases"):
            run.study(self.build, self.out, [self.v], False, page=self.path)
        self.assertFalse(self.out.exists())

    def test_linked_run_and_report(self):
        self.execute()
        for file in (self.out / run.REPORT, self.out / "runs" / self.v.name / "trace.jsonl"):
            other = self.root / "duplicate"
            try:
                os.link(file, other)
            except OSError:
                self.skipTest("hard links unavailable")
            with self.assertRaises(ValueError):
                self.execute(True)
            other.unlink()

    @unittest.skipIf(os.name == "nt", "POSIX directory link")
    def test_linked_destination_not_followed(self):
        link = self.root / "redirect"
        link.symlink_to(self.build, target_is_directory=True)
        with self.assertRaises(ValueError):
            run.verify_location(self.build, link / "new")
        with self.assertRaises(ValueError):
            view.destination(link / "target.html", self.out, self.build, matrix.select())
        self.assertEqual(list(self.build.iterdir()), [])

    def test_view_rejects_unsafe_paths_and_existing_file(self):
        quick = matrix.select()
        view.destination(self.path, self.out, self.build, quick)
        self.path.write_text("preserve", encoding="ascii")
        self.out.mkdir()
        for p in (self.path, self.root / "a.txt", self.out / "file.html", self.build / "file.html",
                  matrix.HERE / "review.html", self.root / "missing" / "new.html"):
            with self.assertRaises(ValueError):
                view.destination(p, self.out, self.build, quick)
        self.assertEqual(self.path.read_bytes(), b"preserve")


class Display(unittest.TestCase):
    def test_numeric_failure_not_plotted(self):
        item, row = sample(1, status=3, diagnosis=(1, 0, 8), winners=(3,)*10)
        point = view.project_row(item, row, 1, True)
        self.assertEqual(point[:9], [None]*4+[1, 0, 8, 1023, 0])
        self.assertEqual(point[26:], [None]*6)
        item["descent"][0][2] = 3
        with self.assertRaises(ValueError):
            view.project_row(item, row, 1, True)

    def test_page_uses_exact_csp_and_no_external_data(self):
        text = view.render('[100,[],[],{}]').decode()
        self.assertIn('content="local-descent"', text)
        self.assertIn("connect-src 'none'", text)
        for tag in ("style", "script"):
            block, = re.findall(f"<{tag}>(.*?)</{tag}>", text, re.S)
            self.assertIn(f"{tag}-src 'sha256-{view.digest(block)}'", text)
        for fragment in ("http:", "https:", "/*STUDY*/", "innerHTML", "fetch(", "localStorage"):
            self.assertNotIn(fragment, text)
        for body in ('["</script>"]', '["file:///x"]', "alert(1)", "[1;2]", "[\n]"):
            with self.assertRaises(ValueError):
                view.render(body)

    def test_nonfinite_and_non_numeric_values(self):
        for val in (True, "1", None, float("inf"), float("nan")):
            with self.assertRaises(ValueError):
                view.number(val)


if __name__ == "__main__":
    unittest.main()
