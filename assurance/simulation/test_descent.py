# SPDX-License-Identifier: GPL-3.0-or-later
"""Boundary and mutation tests for the independent descent safety review."""
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
import csv
from dataclasses import replace
import io
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

if __package__:
    from . import descent as d
else:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    try:
        import descent as d
    finally:
        sys.path.pop(0)


def table(names, header=d.HEADER):
    output = io.StringIO()
    writer = csv.writer(output, lineterminator="\n")
    writer.writerow(header)
    for name in names:
        writer.writerow([name] + [""]*(len(d.HEADER)-1))
    return output.getvalue().encode("ascii")


class Boundaries(unittest.TestCase):
    def test_disposition_and_catalog_pin(self):
        d.register()
        quick, full = d.catalog()
        self.assertEqual(len(quick), 29)
        self.assertEqual(sum(v.case["expect"]["attempts"] for v in quick), 56976)
        first = quick[0]
        for changed in (replace(first, source=first.source+b" "), replace(first, expected={}),
                        replace(first, quick=False), replace(first, family="other")):
            vectors = [changed if v.name == first.name else v for v in full]
            with patch.object(d.conditions, "select", return_value=vectors), self.assertRaises(d.ReviewError):
                d.catalog()

    def test_only_default_and_full_report_in_order(self):
        quick, full = d.catalog()
        for vectors in (quick, full):
            names = [v.name for v in vectors]
            selected, rows = d.report_rows(table(names), quick, full)
            self.assertEqual((selected, list(rows)), (vectors, names))
            for forged in (table(names[1:]), table(names+[names[0]]), table(names[::-1]),
                           table(names[:-1]+[names[0]]), table(names, d.HEADER[:-1]+["id"]),
                           table(names)+b"bad,width\n"):
                with self.assertRaises(d.ReviewError):
                    d.report_rows(forged, quick, full)

    def test_all_seventy_columns_and_optional_values(self):
        values = dict.fromkeys(d.HEADER, 1)
        values.update(terminal="NUMERIC", crossing_s=None, horizontal_mps=None, down_mps=None,
                      peak_abs_roll_rad=.2, peak_request_step_n=800.)
        row = {k: str(v) if v is not None else "" for k, v in values.items()}
        self.assertEqual(len(row), 70)
        d.check_fields(row, values)
        for field in d.HEADER:
            for bad in ("2", "nan", "-inf"):
                with self.subTest(field=field), self.assertRaises(d.ReviewError):
                    d.check_fields(dict(row, **{field: bad}), values)
        with self.assertRaises(d.ReviewError):
            d.check_fields(dict(row, extra="0"), values)

    def test_crossing_interpolates_components_first(self):
        prior, state = [0.]*39, [0.]*39
        prior[0], prior[5], state[5] = 1, .5, 1.
        prior[6:9], state[6:9] = [2., 0., 1.], [0., 4., 3.]
        self.assertEqual(d.crossing(prior, state), (.0075, 2., math.sqrt(5.)))
        for pair in ((state, prior), (prior, prior), (state, state)):
            with self.assertRaises(d.ReviewError):
                d.crossing(*pair)

    def test_response_separates_latch_and_failed_station(self):
        before, old, new = [4000.]*6, [4300.]*6, [5000.]*6
        # Propagate each subinterval directly, independently of the review's
        # weighted closed-form expression.
        intermediate = 4300. - 300.*math.exp(-3.5/45.)
        after = [4000.*math.exp(-5./45.)] + [5000.+(intermediate-5000.)*math.exp(-1.5/45.)]*5
        d.actuator_check(before, after, old, new, 1, 45, 3500)
        new[0] = 0.
        d.actuator_check(before, after, old, new, 1, 45, 3500)
        for mask, tau, latch in ((0, 45, 3500), (8, 45, 3500), (1, 200, 3500), (1, 45, 0)):
            with self.assertRaises(d.ReviewError):
                d.actuator_check(before, after, old, new, mask, tau, latch)
        after[3] += .001
        with self.assertRaises(d.ReviewError):
            d.actuator_check(before, after, old, new, 1, 45, 3500)

    def test_input_and_parser_details_are_not_echoed(self):
        for error in (OSError("sentinel"), ValueError("sentinel"), KeyError("sentinel")):
            out, err = io.StringIO(), io.StringIO()
            with patch.object(d, "review", side_effect=error), redirect_stdout(out), redirect_stderr(err):
                self.assertEqual(d.main(["--study", "sentinel"]), 1)
            self.assertEqual(out.getvalue(), "")
            self.assertNotIn("sentinel", err.getvalue())
        with redirect_stdout(io.StringIO()):
            self.assertEqual(d.main(["--help"]), 0)
            self.assertEqual(d.main(["--study"]), 2)


class Evidence(unittest.TestCase):
    study = None

    @classmethod
    def setUpClass(cls):
        if cls.study is None:
            raise unittest.SkipTest("supply --study for paired record mutations")
        with patch("subprocess.Popen", side_effect=AssertionError("unexpected process")):
            cls.results = d.review(cls.study)

    def test_both_adverse_outcomes_are_preserved(self):
        for name, attempts in (("imu-1003-strict", 1247), ("lag-windowed-s0-a50-t200", 1208)):
            row = self.results[name]["values"]
            self.assertEqual((row["terminal"], row["attempts"], row["steps"]),
                             ("NUMERIC", attempts, attempts-1))
            self.assertIsNone(row["down_mps"])
        self.assertEqual(self.results["local-1000"]["body"], self.results["endpoint-1000"]["body"])
        self.assertNotEqual(self.results["local-1000"]["command"], self.results["endpoint-1000"]["command"])

    def test_suppressing_each_counterexample_fails(self):
        changes = (
            ("base-1000", ("values", "force_residual_frames"), 0),
            ("isolate-1000", ("values", "down_mps"), 1.),
            ("direct-1000", ("values", "yaw_residual_frames"), 0),
            ("local-400", ("changes",), []),
            ("endpoint-400", ("values", "clipped_station_frames"), 0),
            ("endpoint-reset", ("samples", 1021, "votes"), (7,)*10),
            ("endpoint-reset", ("wrong_votes",), 1),
            ("post-restart-1", ("body",), b"changed"),
            ("imu-1003-strict", ("values", "down_mps"), 0.),
            ("imu-1003-one-frame", ("samples", 1004, "votes"), (0,)*10),
            ("station-3", ("samples", 1003, "active"), (1,)*3),
            ("station-conversion", ("values", "down_speed_limit_frames"), 0),
            ("confirm-3", ("values", "lane2_confirm_frame"), 1003),
            ("pulse-1-6", ("values", "lane1_confirm_frame"), None),
            ("encoder-sample-s0-c6-a50", ("values", "lane1_confirm_frame"), 516),
            ("lag-windowed-s0-a50-t200", ("samples", 932, "votes"), (3,)*10),
            ("endpoint-lost", ("values", "yaw_limit_frames"), 0),
            ("coast-lost", ("values", "down_mps"), 1.5),
            ("precoast-93", ("samples", 2569, "age"), (99,)*3),
            ("precoast-94", ("samples", 2569, "used"), 7),
            ("joint-control-s0-a50-t200", ("controls",), []),
            ("joint-control-s0-a50-t200", ("samples", 917, "command"), (0.,)*6),
            ("joint-target-s0-a50-t200", ("samples", 924, "unavailable"), 0),
            ("latch-endpoint-s0-k1000-f0", ("values", "allocation_limited_frames"), 405),
        )
        for name, path, replacement in changes:
            altered = self.results.copy()
            altered[name] = deepcopy(altered[name])
            target = altered[name]
            for key in path[:-1]:
                target = target[key]
            target[path[-1]] = replacement
            with self.subTest(name=name), self.assertRaises(d.ReviewError):
                d.compare(altered)

    def test_in_memory_receipt_mutations(self):
        quick, full = d.catalog()
        vector = quick[0]
        raw = d.read_local(self.study / "descent.csv", 1024*1024)
        _, rows = d.report_rows(raw, quick, full)
        folder = self.study / "runs" / vector.name
        source, case, receipt = d.host.metadata(folder, vector.name)
        tools = d.safety.tool_hashes()
        for field, reason in (("source", "scenario or tool hashes"), ("tools_sha256", "scenario or tool hashes"),
                              ("motion_reference", "motion reference exceeded bound"),
                              ("trace_sha256", "trace digest mismatch"), ("observed", "audit findings mismatch")):
            changed = deepcopy(receipt)
            if field == "motion_reference":
                changed[field]["peaks"]["single"]["thrust_N"]["max_abs"] = 1.
            elif field != "source":
                changed[field] = "invalid"
            metadata = (source+b" " if field == "source" else source, case, changed)
            with patch.object(d.host, "metadata", return_value=metadata), self.subTest(field=field), \
                    self.assertRaisesRegex(ValueError, reason):
                d.assess(folder, vector, rows[vector.name], tools)


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--study":
        Evidence.study = Path(sys.argv[2])
        del sys.argv[1:]
    unittest.main()
