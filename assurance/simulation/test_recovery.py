# SPDX-License-Identifier: GPL-3.0-or-later
"""Independent mutations of the reviewed recovery scenarios, report and comparisons."""
import argparse
from copy import deepcopy
import csv
from dataclasses import replace
import io
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    import recovery as r
finally:
    sys.path.pop(0)


class Integrity(unittest.TestCase):
    def test_last_shared_step_and_rejected_attempt(self):
        full = dict(steps=5, attempts=5, terminal="HORIZON", first_hold=2)
        short = dict(steps=3, attempts=4, terminal="NUMERIC", first_hold=3)
        self.assertEqual(r.event_window(full, short, "first_hold"), ("shared", "rejected"))
        self.assertEqual(r.event_window(dict(full, first_hold=3), dict(short, first_hold=None),
                                        "first_hold"), ("later", "never"))
        for k in (-1, True, 4, 2.0):
            with self.subTest(frame=k), self.assertRaisesRegex(r.ReviewError, "first event"):
                r.event_window(full, dict(short, first_hold=k), "first_hold")
        with self.assertRaisesRegex(r.ReviewError, "rejected attempt"):
            r.event_window(full, dict(short, terminal="GROUND"), "first_hold")

    def test_pinned_stimulus_and_all_regression_targets(self):
        vectors = r.cases.select(full=True)
        self.assertEqual(r.fingerprint(vectors), r.CATALOG)
        v = vectors[2]
        for modified in (replace(v, source=v.source+b" "), replace(v, expected={}),
                         replace(v, family="other"), replace(v, quick=not v.quick)):
            self.assertNotEqual(r.fingerprint(vectors[:2]+[modified]+vectors[3:]), r.CATALOG)

    def test_bounded_ordered_report(self):
        def report(names, header=r.HEADER):
            output = io.StringIO()
            writer = csv.writer(output)
            writer.writerow(header)
            for name in names:
                writer.writerow([name]+[""]*(len(header)-1))
            return output.getvalue().encode("ascii")
        for full in (True, False):
            names = [v.name for v in r.cases.select(full)]
            self.assertEqual([v.name for v in r.selection(report(names))[0]], names)
            for damaged in (report(names[1:]), report(names + [names[0]]), report(names[::-1]),
                            report(names, r.HEADER[:-1]+["fault"]), report(names)+b"short,row\n"):
                with self.assertRaises(r.ReviewError):
                    r.selection(damaged)

    def test_every_output_column(self):
        self.assertEqual(len(r.HEADER), 94)
        values = dict.fromkeys(r.HEADER, 1)
        values.update(terminal="NUMERIC", fault="station-cap", crossing_s=None, down_mps=None,
                      horizontal_mps=None, peak_rate_error_mps=.00034)
        clean = {k: "" if v is None else str(v) for k, v in values.items()}
        r.audit.check_fields(clean, values, r.HEADER)
        for name in r.HEADER:
            for value in ("nan", "inf", "2"):
                with self.subTest(column=name, value=value), self.assertRaises(r.ReviewError):
                    r.audit.check_fields(dict(clean, **{name: value}), values, r.HEADER)

    def test_both_phases_of_derating(self):
        tau = 125
        old, new = [4500.]*6, [5500.]*6
        before = [3500.]*6
        cap = dict(thrust_n=3800, stations=1)
        decay, lately = math.exp(-5./tau), math.exp(-1.5/tau)
        normal = 3500.*decay+4500.*(lately-decay)+5500.*(1.-lately)
        final = [3500.*decay+3800.*(1.-decay)] + [normal]*5
        r.audit.actuator_check(before, final, old, new, 0, tau, 3500, cap)
        for first, second in ((3800, 5500), (4500, 3800), (0, 0)):
            one_phase = 3500.*decay+first*(lately-decay)+second*(1.-lately)
            with self.assertRaisesRegex(r.ReviewError, "request to thrust response"):
                r.audit.actuator_check(before, [one_phase]+final[1:], old, new, 0, tau, 3500, cap)

    def test_numerical_stop_has_no_interpolated_result(self):
        v, = r.cases.select(names=("imu-onset-rate",))
        observation = r.Observation(v)
        values = dict.fromkeys(r.audit.HEADER, 0)
        values.update(horizontal_mps=None, crossing_s=None, down_mps=0.)
        with patch.object(r.audit, "check_fields"), self.assertRaisesRegex(r.ReviewError, "fabricated"):
            observation.finish({}, values)


class Evidence(unittest.TestCase):
    root = None

    @classmethod
    def setUpClass(cls):
        if cls.root is None:
            raise unittest.SkipTest("supply --study for recorded adverse comparisons")
        with patch("subprocess.Popen", side_effect=AssertionError("external process during review")):
            cls.results = r.review(cls.root)

    def test_matched_windows_and_different_terminal_times(self):
        full = len(self.results) == 290
        totals = r.pairs(self.results)
        self.assertEqual(sum(v["n"] for v in totals.values()), 198 if full else 45)
        self.assertEqual(totals["rate"]["later_hold"], [9 if full else 3, 0])
        self.assertEqual(totals["rate"]["hold"][:2], [0, 0])
        self.assertEqual(totals["comp"]["hold"][:2], [3, 1])
        self.assertEqual(totals["comp"]["different_stop"], 9 if full else 3)
        self.assertEqual(totals["tail"]["crossings"], 55 if full else 8)
        self.assertGreater(totals["tail"]["down_range"][1], 7.25)
        for mode, counts in totals.items():
            for event in ("hold", "limit"):
                self.assertEqual(sum(counts[event]), counts["n"], mode)
                self.assertEqual(counts["rejected_"+event], [0, 0], mode)
        with self.assertRaisesRegex(r.ReviewError, "incomplete paired"):
            r.pairs({k: v for k, v in self.results.items() if k != "common-rate"})
        with patch.dict(self.results["common-rate"]["values"], {"id": "common-base"}), \
                self.assertRaisesRegex(r.ReviewError, "outcome mismatch"):
            r.pairs(self.results)

    def test_unmatched_stimulus_cannot_be_compared(self):
        vectors = r.cases.select(full=len(self.results) == 290)
        changed = [replace(v, source=v.source.replace(b'"thrust_tau_ms": 45', b'"thrust_tau_ms": 46'))
                   if v.name == "common-rate" else v for v in vectors]
        self.assertNotEqual(vectors, changed)
        with patch.object(r.cases, "select", return_value=changed), \
                self.assertRaisesRegex(r.ReviewError, "paired stimuli differ"):
            r.pairs(self.results)

    def test_negative_and_positive_controls_are_both_required(self):
        updates = (
            ("one-slow-base", "post_clear_zero_frames", 0),
            ("joint-restart-base", "horizontal_mps", 0.),
            ("cross-restart-base", "first_wrong", None),
            ("cap-release-base", "derated_steps", 20),
            ("cap-asymmetric-comp", "max_hold_frames", 0),
            ("cap-asymmetric-tail", "held_frames", 0),
            ("anchor-95-tail", "lane2_confirm_frame", 923),
            ("anchor-95-comp", "lane1_confirm_frame", 924),
            ("common-rate", "rate_ready_lane_frames", 1896),
            ("common-rate", "allocation_limited_frames", 0),
            ("common-rate", "peak_rate_error_mps", 0.),
            ("delay-4-both", "down_mps", 1.),
            ("delay-pulse-combined", "first_refusal", None),
            ("split-sources-rate", "rate_selected_frames", 221),
            ("tracker-gap-rate", "first_refusal", None),
            ("imu-onset-rate", "terminal", "GROUND"),
        )
        for name, key, value in updates:
            with self.subTest(case=name, field=key), patch.dict(self.results[name]["values"],
                    {key: value}), self.assertRaises(r.ReviewError):
                r.contrast(self.results)
        for name in ("recover-rates-rate", "triple-rate", "imu-onset-base", "split-sources-rate"):
            with patch.dict(self.results[name], {"body": b"changed"}), self.assertRaises(r.ReviewError):
                r.contrast(self.results)

    def test_forged_receipt_and_recomputed_measurements(self):
        name = "cap-release-base"
        v, = r.cases.select(names=(name,))
        root = self.root / "runs" / name
        tools = r.audit.safety.tool_hashes()
        source, case, receipt = r.audit.host.metadata(root, name)
        row = next(row for row in r.selection((self.root/"recovery.csv").read_bytes())[1]
                   if row["id"] == name)
        for field in ("tools_sha256", "trace_sha256", "summary_sha256", "observed", "motion_reference"):
            changed = deepcopy(receipt)
            if field == "motion_reference":
                changed[field]["peaks"]["single"]["thrust_N"]["max_abs"] = 999.
            else:
                changed[field] = "corrupt"
            with self.subTest(field=field), patch.object(r.audit.host, "metadata",
                    return_value=(source, case, changed)), self.assertRaises(ValueError):
                r.audit.assess(root, v, row, tools, r.Observation(v))
        for key in ("derated_steps", "post_clear_zero_frames", "post_clear_active_lane_frames"):
            with self.subTest(key=key), self.assertRaises(r.ReviewError):
                r.audit.assess(root, v, dict(row, **{key: "0"}), tools, r.Observation(v))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--study", type=Path)
    args, rest = parser.parse_known_args()
    Evidence.root = args.study
    unittest.main(argv=[sys.argv[0], *rest])
