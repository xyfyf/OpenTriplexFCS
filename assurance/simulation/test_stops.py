# SPDX-License-Identifier: GPL-3.0-or-later
"""In-memory boundary and evidence mutations for the read-only stop review."""
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
import csv
from dataclasses import replace
import io
import math
from pathlib import Path
import stat
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    import stops as s
finally:
    sys.path.pop(0)


def table(header, vectors):
    out = io.StringIO()
    writer = csv.DictWriter(out, fieldnames=header, lineterminator="\n")
    writer.writeheader()
    for v in vectors:
        exp = v.case["expect"]
        writer.writerow(dict(id=v.name, terminal=exp["status"], attempts=exp["attempts"],
                             steps=exp["attempts"]-int(exp["status"] == "NUMERIC")))
    return out.getvalue().encode("ascii")


class Checks(unittest.TestCase):
    def test_four_selections_and_exact_stop_sets(self):
        for kind, header, catalog in (("descent", s.audit.HEADER, s.audit.conditions),
                                      ("recovery", s.recovery.HEADER, s.recovery.cases)):
            for full in (False, True):
                vectors = catalog.select(full=full)
                raw = table(header, vectors)
                inputs, reviewed, _ = s.selection(kind, raw)
                names = tuple(s.PROFILES[kind][2])
                self.assertEqual(tuple(v.name for v in reviewed), names if full else names[:2])
                self.assertEqual(len(inputs), s.PROFILES[kind][int(full)])
            for bad in (raw.replace(b"NUMERIC", b"GROUND", 1), raw.replace(b"GROUND", b"NUMERIC", 1),
                        table(header[:-1], vectors), table(header, vectors[::-1]), raw+b"bad,row\n",
                        raw.replace(vectors[0].name.encode("ascii"), b"../unexpected", 1)):
                with self.subTest(kind=kind), self.assertRaises(ValueError):
                    s.selection(kind, bad)

    def test_link_and_ambiguous_study(self):
        with patch.object(s, "validate_case"), patch.object(Path, "lstat"):
            with self.assertRaisesRegex(ValueError, "one study"):
                s.report_type(Path("ambiguous"))
        for mode, flags in ((stat.S_IFLNK, 0), (stat.S_IFDIR, stat.FILE_ATTRIBUTE_REPARSE_POINT)):
            info = SimpleNamespace(st_mode=mode, st_file_attributes=flags)
            with patch.object(Path, "lstat", return_value=info), patch.object(Path, "open") as opened:
                with self.assertRaises(ValueError):
                    s.report_type(Path("study"))
                opened.assert_not_called()

    def test_roll_rate_boundary_is_inclusive(self):
        x = s.dynamics.initial()
        for sign in (-1, 1):
            body = x[:10]+(sign*4.,)+x[11:13]
            beyond = x[:10]+(sign*math.nextafter(4., math.inf),)+x[11:13]
            with patch.object(s.dynamics, "kutta", side_effect=[body, beyond]):
                step, rate = s.trial(x, s.dynamics.HOVER_REQUEST, 1, 45, 2)
                self.assertEqual((step, rate), (2, beyond[10]))
            with patch.object(s.dynamics, "kutta", return_value=body):
                with self.assertRaisesRegex(ValueError, "no domain exit"):
                    s.trial(x, s.dynamics.HOVER_REQUEST, 1, 45, 2)

    def test_other_domain_failures_are_not_roll_rate_evidence(self):
        x = s.dynamics.initial()
        for component, value in ((0, 10001.), (2, .75), (4, 121.), (6, .9), (10, math.nan),
                                 (10, math.inf), (11, 4.1), (12, -4.1)):
            body = list(x[:13])
            body[10] = 4.1
            body[component] = value
            with patch.object(s.dynamics, "kutta", return_value=tuple(body)), \
                    self.subTest(component=component), self.assertRaises(ValueError):
                s.trial(x, s.dynamics.HOVER_REQUEST, 1, 45, 2)

    def test_cmd_and_hold_must_match_on_all_ten_endpoints(self):
        spec = s.DESCENT["imu-1003-strict"]
        observer = s.Observe(SimpleNamespace(case={}), spec, False)
        record = dict(frame=spec.hold, end=[[0]*8+[7, 1] for _ in range(10)],
                      command=[0.]*16, plant=[0]*39)
        observer(record, None, [0.]*16)
        for i in range(10):
            changed = deepcopy(record)
            changed["end"][i][9] = 0
            with self.assertRaisesRegex(ValueError, "hold"):
                observer(changed, None, [0.]*16)
        with self.assertRaisesRegex(ValueError, "hold"):
            observer(record, None, [0.]*15+[.1])

    def test_first_roll_boundary(self):
        spec = s.RECOVERY["imu-onset-rate"]
        observer = s.Observe(SimpleNamespace(case={}), spec, False)
        record = dict(frame=spec.roll, end=[[0]*8+[7, spec.roll-spec.hold+1] for _ in range(10)],
                      command=[0.]*16, plant=[0]*39)
        record["plant"][2] = 1
        record["plant"][36] = -.40
        with self.assertRaisesRegex(ValueError, "first roll"):
            observer(record, None, [0.]*16)
        record["plant"][36] = math.nextafter(-.40, -math.inf)
        observer(record, None, [0.]*16)

    def test_cli_does_not_echo_input(self):
        output = io.StringIO()
        with redirect_stdout(output), redirect_stderr(output), \
                patch.object(s, "review", side_effect=ValueError("private-text")):
            self.assertEqual(s.main(["--study", "private-path"]), 1)
            self.assertEqual(s.main(["--build", "private-path"]), 2)
            self.assertEqual(s.main(["--help"]), 0)
        self.assertNotIn("private", output.getvalue())


class Evidence(unittest.TestCase):
    study = None

    @classmethod
    def setUpClass(cls):
        if cls.study is None:
            raise unittest.SkipTest("supply --study for recorded evidence")
        with patch("subprocess.Popen", side_effect=AssertionError("unexpected child process")), \
                patch.object(s, "terminal", wraps=s.terminal) as observe:
            cls.kind, cls.total, cls.results = s.review(cls.study)
        cls.calls = [call.args for call in observe.call_args_list]

    def test_accounting(self):
        small, _, expected = s.PROFILES[self.kind]
        self.assertEqual(len(self.calls), 2 if self.total == small else len(expected))
        for o in self.results.values():
            self.assertEqual(o.committed_holds, o.spec.frame-o.spec.hold)
            self.assertEqual(o.committed_limits, o.spec.frame-o.spec.roll)
            self.assertEqual(o.limited, o.committed_limits+1)
            self.assertEqual(o.held, o.committed_holds+1)

    def test_no_commit_or_fabricated_crossing(self):
        for case, spec, before, state, command in self.calls:
            for j, value in ((0, spec.frame+1), (1, 2), (2, 0), (5, .75), (13, 4.1)):
                changed = state.copy()
                changed[j] = value
                with self.assertRaisesRegex(ValueError, "changed state"):
                    s.terminal(case, spec, before, changed, command)

    def test_wrong_substep_sign_and_loss(self):
        for case, spec, before, state, command in self.calls:
            with self.assertRaisesRegex(ValueError, "failing substep"):
                s.terminal(case, replace(spec, substep=3-spec.substep), before, state, command)
            with self.assertRaisesRegex(ValueError, "wrong sign"), \
                    patch.object(s, "trial", return_value=(spec.substep, -spec.sign*4.1)):
                s.terminal(case, spec, before, state, command)
            for altered in (dict(case, events=[]), dict(case, latch_us=3200)):
                with self.assertRaisesRegex(ValueError, "unreviewed dynamics"):
                    s.terminal(altered, spec, before, state, command)

    def test_refinement_must_agree(self):
        case, spec, before, state, command = self.calls[0]
        rate = spec.sign*4.1
        offset = (spec.substep-1)*8
        with patch.object(s, "trial", side_effect=[(spec.substep, rate), (offset+1, rate),
                                                   ((offset+8)*16, rate)]), \
                self.assertRaisesRegex(ValueError, "inconsistent refinement"):
            s.terminal(case, spec, before, state, command)


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--study":
        Evidence.study = Path(sys.argv[2])
        del sys.argv[1:]
    unittest.main()
