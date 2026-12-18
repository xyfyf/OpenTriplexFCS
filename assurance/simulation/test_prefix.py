# SPDX-License-Identifier: GPL-3.0-or-later
"""Read-only tests. Change records in memory only, even with --study."""
import base64
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
import csv
from hashlib import sha256
import io
from pathlib import Path
import stat
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

if __package__:
    from . import prefix as p
else:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    try:
        import prefix as p
    finally:
        sys.path.pop(0)


def packet(k, lane, x):
    raw = bytearray()
    for path in (0, 1):
        header = struct.pack(">4s4BIII", b"OT12", 1, lane, path, 0, 1, k, 5000*k+3200)
        proposal = [x] + [0.]*5 + [1.] + [0.]*6 + [1., 0.] + [0.]*16
        body = header + struct.pack(">31d", *proposal)
        raw.extend(body + struct.pack(">I", p.ballot.crc32c(body)))
    return base64.b64encode(raw).decode("ascii")


def sample(k, split):
    crossed = split and k >= 936
    wire = [packet(k, i, x) for i, x in enumerate((0., float(crossed), 1.))]
    end = [7, 7 if k == 917 else 3, 0 if crossed else 3, 3 if crossed else 0, 0, 0, 0, 0,
           4, k-935 if crossed else 0, 1, 1, 1, 0., 0.]
    backup = [[0]*4 + [n] + [0]*4 for n in (1, int(not split), 0)]
    if k == 917:
        backup[1][2] = int(not split)
    return dict(frame=k, wire=wire, command=[0.]*16, plant=[0.]*39,
                end=[end.copy() for _ in range(10)],
                height_source=[2, int(crossed) if split else 2, 0],
                rate_backup=backup)


def table(names):
    header = p.recovery_metrics.FIELDS
    output = io.StringIO()
    writer = csv.writer(output)
    writer.writerow(header)
    for name in names:
        writer.writerow([name] + [""]*(len(header)-1))
    return output.getvalue().encode("ascii")


class Prefix(unittest.TestCase):
    def test_selections(self):
        full = [SimpleNamespace(name=name, quick=name != "extra")
                for name in ("quick", *p.NAMES, "extra")]
        for names in (list(p.NAMES), [v.name for v in full if v.quick], [v.name for v in full]):
            vectors, pair, rows = p.selection(table(names), full)
            self.assertEqual([v.name for v in vectors], names)
            self.assertEqual(tuple(v.name for v in pair), p.NAMES)
            self.assertEqual(tuple(row[0] for row in rows), p.NAMES)
        for names in (p.NAMES[:1], p.NAMES[::-1], (*p.NAMES, p.NAMES[0]), (*p.NAMES, "../other")):
            with self.assertRaises(ValueError):
                p.selection(table(names), full)

    def test_only_one_input_change(self):
        catalog = p.recovery_cases.catalog()
        pair = [SimpleNamespace(case=p.safety.parse(catalog[name][0].source("rate", "GROUND", n)))
                for name, n in zip(p.NAMES, (1293, 1554))]
        p.check_stimuli(pair)
        for key, value in (("thrust_tau_ms", 75), ("gap_policy", "two-clean"), ("events", [])):
            changed = deepcopy(pair)
            changed[1].case[key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                p.check_stimuli(changed)

    def test_transition_and_twentieth_hold(self):
        for k in range(917, 956):
            p.contrast(k, sample(k, True), sample(k, False))

    def test_either_copy_or_missing_packet(self):
        left = sample(935, True)
        for i in range(3):
            for byte in (0, 20, 271, 272, 292, 543):
                right = sample(935, False)
                raw = bytearray(base64.b64decode(right["wire"][i]))
                raw[byte] ^= 1
                right["wire"][i] = base64.b64encode(raw).decode("ascii")
                with self.subTest(lane=i, byte=byte), self.assertRaisesRegex(ValueError, "OT12 difference"):
                    p.contrast(935, left, right)
        left["wire"][2] = ""
        with self.assertRaisesRegex(ValueError, "incomplete"):
            p.contrast(935, left, deepcopy(left))

    def test_first_difference_and_crossed_edge(self):
        for x, error in ((0., "OT12 difference"), (.5, "unexpected edge")):
            left = sample(936, True)
            left["wire"][1] = packet(936, 1, x)
            with self.assertRaisesRegex(ValueError, error):
                p.contrast(936, left, sample(936, False))

    def test_checks_longer_trace_through_terminal_frame(self):
        pair = [SimpleNamespace(name=name, case={"expect": {"attempts": n}})
                for name, n in zip(p.NAMES, (1293, 1554))]
        traces = [b"{}\n"*v.case["expect"]["attempts"] for v in pair]
        receipts = [{"trace_sha256": sha256(data).hexdigest()} for data in traces]
        for tail in (b"[]\n", b"{}\n{}\n", b""):
            streams = [io.BytesIO(traces[0]), io.BytesIO(traces[1][:-3]+tail)]
            with patch.object(Path, "open", side_effect=streams), patch.object(p, "contrast"), \
                    self.assertRaises(ValueError):
                p.compare(Path("runs"), pair, receipts)

    def test_changed_diagnostics_or_decision(self):
        for k, key, index, value in ((935, "plant", 0, 1), (935, "command", 1, 1),
                                      (936, "height_source", 1, 0), (923, "rate_backup", 1, [1]*9)):
            left = sample(k, True)
            left[key][index] = value
            with self.assertRaises(ValueError):
                p.contrast(k, left, sample(k, False))
        for i in range(10):
            left = sample(955, True)
            left["end"][i][8] = 0
            with self.assertRaisesRegex(ValueError, "endpoint"):
                p.contrast(955, left, sample(955, False))
        left = sample(955, True)
        left["end"].pop()
        with self.assertRaisesRegex(ValueError, "endpoint"):
            p.contrast(955, left, sample(955, False))

    def test_links_rejected_before_open(self):
        directory = SimpleNamespace(st_mode=stat.S_IFDIR)
        for link in (SimpleNamespace(st_mode=stat.S_IFLNK),
                     SimpleNamespace(st_mode=stat.S_IFREG, st_nlink=2),
                     SimpleNamespace(st_mode=stat.S_IFDIR,
                                     st_file_attributes=stat.FILE_ATTRIBUTE_REPARSE_POINT)):
            def info(path):
                if path.name == "study" and link.st_mode != stat.S_IFREG:
                    return link
                return link if path.name == "recovery.csv" else directory

            with patch.object(Path, "lstat", info), patch.object(Path, "open") as opened, \
                    self.assertRaises(ValueError):
                p.review(Path("study"))
            opened.assert_not_called()

    def test_no_external_diagnostics(self):
        out = io.StringIO()
        with redirect_stdout(out), redirect_stderr(out), \
                patch.object(p, "review", side_effect=ValueError("private-message")):
            self.assertEqual(p.main(["--study", "private-path"]), 1)
            self.assertEqual(p.main(["--build", "private-path"]), 2)
            self.assertEqual(p.main(["--help"]), 0)
        self.assertNotIn("private", out.getvalue())


class Evidence(unittest.TestCase):
    study = None

    def setUp(self):
        if self.study is None:
            self.skipTest("supply --study for recorded evidence")

    def test_review_and_changed_report(self):
        with patch("subprocess.Popen", side_effect=AssertionError("external command")), \
                patch.object(p, "check_outcomes", wraps=p.check_outcomes) as measured:
            p.review(self.study)
            measured.assert_called_once()
        rows, generated = measured.call_args.args
        for key in ("terminal", "held_frames", "limits_frames", "rate_used_lane_frames"):
            changed = deepcopy(rows)
            changed[0][p.recovery_metrics.FIELDS.index(key)] = "0"
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, "metrics mismatch"):
                p.check_outcomes(changed, generated)

    def test_changed_scenario_or_tool(self):
        raw = p.read_local(self.study / p.recovery_metrics.REPORT, p.REPORT_LIMIT)
        vectors, pair, _ = p.selection(raw, p.recovery_cases.select(full=True))
        v = pair[0]
        runs = self.study / "runs"
        p.check_runs(runs, {item.name: item.source for item in vectors})
        source, case, receipt = p.host.metadata(runs / v.name, v.name)
        tools = p.safety.tool_hashes()
        motion = deepcopy(receipt)
        motion["motion_reference"]["peaks"]["single"]["thrust_N"]["max_abs"] = 1.
        for metadata, reason in (((source+b" ", case, receipt), "scenario or tool hashes"),
                                 ((source, case, dict(receipt, tools_sha256={})), "scenario or tool hashes"),
                                 ((source, case, motion), "motion peak outside tolerance")):
            with patch.object(p.host, "metadata", return_value=metadata), \
                    self.assertRaisesRegex(ValueError, reason):
                p.audit(runs, v, tools)


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--study":
        Evidence.study = Path(sys.argv[2])
        del sys.argv[1:]
    unittest.main()
