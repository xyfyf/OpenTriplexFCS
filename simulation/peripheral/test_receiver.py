# SPDX-License-Identifier: GPL-3.0-or-later
"""Check OT12 stimuli, independent expectations and failure detection without Unicorn."""

import base64
from collections import Counter
from io import BytesIO
import json
from pathlib import Path
import struct
import tempfile
import unittest

from receiver import ReplayError, validate
from receiver_cases import COPY, REPORT, FIELDS, scenarios, seal
from receiver_trace import RECEIPT, SIM, TraceError, batch, file_hash, lines, source


def copies(frame):
    return list(COPY.iter_unpack(frame.batch))


def results(case, field):
    return [f.expected[FIELDS.index(field)] for f in case.frames]


class ReceiverTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cases = {c.name: c for c in scenarios()}

    def test_crc_and_big_endian_layout(self):
        self.assertEqual(seal(b"123456789")[-4:].hex(), "e3069283")
        self.assertEqual((COPY.size, REPORT.size), (284, 72))
        for k, frame in enumerate(self.cases["switch-0"].frames):
            batch = copies(frame)
            self.assertEqual([(lane, path) for lane, path, _, _ in batch],
                             [(i, p) for p in range(2) for i in range(3)])
            for lane, path, arrival, wire in batch:
                self.assertEqual(arrival, 5000 * k + 3300 + 100 * path)
                self.assertEqual(struct.unpack(">4s4BIII", wire[:20]),
                                 (b"OT12", 1, lane, path, 0, 1, k, 5000 * k + 3200))
                self.assertEqual(seal(wire[:-4]), wire)

    def test_switch_and_hold(self):
        limited, control = self.cases["switch-0"], self.cases["unlimited"]
        self.assertEqual([f.batch for f in limited.frames], [f.batch for f in control.frames])
        for i in range(3):
            a, b = [struct.unpack_from(">d", copies(f)[i][3], 140)[0] for f in limited.frames[:2]]
            self.assertEqual(b - a, 800.)
        self.assertEqual(results(control, "primary")[:2], [3900., 4760.])
        self.assertEqual(results(limited, "selected"), [0, 2, 0, 0, 3, 3, 0, 1, 0])
        self.assertEqual(results(limited, "holds")[3:7], [0, 1, 2, 0])
        for j in range(6):
            case = self.cases[f"switch-{j}"]
            thrust = [3900., 4700., 3900., 4700., 4700., 4700., 5500., 4700., 3900.]
            self.assertEqual(results(case, "primary"), [x + j * 10 for x in thrust])
            self.assertEqual(results(case, "secondary")[7], .01 * (j + 1))
        for j, angle in enumerate((-.3, -.1, .1, .3), 6):
            case = self.cases[f"switch-{j}"]
            self.assertEqual(results(case, "primary")[7], angle)
            self.assertEqual(results(case, "secondary"), [0.] * 9)

    def test_integrity(self):
        case = self.cases["integrity"]
        bad = [sum(seal(w[:-4]) != w for _, _, _, w in copies(f)) for f in case.frames]
        self.assertEqual(bad, [2, 0, 2, 0])
        self.assertEqual(results(case, "seen"), [7, 6, 5, 7])
        self.assertEqual(results(case, "rejected"), [3, 1, 2, 0])
        self.assertEqual(results(case, "votes"), [7, 6, 0, 0])
        self.assertEqual(results(case, "blocked"), [0, 1, 3, 3])

    def test_boot_and_rejoin(self):
        case = self.cases["restart"]
        self.assertEqual(results(case, "boot0")[:4], [1, 1, 2, 2])
        self.assertEqual(results(case, "stale")[3], 2)
        self.assertEqual(results(case, "eligible")[22:24], [6, 7])
        self.assertEqual([case.frames[-1].k, *case.frames[-1].expected[8:14]],
                         [0, 0, 0, 1, 1, 1, 4722.66])
        age = self.cases["age"]
        self.assertEqual(sorted(t - 3200 for _, _, t, _ in copies(age.frames[0])),
                         [-1, 100, 200, 201, 201, 201])
        self.assertEqual(results(age, "late")[0], 4)
        self.assertEqual(results(age, "eligible")[19:21], [3, 7])

    def test_gap_policies(self):
        for name, holds in (("strict", [1, 2, 3, 4]), ("one-frame", [1, 0, 0, 0]),
                            ("two-clean", [1, 2, 3, 0])):
            self.assertEqual(results(self.cases[name], "holds")[20:], holds)
        drain = self.cases["two-clean"].frames[21]
        self.assertEqual((len(copies(drain)), drain.reinspected), (8, 2))
        self.assertEqual(drain.expected[2:7], (0, 3, 2, 0, 2))

    def test_reject_changed_decision_or_missing_calls(self):
        frame = self.cases["two-clean"].frames[21]
        expected = frame.expected
        raw = REPORT.pack(*expected[:13], 22, *expected[13:])
        calls = Counter(d13_decide=1, n12_decide=1, m11_pick=1, n12_receive=10, n12_crc32c=10)
        self.assertEqual(validate(frame, raw, calls)["holds"], 2)
        for i in range(REPORT.size):
            changed = bytearray(raw)
            changed[i] ^= 1
            with self.assertRaises(ReplayError):
                validate(frame, changed, calls)
        for function in calls:
            with self.assertRaises(ReplayError):
                validate(frame, raw, calls - Counter({function: 1}))
        with self.assertRaises(ReplayError):
            validate(frame, raw, calls - Counter(n12_receive=2, n12_crc32c=2))

    def test_trace_copies_and_bounded_input(self):
        frame = self.cases["switch-0"].frames[2]
        pairs = [base64.b64encode(b"".join(w for j, _, _, w in copies(frame) if j == i))
                 for i in range(3)]
        self.assertEqual(batch(2, pairs), frame.batch)
        with self.assertRaises(TraceError):
            batch(2, [*pairs[:2], base64.b64encode(b"x" * 543)])
        for dirty in (b"", b"a" * 32769, b"one\ntwo\n"):
            with self.assertRaises(TraceError):
                list(lines(BytesIO(dirty), 1))

    def test_trace_scope_and_hashes(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "sample"
            root.mkdir()
            profile = dict(schema="opentriplex-distributed-1", id="sample", descent="endpoint",
                           events=[], frames=1, expect=dict(status="HORIZON", attempts=1,
                           checkpoints=[dict(frame=0, check=dict(sent=7))]))
            scenario = root / "scenario.json"
            scenario.write_text(json.dumps(profile), encoding="ascii")
            trace, summary = root / "trace.jsonl", root / "summary.csv"
            trace.write_bytes(b"{}\n")
            summary.write_bytes(b"frame\n0\n")
            hashes = {n: file_hash(SIM / "distributed" / n)
                      for n in ("audit.py", "ballot.py", "profile13.py", "descent_check.py", "rate_check.py")}
            hashes["simulation/records.py"] = file_hash(SIM / "records.py")
            report = dict(schema=RECEIPT, id="sample", layer="host-process-sil", passed=True,
                          scenario_sha256=file_hash(scenario), trace_sha256=file_hash(trace),
                          summary_sha256=file_hash(summary), engine_sha256="0" * 64, tools_sha256=hashes)
            (root / "receipt.json").write_text(json.dumps(report), encoding="ascii")
            self.assertEqual(source(root)[1]["id"], "sample")
            rate_hash = hashes.pop("rate_check.py")
            (root / "receipt.json").write_text(json.dumps(report), encoding="ascii")
            with self.assertRaisesRegex(TraceError, "verifier digest mismatch"):
                source(root)
            hashes["rate_check.py"] = rate_hash
            (root / "receipt.json").write_text(json.dumps(report), encoding="ascii")
            for path in (trace, summary, scenario):
                initial = path.read_bytes()
                path.write_bytes(initial + b" ")
                with self.assertRaisesRegex(TraceError, "digest mismatch"):
                    source(root)
                path.write_bytes(initial)
            for change in (dict(latch_us=3500), dict(gap_policy="one-frame"), dict(descent="local"),
                           dict(events=[dict(kind="restart", start=0, end=1, lanes=1),
                                        dict(kind="path-drop", start=0, end=1, lanes=2, path="a")])):
                scenario.write_text(json.dumps({**profile, **change}), encoding="ascii")
                with self.assertRaisesRegex(TraceError, "unsupported trace"):
                    source(root)


if __name__ == "__main__":
    unittest.main()
