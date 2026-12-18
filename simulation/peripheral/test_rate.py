# SPDX-License-Identifier: GPL-3.0-or-later
"""Standard-library checks for rate stimuli, reports, audit scope and host use."""

from collections import Counter
from dataclasses import replace
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from r5f_trace import RECEIPT, audited, file_hash, tool_hashes
from rate import FUNCTION, Lane, ReplayError, TraceError
from rate_cases import INPUT, OUTPUT, RateCheck, Reply, Sample, active, boundaries, cases
from rate_trace import REQUIRED, compare, observation, supported


EMPTY = Reply(*(0,)*6, *(0.,)*6)
READY = Reply(*active(3), 0., 0., 0., 0., 0., .9)


def reference(state):
    p = state.prediction
    history = (p.velocity, p.position, p.correction, p.initial_jump) if p else (0.,)*4
    return Reply(int(state.frame is not None), state.clean, state.age, int(state.ready),
                 int(state.refusal), int(state.recovered), state.integrated, state.output, *history)


class RateTests(unittest.TestCase):
    def test_mailboxes(self):
        self.assertEqual((INPUT.size, OUTPUT.size), (48, 72))
        data = Sample(0, primary=1.).pack()
        self.assertEqual(data[:16].hex(), "00000000000000010000000100000001")
        self.assertEqual(data[16:24].hex(), "3ff0000000000000")
        self.assertEqual(Sample(300).pack()[:4].hex(), "0000012c")
        for change in (dict(tick=True), dict(tick=27600), dict(tick=-1), dict(valid=0),
                       dict(trusted=1.), dict(accel=math.nan), dict(down=math.inf),
                       dict(primary=False), dict(doppler="0")):
            with self.assertRaises(ReplayError):
                replace(Sample(0), **change).pack()
        self.assertEqual(Reply.unpack(bytes(72)), EMPTY)
        for index in range(12):
            values = [0]*12
            values[index] = 1601 if index < 6 else math.inf
            with self.assertRaises(ReplayError):
                Reply.unpack(OUTPUT.pack(*values))
        with self.assertRaises(ReplayError):
            Reply.unpack(bytes(71))

    def test_reference_and_edges(self):
        total = 0
        names = set()
        for name, samples, expected in cases():
            self.assertNotIn(name, names)
            names.add(name)
            self.assertEqual(samples[0].tick, 0)
            state = RateCheck()
            rows = []
            for sample in samples:
                self.assertEqual(len(sample.pack()), INPUT.size)
                state = sample.advance(state)
                rows.append(reference(state))
                self.assertEqual(rows[-1].compare(state), 0.)
            boundaries(name, rows, expected)
            total += len(rows)
            index = next(iter(expected))
            rows[index] = replace(rows[index], anchored=1-rows[index].anchored)
            with self.assertRaises(ReplayError):
                boundaries(name, rows, expected)
        self.assertEqual((len(names), total), (35, 4214))

    def test_corrupted_report(self):
        state = RateCheck()
        for k in range(43):
            speed = .9 if k >= 40 else 0.
            state = Sample(k, trusted=k < 40, primary=speed, doppler=speed).advance(state)
        self.assertEqual(READY.compare(state), 0.)
        for field in vars(READY):
            with self.assertRaises(ReplayError):
                replace(READY, **{field: getattr(READY, field)+1}).compare(state)
        for field in list(vars(EMPTY))[6:]:
            with self.assertRaises(ReplayError):
                replace(EMPTY, **{field: 1e-15}).compare(RateCheck())

    def test_function_entry_and_initialization(self):
        lane = object.__new__(Lane)
        lane.error = 0.
        lane.state = RateCheck()
        lane.calls = Counter()
        with self.assertRaisesRegex(ReplayError, "initialization"):
            lane.step(Sample(1))
        with patch.object(lane, "call", return_value=bytes(OUTPUT.size)):
            for n in (0, 2):
                lane.counts = Counter({FUNCTION: n})
                with self.assertRaisesRegex(ReplayError, "call count"):
                    lane.step(Sample(0, valid=False))
            lane.counts = Counter({FUNCTION: 1})
            self.assertEqual(lane.step(Sample(0, valid=False)), EMPTY)


def scenario():
    return dict(schema="opentriplex-distributed-1", id="sample", frames=1,
                events=[], descent="endpoint", gap_policy="strict", coast_ms=500,
                expect=dict(status="HORIZON", attempts=1, checkpoints=[dict(frame=0, check=dict(sent=7))]),
                **{flag: True for flag in REQUIRED})


class RateTraceTests(unittest.TestCase):
    def test_scope(self):
        case = scenario()
        supported(case, "sample")
        for extra in (dict(id="mismatch"), dict(gap_policy="one-frame"), dict(descent="direct"),
                      dict(coast_ms=100), dict(latch_us=3400), dict(evidence_policy="compensated"),
                      dict(compensated=True), *({n: False} for n in REQUIRED),
                      *(dict(events=[dict(kind=n)]) for n in ("station-cap", "delay", "lane-pause",
                                                             "lane-drift", "path-drop"))):
            with self.assertRaises(TraceError):
                supported({**case, **extra}, "sample")

    def test_inputs_do_not_use_rate_output_or_packet(self):
        previous = [0.]*9
        previous[5], previous[8] = -.123, .02
        row = dict(status=[0], height_source=[2], inertial=[[9, 1.]], nav_down=[[0., .02]])
        events = [dict(kind=kind, start=40, mmps=900) for kind in ("primary-drift", "doppler-bias")]
        x = observation(45, 0, row, previous, events, 1, 45)
        self.assertEqual(x, Sample(45, True, False, .92, .92, -.124, 1.))
        row.update(rate_backup=[None], wire=[None])
        self.assertEqual(observation(45, 0, row, previous, events, 1, 45), x)
        self.assertFalse(observation(45, 0, row, previous, events, 2, 0).valid)
        self.assertFalse(observation(45, 0, row, previous, [dict(kind="tracker-drop")], 1, 45).valid)
        row.update(height_source=[0], inertial=[[8, 0.]])
        self.assertTrue(observation(45, 0, row, previous, events, 1, 45).trusted)
        row.update(status=[1], inertial=[[0, 0.]])
        self.assertFalse(observation(45, 0, row, previous, events, 1, 45).valid)
        row["status"] = [5]
        with self.assertRaises(TraceError):
            observation(45, 0, row, previous, events, 1, 45)

    def test_publication_separate_from_readiness(self):
        for status, source, loss, used in ((0, 2, 1, 1), (0, 2, 0, 0), (0, 1, 1, 0),
                                          (0, 0, 1, 0), (2, 2, 1, 0), (3, 2, 1, 0)):
            vector = [1, 40, 3, 1, used, 0, 0, 0., 0.]
            row = dict(rate_backup=[vector], status=[status], height_source=[source], inertial=[[8, 0.]],
                       nav_down=[[0., 0.]], descent=[None if status else [0, 0, loss]])
            self.assertTrue(observation(42, 0, row, None, [], 1, 42).valid)
            self.assertEqual(compare(0, row, READY), (used, 0.))
            vector[4] ^= 1
            with self.assertRaisesRegex(TraceError, "use mismatch"):
                compare(0, row, READY)

    def test_host_tampering(self):
        valid = [1, 40, 3, 1, 1, 0, 0, 0., 0.]
        for i in range(len(valid)):
            for wrong in (valid[i]+1, False, math.nan):
                vector = valid.copy()
                vector[i] = wrong
                row = dict(rate_backup=[vector], status=[0], height_source=[2], descent=[[0, 0, 1]])
                with self.assertRaises(TraceError):
                    compare(0, row, READY)
        with self.assertRaises(TraceError):
            compare(0, dict(rate_backup=[[0]*7+[0., 1e-15]]), EMPTY)

    def test_audit_required_before_replay(self):
        # This disposable metadata fixture deliberately contains no valid frame.
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "sample"
            folder.mkdir()
            (folder / "scenario.json").write_text(json.dumps(scenario()), encoding="ascii")
            (folder / "trace.jsonl").write_bytes(b"{}\n")
            (folder / "summary.csv").write_bytes(b"frame\n0\n")
            hashes = {name+"_sha256": file_hash(folder / (name+suffix)) for name, suffix in
                      (("scenario", ".json"), ("trace", ".jsonl"), ("summary", ".csv"))}
            receipt = dict(schema=RECEIPT, layer="host-process-sil", id="sample", passed=True,
                           engine_sha256="0"*64, tools_sha256=tool_hashes(), observed={}, **hashes)
            report = folder / "receipt.json"
            report.write_text(json.dumps(receipt), encoding="ascii")
            with self.assertRaises(ValueError):
                audited(folder, supported)
            receipt["tools_sha256"].pop("rate_check.py")
            report.write_text(json.dumps(receipt), encoding="ascii")
            with self.assertRaisesRegex(TraceError, "tool digest"):
                audited(folder, supported)


if __name__ == "__main__":
    unittest.main()
