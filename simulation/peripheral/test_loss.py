# SPDX-License-Identifier: GPL-3.0-or-later
"""Exercise the loss vectors, reference checks and trace rejection with the standard library."""

from collections import Counter
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from loss import ROOT, ReplayError, TraceError, check_calls, outside
from loss_cases import (INPUT, OUTPUT, NO_TRIAL, PUBLISHED, REJECTED, Reply, Sample, Witness,
                        boundaries, cases, decline)
from loss_trace import (RECEIPT, compare, file_hash, observation, source, supported,
                        tool_hashes)


EMPTY = Reply((0,) * 9, 0, 0, 0, (0,) * 5, (0.,) * 8)


class LossTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.vectors = {name: (inputs, expected) for name, inputs, expected in cases()}

    def test_mailbox(self):
        self.assertEqual((INPUT.size, OUTPUT.size), (264, 216))
        x = Sample(boot=3, mode="sustained", confirm=6, accel=1.)
        self.assertEqual(x.pack()[12:16].hex(), "00000003")
        self.assertEqual(x.pack()[32:40].hex(), "3ff0000000000000")
        self.assertEqual(replace(x, mode="compensated").pack()[12:16].hex(), "00000004")
        for change in (dict(boot=2), dict(mode="bad"), dict(confirm=3), dict(outcome=3),
                       dict(valid=4), dict(thrust=(1.,)), dict(rate=math.nan), dict(paired=2),
                       dict(boot=True), dict(outcome=1.0), dict(mode="compensated", confirm=3),
                       dict(sent=(1.,)*5), dict(sent=(True,)*6), dict(sent=(7001.,)*6)):
            with self.assertRaises(ReplayError):
                replace(x, **change).pack()
        with self.assertRaises(ReplayError):
            Reply.unpack(OUTPUT.pack(*([0] * 31), math.inf))
        with self.assertRaises(ReplayError):
            Reply.unpack(bytes(128))
        self.assertEqual(Reply.unpack(bytes(216)), EMPTY)

    def test_vectors(self):
        self.assertEqual(len(self.vectors), 76)
        self.assertEqual(sum(len(x) for x, _ in self.vectors.values()), 968)
        for inputs, _ in self.vectors.values():
            self.assertIn(inputs[0].boot, (1, 3))
            for row in inputs:
                self.assertEqual(len(row.pack()), INPUT.size)
        for j in (0, 3):
            for name, k in (("windowed", 7), ("integrated", 26), ("sustained", 26),
                            ("interrupt-before-commit", 9)):
                self.assertEqual(self.vectors[f"{name}-{j}"][1], [(k, 1 << j)])
            for label in ("opposite", "tail"):
                ordinary, yes = self.vectors[f"integrated-{label}-{j}"]
                guarded, no = self.vectors[f"sustained-{label}-{j}"]
                self.assertEqual([replace(x, mode="sustained") for x in ordinary], guarded)
                self.assertEqual((yes, no), ([(26, 1 << j)], []))

    def test_calls(self):
        for outcome in (PUBLISHED, REJECTED, NO_TRIAL):
            calls = Counter(d13_coast=1)
            if outcome != NO_TRIAL:
                calls["d13_observe_loss"] = 1
            calls["d13_published" if outcome == PUBLISHED else "d13_interrupted"] = 1
            check_calls(calls, True, outcome)
            for name in calls:
                with self.assertRaises(ReplayError):
                    check_calls(calls - Counter({name: 1}), True, outcome)

    def test_reference_latch_and_reset(self):
        witness = Witness()
        reference = 2.5574002429899347
        anchors = (4000.,) * 8
        for k in range(5):
            x = decline(k)
            n = max(0, k-1)
            rate = -.00075 * n * n
            e = (int(n > 0), n, int(n == 3), 1, x.accel, 0., rate, rate, reference if n == 3 else 0.)
            row = replace(EMPTY, evidence=e, samples=min(k + 1, 2),
                          anchors=anchors if k else (4000.,)*6 + (0., 0.))
            witness.verify(x, row)
        latched = replace(EMPTY, evidence=(0, 0, 1, 0, 0., 0., 0., 0., reference), anchors=anchors)
        witness.verify(Sample(outcome=REJECTED), latched)
        with self.assertRaises(ReplayError):
            witness.verify(Sample(outcome=NO_TRIAL), EMPTY)
        witness.verify(Sample(boot=1, outcome=NO_TRIAL), EMPTY)

    def test_reference_rejects_false_diagnosis_and_anchor(self):
        x = decline(0)
        row = replace(EMPTY, evidence=(0, 0, 0, 1, x.accel, 0., 0., 0., 0.),
                      samples=1, anchors=(4000.,)*6 + (0., 0.))
        Witness().verify(x, row)
        for i in range(9):
            fields = list(row.evidence)
            fields[i] += 1
            with self.assertRaises((ReplayError, ValueError)):
                Witness().verify(x, replace(row, evidence=tuple(fields)))
        with self.assertRaises(ReplayError):
            Witness().verify(x, replace(row, anchors=EMPTY.anchors))

    def test_all_published_stations_and_ring_totals(self):
        x = Sample(boot=1, mode="compensated", confirm=6, sent=(3100., 3200., 3300., 3400., 3500., 3600.),
                   accel=9.80665-24000./2400.)
        e = (0, 0, 0, 1, x.accel, 0., 0., 0., 0.)
        r = replace(EMPTY, evidence=e, samples=1, count=1, cursor=1,
                    anchors=(*x.sent, 0., 0.), totals=(20100.,)+(0.,)*6)
        w = Witness()
        w.verify(x, r)
        for field in ("anchors", "totals"):
            for i in range(len(getattr(r, field))):
                data = list(getattr(r, field))
                data[i] += .5
                with self.assertRaises(ReplayError):
                    Witness().verify(x, replace(r, **{field: tuple(data)}))
        # Rejecting a changed six-station proposal clears only the window.
        gap = replace(x, boot=0, outcome=REJECTED, sent=(7000.,)*6)
        w.verify(gap, replace(EMPTY, anchors=r.anchors))
        w.verify(replace(gap, boot=1), EMPTY)

    def test_mean_minimum_and_common_decay(self):
        for j in (0, 3):
            yes = [(7, 1 << j)]
            for k in (0, 1):
                high, expected = self.vectors[f"mean-{j}-{k}"]
                low, missing = self.vectors[f"mean-small-{j}-{k}"]
                self.assertEqual((expected, missing), (yes, []))
                self.assertEqual([i for i in range(8) if high[i] != low[i]], [k])
                self.assertEqual((high[k].sent[2], low[k].sent[2]), (5800., 4900.))
            for k in (6, 7):
                self.assertEqual(self.vectors[f"minimum-{j}-{k}"][1], yes)
                self.assertEqual(self.vectors[f"self-{j}-{k}"][1], [])
                for i in (k-2, k-1, k):
                    self.assertEqual(self.vectors[f"single-{j}-{k}-{i}"][1], [])
            plain, detected = self.vectors[f"decay-sustained-{j}"]
            guarded, declined = self.vectors[f"decay-compensated-{j}"]
            self.assertEqual([replace(x, mode="compensated") for x in plain], guarded)
            self.assertEqual((detected, declined), (yes, []))

    def test_coast_boundary(self):
        rows = [replace(EMPTY, coast=(1, k, 0, -5 + k/200 + (k/200)**2, 1 + k/100))
                for k in range(101)]
        tail = [(0, 0), (1, 0), (0, 0), (1, 0), (0, 0), (0, 0), (1, 0), (1, 1), (0, 0)]
        rows += [replace(EMPTY, coast=(*pair, 0, 0., 0.)) for pair in tail]
        boundaries("coast-expiry", rows)
        for k in (100, 101):
            changed = rows.copy()
            changed[k] = rows[101 if k == 100 else 100]
            with self.assertRaises(ReplayError):
                boundaries("coast-expiry", changed)


class LossTraceTests(unittest.TestCase):
    def test_unsupported_scope(self):
        case = dict(id="local-test", gap_policy="strict", descent="endpoint", events=[])
        supported(case, "local-test")
        guarded = dict(case, evidence_policy="compensated", confirm_frames=6,
                       inertial_guard=True, events=[dict(kind="station-cap")])
        supported(guarded, "local-test")
        for extra in (dict(confirm_frames=3), dict(inertial_guard=False), dict(rate_backup=True),
                      dict(latch_us=3500), dict(events=[dict(kind="lane-pause")])):
            with self.assertRaises(TraceError):
                supported({**guarded, **extra}, "local-test")
        for extra in (dict(id="other"), dict(gap_policy="one-frame"), dict(descent="isolate"),
                      dict(rate_backup=True), dict(evidence_policy="unknown"), dict(latch_us=3499),
                      dict(compensated=True), dict(evidence_policy="compensated"),
                      dict(events=[dict(kind="station-cap")]), dict(events=[dict(kind="delay")])):
            with self.assertRaises(TraceError):
                supported({**case, **extra}, "local-test")

    def test_compensation_uses_six_local_requests_and_prior_encoders(self):
        # A packet already checked by the distributed verifier. No host
        # diagnosis, receiver request or same-frame plant is provided.
        packet = [0.]*31
        packet[6] = 1.
        packet[15:21] = [1025.+j*101.25 for j in range(6)]
        row = dict(status=[0], inertial=[[8, -.25]], wire=["local"], height_source=[0])
        previous = [0.]*39
        previous[19:25] = [2000.3+j for j in range(6)]
        settings = dict(inertial_guard=True, confirm_frames=6, evidence_policy="compensated")
        counts = Counter()
        with patch("loss_trace.decode", return_value=packet) as decoder:
            def read():
                return observation(5, 0, row, settings, previous, [], 1, 5, counts)
            x = read()
            decoder.assert_called_once_with("local", 0, 1, 5)
            self.assertEqual(x.sent, tuple(packet[15:21]))
            self.assertEqual(x.thrust, tuple(2000.5+j for j in range(6)))
            row.update(plant=[1.]*39, command=[7000.]*16, descent=[None])
            settings.update(events=[dict(kind="station-cap", thrust_n=2222, stations=1)])
            self.assertEqual(x, read())
            row["inertial"] = [[0, 0.]]
            self.assertFalse(read().inertial)
            self.assertNotIn("evidence", counts)

    def test_missing_trial_and_resume(self):
        row = dict(status=[1], inertial=[[0, 0.]], height_source=[2], nav_down=[[0., 0.]])
        counts = Counter()
        sample = observation(4, 0, row, dict(coast_ms=500), None, [], 1, 4, counts)
        self.assertEqual((sample.outcome, sample.boot, counts["sensor"]), (NO_TRIAL, 0, 1))
        row.update(status=[2], inertial=[[8, 1.]])
        after = observation(5, 0, row, dict(coast_ms=500), None, [], 2, 0, counts)
        self.assertEqual((after.outcome, after.boot, after.fresh, counts["control"]),
                         (NO_TRIAL, 3, False, 1))
        row.update(status=[5])
        with self.assertRaises(TraceError):
            observation(6, 0, row, {}, None, [], 2, 1, counts)

    def test_trace_comparison(self):
        self.assertEqual(compare(EMPTY, EMPTY.evidence, EMPTY.coast), 0.)
        for bad in (replace(EMPTY, evidence=(1, *EMPTY.evidence[1:])),
                    replace(EMPTY, evidence=(*EMPTY.evidence[:8], 1e-15)),
                    replace(EMPTY, coast=(1, 0, 0, 0., 0.))):
            with self.assertRaises(TraceError):
                compare(bad, EMPTY.evidence, EMPTY.coast)
        with self.assertRaises(TraceError):
            compare(replace(EMPTY, count=1), None, EMPTY.coast)

    def test_input_integrity_and_path_separation(self):
        # Minimal metadata-only fixture. No engine or genuine run is modified.
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "sample"
            root.mkdir()
            self.assertFalse(outside(ROOT / "bad", root))
            self.assertFalse(outside(root / "bad", root))
            self.assertTrue(outside(root.parent / "output", root))
            scenario = root / "scenario.json"
            profile = dict(schema="opentriplex-distributed-1", id="sample", descent="endpoint",
                           events=[], frames=1, expect=dict(status="HORIZON", attempts=1,
                           checkpoints=[dict(frame=0, check=dict(sent=7))]))
            scenario.write_text(json.dumps(profile), encoding="ascii")
            trace, summary = root / "trace.jsonl", root / "summary.csv"
            trace.write_bytes(b"{}\n")
            summary.write_bytes(b"frame\n0\n")
            report = dict(schema=RECEIPT, id="sample", layer="host-process-sil", passed=True,
                          scenario_sha256=file_hash(scenario), trace_sha256=file_hash(trace),
                          summary_sha256=file_hash(summary), tools_sha256=tool_hashes(),
                          engine_sha256=hashlib.sha256(b"metadata-only test").hexdigest())
            receipt = root / "receipt.json"
            receipt.write_text(json.dumps(report), encoding="ascii")
            self.assertEqual(source(root)[1]["id"], "sample")
            for path in (trace, summary, scenario):
                initial = path.read_bytes()
                path.write_bytes(initial + b" ")
                with self.assertRaisesRegex(TraceError, "input digest"):
                    source(root)
                path.write_bytes(initial)
            report["tools_sha256"].pop("audit.py")
            receipt.write_text(json.dumps(report), encoding="ascii")
            with self.assertRaisesRegex(TraceError, "tool digest"):
                source(root)


if __name__ == "__main__":
    unittest.main()
