# SPDX-License-Identifier: GPL-3.0-or-later
"""Clock, signal-quality, ambiguity, input isolation and record rejection tests."""
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import evidence, run
    from .monitor import Proposal, Sample, Shadow
else:
    import evidence
    import run
    from monitor import Proposal, Sample, Shadow


def goal(k, value=4000., generation=1):
    return Proposal(k, generation, (value,)*6)


def sample(stamp, first):
    return Sample(stamp, (int(2*first), 8000, 8000, 8000, 8000, 8000))


def fall(count):
    return tuple(sample(i+1, max(0, 4000-400*i)) for i in range(count))


class Timing(unittest.TestCase):
    def test_sample_and_command_boundaries(self):
        stream = fall(12)
        for mode, shift in (("fresh", 0), ("lag3", 3), ("lag5", 5)):
            local = [goal(k) for k in range(len(stream))]
            received = [run.delivery(stream, mode, k) for k in range(1, len(stream))]
            masks = run.diagnose(local, received, True)
            self.assertEqual(masks.index(1)+1, 4+shift)
            self.assertEqual(masks[:shift+1], [None]*(shift+1))
            self.assertEqual(masks[shift+1:shift+3], [0, 0])

    def test_recent_proposal_can_be_unrelated(self):
        # A healthy station follows a lower request. A newer, higher request
        # arrives in the lane history before the delayed fall is observed.
        stream = fall(9)
        local = [goal(k, 0 if k < 4 else 4000) for k in range(9)]
        received = [run.delivery(stream, "lag3", k) for k in range(1, len(stream))]
        self.assertEqual(run.diagnose(local, received, False)[6], 1)
        self.assertEqual(run.diagnose(local, received, True)[6], 0)
        forged = [run.delivery(stream, "misstamped3", k) for k in range(1, len(stream))]
        self.assertEqual(run.diagnose(local, forged, True)[6], 1)

    def test_long_low_screen_and_strict_thresholds(self):
        local = [goal(k) for k in range(21)]
        flat = [sample(k, 999.5) for k in range(1, 21)]
        masks = run.diagnose(local, flat, True)
        self.assertEqual(masks[:18], [None]+[0]*17)
        self.assertEqual(masks[18], 1)
        for value, request in ((1000, 4000), (0, 300)):
            masks = run.diagnose([goal(k, request) for k in range(21)],
                                 [sample(k, value) for k in range(1, 21)], True)
            self.assertNotIn(1, masks)

    def test_prevent_evidence_across_invalid_samples(self):
        base = fall(10)
        for bad in (None, replace(base[3], valid=False), replace(base[3], trusted_time=False),
                    replace(base[3], stamp=2), replace(base[3], stamp=5),
                    replace(base[3], counts=(True,)*6), replace(base[3], counts=(14001,)*6)):
            samples = list(base)
            samples[3] = bad
            masks = run.diagnose([goal(k) for k in range(10)], samples, True)
            self.assertIsNone(masks[3])
            self.assertEqual(masks.index(1), 7)

    def test_no_comparison_across_restart_or_missing_offer(self):
        for gap in (True, False):
            local = [goal(k, generation=1 if k < 3 else 2) for k in range(10)]
            if gap:
                local[3] = None
            masks = run.diagnose(local, fall(10), True)
            self.assertIsNone(masks[3])
            self.assertEqual(masks.index(1), 7 if gap else 6)

    def test_bad_clock_and_invalid_proposal(self):
        for k, offer in ((0, goal(0)), (1, goal(1)), (1, goal(0, 7000.01)),
                         (1, goal(0, float("nan"))), (1, goal(0, generation=0))):
            with self.assertRaises(ValueError):
                Shadow(True).tick(k, offer, sample(1, 4000))
        with self.assertRaises(ValueError):
            run.delivery(fall(10), "unknown", 1)

    def test_untrusted_and_stale_are_not_negative_diagnoses(self):
        stream = fall(40)
        delayed = [run.delivery(stream, "expired6", k) for k in range(1, len(stream))]
        masks = run.diagnose([goal(k) for k in range(40)], delayed, True)
        self.assertEqual(masks, [None]*39)
        score = run.score([masks]*3, [dict(start=1, end=40, stations=1)])
        self.assertEqual(score["comparisons"], 0)
        self.assertEqual(score["missed"], [[0, 0], [1, 0], [2, 0]])

    def test_injection_cannot_peek_at_future_readback(self):
        stream = tuple(sample(i, 4000) for i in range(1, 1010))
        for k in range(997, 1009):
            for mode in run.COMMON+run.STRESS+("false_decay",):
                self.assertEqual(run.delivery(stream, mode, k), run.delivery(stream[:k], mode, k))


class Isolation(unittest.TestCase):
    def test_same_local_data_with_different_truth_and_votes(self):
        # An unseen lower command or a real loss can create identical evidence.
        local = tuple(goal(k) for k in range(12))
        records = evidence.Trace((local,)*3, fall(12), ((0,)*6,)*12, ((4000.,)*6,)*12, ())
        alternative = replace(records, winners=((None,)*6,)*12, applied=((0.,)*6,)*12,
                              losses=(dict(start=1, end=12, stations=1),))
        a = run.analyze("station-split", records)
        b = run.analyze("station-split", alternative)
        self.assertEqual(a["adoption"]["different_thrust"], 0)
        self.assertEqual(b["adoption"]["different_thrust"], 12*3*6)
        for mode in run.COMMON:
            for name in ("recent", "aligned"):
                self.assertEqual(a["trials"][mode][name]["false"], b["trials"][mode][name]["hits"])
                self.assertEqual(len(b["trials"][mode][name]["hits"]), 3)

    def test_final_boundary_does_not_reach_observer(self):
        local = (tuple(goal(k) for k in range(4)),)*3
        row = evidence.Trace(local, fall(4), ((0,)*6,)*4, ((4000.,)*6,)*4, ())
        trial = run.analyze("station-split", row)["trials"]["fresh"]["aligned"]
        self.assertEqual(trial["false"], [])
        self.assertEqual(trial["comparisons"], 6)

    def test_feedback_quantization_and_missing_proposals(self):
        row = dict(frame=0, wire=[""]*3, plant=[1]+[0]*18+[0., .249, .25, .75, 6999.75, 7000.],
                   end=[[0]*15]*10, command=[0.]*16)
        local, observations = ([], [], []), []
        evidence.extract(row, local, observations, [], [])
        self.assertEqual(observations, [Sample(1, (0, 0, 1, 2, 14000, 14000))])
        self.assertEqual(local, ([None], [None], [None]))


class Records(unittest.TestCase):
    def test_unknown_ids_and_paths(self):
        with self.assertRaises(ValueError):
            evidence.read_case(Path("."), "../any", {})
        with self.assertRaises(ValueError):
            evidence.records.validate_run(Path("."), ("../bad",))
        with self.assertRaises(ValueError):
            json.loads('{"x":0,"x":1}', object_pairs_hook=evidence.unique)

    def test_reject_missing_or_stale_evidence_before_trace(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            name = "station-split"
            case = root / name
            case.mkdir()
            source = (evidence.DISTRIBUTED / "cases" / (name+".json")).read_bytes()
            (case / "scenario.json").write_bytes(source)
            for file in ("trace.jsonl", "summary.csv"):
                (case / file).write_bytes(b"invalid")
            with self.assertRaises(OSError):
                evidence.read_case(root, name, {})
            receipt = dict(engine_sha256="0"*64, schema="opentriplex-distributed-receipt-1",
                           layer="host-process-sil", passed=True, id=name, tools_sha256={},
                           scenario_sha256=hashlib.sha256(source).hexdigest(), summary_sha256="0"*64)
            with patch.object(evidence, "audit", side_effect=AssertionError):
                for change in (dict(passed=1), dict(schema="future"), dict(tools_sha256={"run.py": "x"}),
                               dict(engine_sha256="../engine"), dict(scenario_sha256=""), {}):
                    (case / "receipt.json").write_bytes(json.dumps(dict(receipt, **change)).encode())
                    with self.assertRaises(ValueError):
                        evidence.read_case(root, name, {})

    def test_changed_directory_or_mixed_engines(self):
        with patch.object(evidence.records, "validate_run", side_effect=[0, 1]), \
                patch.object(evidence, "read_case", return_value=("a", object())):
            with self.assertRaisesRegex(ValueError, "changed"):
                list(evidence.verified(Path(".")))
        with patch.object(evidence.records, "validate_run", return_value=0), \
                patch.object(evidence, "read_case", side_effect=[("a", None), ("b", None)]):
            with self.assertRaisesRegex(ValueError, "mixed"):
                list(evidence.verified(Path(".")))


if __name__ == "__main__":
    unittest.main()
