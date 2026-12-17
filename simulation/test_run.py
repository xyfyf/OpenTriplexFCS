# SPDX-License-Identifier: GPL-3.0-or-later
"""Exercise malformed scenario input and tampered receiver evidence."""

import csv
import io
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import run


def scenario_record():
    return {"schema": run.SCHEMA, "id": "unit", "frames": 1, "events": [],
            "expect": {"commits": 1, "stage": "OK", "flight": "OK", "checkpoints": []}}


def frame_record():
    values = dict.fromkeys(run.TRACE_FIELDS, 0)
    values.update(committed=1, commit_count=1, stage="OK", flight="OK", phase="hover",
                  proposals=7, permit_a=7, permit_b=7, ready=1023, accepted=60, vote=7, selected=0)
    for node in range(run.ENDPOINTS):
        values[f"seen{node}"] = values[f"votes{node}"] = 7
    return values


def encode(*records):
    buffer = io.StringIO(newline="")
    writer = csv.DictWriter(buffer, run.TRACE_FIELDS)
    writer.writeheader()
    writer.writerows(records)
    return buffer.getvalue().encode("ascii")


class ManifestTest(unittest.TestCase):
    def load(self, value):
        with tempfile.TemporaryDirectory() as tmp:
            case = Path(tmp) / "scenario.json"
            case.write_text(value if isinstance(value, str) else json.dumps(value), encoding="utf-8")
            return run.load_scenario(case)

    def test_catalog(self):
        cases = [run.load_scenario(p) for p in (run.HERE / "scenarios").glob("*.json")]
        names = {case.name for case in cases}
        self.assertIn("nominal", names)
        self.assertEqual(len(cases), len(names))

    def test_duplicate_json_key(self):
        with self.assertRaisesRegex(ValueError, "duplicate JSON key"):
            self.load('{"id":"first","id":"second"}')

    def test_strict_integer_and_event_limits(self):
        for value in (True, "1", 0, 27601):
            with self.subTest(frames=value), self.assertRaisesRegex(ValueError, "frames"):
                self.load(scenario_record() | {"frames": value})
        event = {"kind": "receiver-cut", "start": 0, "end": 1, "lanes": 1, "path": "a", "receiver": 9}
        self.assertEqual(self.load(scenario_record() | {"events": [event]}).events[0].receiver, 9)
        for change in ({"receiver": 10}, {"path": []}, {"start": 1}, {"end": 2}, {"lanes": 8}):
            with self.subTest(event=change), self.assertRaises(ValueError):
                self.load(scenario_record() | {"events": [event | change]})

    def test_scope_and_expectation(self):
        for value in ("../other", "COM1", "com1"):
            with self.subTest(id=value), self.assertRaisesRegex(ValueError, "scenario id"):
                self.load(scenario_record() | {"id": value})
        value = scenario_record()
        value["expect"]["commits"] = 0
        with self.assertRaisesRegex(ValueError, "inconsistent expected"):
            self.load(value)


class TraceTest(unittest.TestCase):
    def case(self, *events):
        expected = scenario_record()["expect"]
        return run.Scenario("unit", 1, events, expected, b"{}")

    def test_accept_complete_frame(self):
        result = run.audit(encode(frame_record()), 0, self.case())
        self.assertEqual(result, {"attempted": 1, "commits": 1, "stage": "OK", "flight": "OK"})

    def test_transport_audit_rejects_changed_evidence(self):
        for change, message in (
                ({"seen9": 6}, "receiver 9 source mask"),
                ({"votes9": 4}, "invalid ballot"),
                ({"accepted": 59}, "packet accounting"),
                ({"votes9": 5}, "invalid endpoint status"),
                ({"frame": 1}, "contiguous frame")):
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, message):
                run.audit(encode(frame_record() | change), 0, self.case())

    def test_event_arithmetic_is_enforced(self):
        outage = run.Event("path-drop", 0, 1, 7, 0)
        case = self.case(outage)
        with self.assertRaisesRegex(ValueError, "packet accounting"):
            run.audit(encode(frame_record()), 0, case)
        proper = frame_record() | {"accepted": 30, "lost": 30}
        self.assertEqual(run.audit(encode(proper), 0, case)["commits"], 1)

    def test_exit_code_and_extra_frames(self):
        with self.assertRaisesRegex(ValueError, "process status disagrees"):
            run.audit(encode(frame_record()), 3, self.case())
        with self.assertRaisesRegex(ValueError, "extra frame"):
            run.audit(encode(frame_record(), frame_record()), 0, self.case())

    def test_failure_retains_original_trace(self):
        corrupt = encode(frame_record() | {"seen9": 6})
        proc = subprocess.CompletedProcess([], 0, corrupt, b"original stderr")
        with tempfile.TemporaryDirectory() as tmp, patch("run.subprocess.run", return_value=proc):
            folder = Path(tmp)
            receipt = run.run_scenario("engine", "hash", folder, self.case())
            self.assertFalse(receipt["passed"])
            self.assertIn("receiver 9 source mask", receipt["error"])
            self.assertEqual((folder / "unit" / "trace.csv").read_bytes(), corrupt)
            self.assertEqual((folder / "unit" / "stderr.txt").read_bytes(), b"original stderr")
            self.assertEqual(json.loads((folder / "unit" / "receipt.json").read_bytes()), receipt)


if __name__ == "__main__":
    unittest.main()
