# SPDX-License-Identifier: GPL-3.0-or-later
"""Negative controls for the scenario language, interprocess experiment and independent audit."""
import argparse
import base64
from copy import deepcopy
import io
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

from audit import altitude, audit
from ballot import crc32c, pick
from execute import simulate
from profile13 import SCHEMA, load
import run

HERE = Path(__file__).resolve().parent
BINARY = None


def example():
    return {"schema": SCHEMA, "id": "small", "frames": 48,
            "events": [{"kind": "down-bias", "lanes": 7, "start": 25, "end": 48, "mm": 500}],
            "height_check": True,
            "expect": {"status": "HORIZON", "attempts": 48, "checkpoints": [
                {"frame": 25, "check": {"reference": 7, "held": 0, "measured": 7}}]}}


def validated(case):
    return load(json.dumps(case).encode())


def records(case):
    # Use the exact JSON value types seen by the audit process.
    return [json.loads(json.dumps(item)) for item in simulate(BINARY, case)]


def stream(rows):
    return (json.dumps(x).encode() + b"\n" for x in rows)


class Format(unittest.TestCase):
    def test_public_inputs(self):
        for file in [*HERE.glob("cases/*.json"), *HERE.glob("missions/*.json")]:
            self.assertEqual(load(file.read_bytes())["id"], file.stem)

    def test_reject_malformed(self):
        for field, value in (("id", "../copy"), ("id", "com3"), ("frames", True),
                             ("frames", 27601), ("events", None), ("height_check", 1),
                             ("climb_feedforward", "off"), ("gap_policy", "always")):
            with self.subTest(field=field), self.assertRaises(ValueError):
                validated(dict(example(), **{field: value}))
        with self.assertRaisesRegex(ValueError, "duplicate"):
            load(b'{"id":"a","id":"b"}')
        with self.assertRaises(ValueError):
            load(b" " * 131073)
        for bad in ([1, 0], [0, float("inf")], [True, 1], [0, float("nan")]):
            case = example()
            case["expect"]["checkpoints"][0]["check"]["height_m"] = bad
            with self.assertRaises(ValueError):
                validated(case)

    def test_conflicting_events(self):
        for additions in (
            [dict(kind="restart", lanes=1, start=6, end=7),
             dict(kind="lane-pause", lanes=3, start=5, end=10)],
            [dict(kind="receiver-drift", start=3, end=30, receiver=7, ppm=10000)],
            [dict(kind="delay", start=8, end=10, receiver=0, lanes=5, path="b", extra_us=5001)] * 2,
            [dict(kind="down-bias", lanes=2, start=20, end=48, mm=10000)],
        ):
            case = example()
            case["events"].extend(additions)
            with self.assertRaises(ValueError):
                validated(case)

    def test_measurement_units_and_ballot(self):
        self.assertEqual([altitude(k) for k in (400, 1600, 2800, 23800, 25100, 26400)],
                         [0., 6., 12., 12., 7., 2.])
        self.assertEqual(crc32c(b"123456789"), 0xe3069283)
        self.assertEqual(pick({(0, 2): 1., (1, 2): 2.}, 7), (5, 2, 2))
        self.assertEqual(pick({(0, 1): 3., (0, 2): 3., (1, 2): 1.}, 7), (7, 1, 3))
        self.assertEqual(pick({(0, 1): 1.}, 5), (0, 3, 0))


class Integration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if BINARY is None:
            raise unittest.SkipTest("use --build to run process tests")
        cls.case = validated(example())
        cls.rows = records(cls.case)

    def test_private_input_contract(self):
        for role, hello in (("lane", (0, 1, 0)), ("end", (1, 0, 0)), ("plant", (10, 0, 0))):
            result = subprocess.run([BINARY, role], input=struct.pack("=3I", *hello),
                                    capture_output=True, timeout=5)
            self.assertEqual((result.returncode, result.stdout), (2, b""))
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "invalid.json"
            path.write_text('{"not":"a scenario"}', encoding="utf-8")
            worker = subprocess.run([sys.executable, "-B", HERE / "execute.py", BINARY, path],
                                    capture_output=True, timeout=10)
            self.assertNotEqual(worker.returncode, 0)
            self.assertNotIn(b"Traceback", worker.stderr)
            self.assertNotIn(os.fsencode(d), worker.stderr)

    def test_disposition_and_wiring(self):
        result = audit(self.case, stream(self.rows), io.StringIO())
        self.assertEqual(result["frames"]["reference"], 23)
        self.assertIsNone(result["height_peaks_m"]["conversion"])
        self.assertIsNone(result["height_peaks_m"]["descent"])
        for field, k, slot, wrong in (("height_source", 10, 1, 2), ("primary_down", 27, 2, 9.),
                                      ("command", 15, 0, 1.), ("status", 7, 1, True),
                                      ("plant", 34, 0, 34), ("plant", 8, 5, float("nan"))):
            with self.subTest(field=field):
                rows = deepcopy(self.rows)
                rows[k][field][slot] = wrong
                with self.assertRaisesRegex(ValueError, f"frame {k}:"):
                    audit(self.case, stream(rows))
        for index in (0, 1, 2, 3, 4, 7, 8, 9, 10, 13, 14):
            rows = deepcopy(self.rows)
            rows[26]["end"][4][index] += 1
            with self.assertRaisesRegex(ValueError, "endpoint 4"):
                audit(self.case, stream(rows))
        for rows in (self.rows[:-1], self.rows[1:], self.rows + self.rows[:1]):
            with self.assertRaises(ValueError):
                audit(self.case, stream(rows))

    def test_allocation_residuals(self):
        for slot in range(9):
            rows = deepcopy(self.rows)
            rows[19]["allocation"][2][slot] += 1
            with self.subTest(slot=slot), self.assertRaisesRegex(ValueError, "allocation"):
                audit(self.case, stream(rows))
        rows = deepcopy(self.rows)
        rows[19]["allocation"][2] = None
        with self.assertRaisesRegex(ValueError, "frame 19"):
            audit(self.case, stream(rows))

    def test_corrupt_wire(self):
        for offset in (0, 15, 20, 135, 270, 280, 543):
            rows = deepcopy(self.rows)
            data = bytearray(base64.b64decode(rows[33]["wire"][2]))
            data[offset] ^= 1
            rows[33]["wire"][2] = base64.b64encode(data).decode()
            with self.assertRaisesRegex(ValueError, "frame 33"):
                audit(self.case, stream(rows))

    def test_bias_under_veto(self):
        case = example()
        case["events"].append(dict(kind="monitor-veto", start=25, end=26, lanes=7))
        case["expect"]["checkpoints"][0]["check"] = dict(
            sent=0, held=1023, measured=7, raw_error_m=[.45, .55], reference=7)
        case = validated(case)
        self.assertEqual(audit(case, stream(records(case)))["max_hold_frames"], 23)

    def test_profile_boundary_and_lost_tracker(self):
        case = example()
        case["events"][0]["mm"] = 100
        case["events"].append(dict(kind="tracker-drop", start=40, end=41, lanes=7))
        case["expect"]["checkpoints"] = [
            dict(frame=33, check=dict(reference=0)),
            dict(frame=34, check=dict(reference=7)),
            dict(frame=40, check=dict(unavailable=7, reference=0)),
            dict(frame=47, check=dict(unavailable=7))]
        case = validated(case)
        audit(case, stream(records(case)))

    def test_gap_cannot_identify_the_cause(self):
        case = example()
        case["gap_policy"] = "one-frame"
        case["events"] = [dict(kind="imu-drop", start=20, end=21, lanes=7)]
        case["expect"]["checkpoints"] = [
            dict(frame=20, check=dict(measured=0, held=1023)),
            dict(frame=21, check=dict(sent=7, revalidated=1023, held=0))]
        case = validated(case)
        audit(case, stream(records(case)))

    def test_record_mutations(self):
        case = self.case
        data = json.dumps(case).encode()
        base = {"schema": run.RECEIPT, "engine_sha256": run.file_hash(BINARY)}
        with tempfile.TemporaryDirectory() as d:
            args = BINARY, base, data, case, Path(d)
            run.run(*args, False)
            run.run(*args, True)
            with self.assertRaises(FileExistsError):
                run.run(*args, False)
            for name in ("receipt.json", "scenario.json", "summary.csv", "trace.jsonl"):
                path = Path(d) / case["id"] / name
                original = path.read_bytes()
                path.write_bytes(original + b"\n")
                with self.assertRaises(ValueError):
                    run.run(*args, True)
                path.write_bytes(original)
            # A perturbation to angular rate evades the ballot check, but
            # the second integrator must find it before digest comparison.
            rows = deepcopy(self.rows)
            rows[12]["plant"][13] += .001
            audit(case, stream(rows))
            path.write_bytes(b"".join(stream(rows)))
            with self.assertRaisesRegex(ValueError, "motion reference failed"):
                run.run(*args, True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--build", type=Path)
    args, other = parser.parse_known_args()
    if args.build is not None:
        BINARY = args.build.resolve() / ("triplex_node.exe" if os.name == "nt" else "triplex_node")
    unittest.main(argv=[sys.argv[0], *other])
