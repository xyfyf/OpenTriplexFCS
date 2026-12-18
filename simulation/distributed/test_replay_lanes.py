# SPDX-License-Identifier: GPL-3.0-or-later
"""Negative controls for deterministic lane replay. All runs are temporary."""
import argparse
import base64
from copy import deepcopy
import io
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from ballot import crc32c, decode
from execute import simulate
from profile13 import SCHEMA, load
import replay_lanes as replay
from run import HERE, digest, encode, file_hash

BUILD = None


def lines(items):
    return b"".join(json.dumps(x, separators=(",", ":")).encode("ascii") + b"\n" for x in items)


def snapshot(root):
    return {p.relative_to(root): file_hash(p) for p in root.rglob("*") if p.is_file()}


class Format(unittest.TestCase):
    def test_exact_samples(self):
        for value, expected in ((True, 1), (1, 1.), (0., -0.), ([1., 2.], [1.]),
                                (float("inf"), float("inf")), ([0.], [False])):
            self.assertFalse(replay.identical(value, expected))
        self.assertTrue(replay.identical([1, None, -0., [2.]], [1, None, -0., [2.]]))


class Integration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if BUILD is None:
            raise unittest.SkipTest("use --build to run process tests")
        cls.binary = BUILD / ("triplex_node.exe" if os.name == "nt" else "triplex_node")
        temporary = tempfile.TemporaryDirectory()
        cls.addClassCleanup(temporary.cleanup)
        cls.root = Path(temporary.name) / "original"
        cls.select = ["--case", HERE / "cases/common-bias-reference.json",
                      "--case", HERE / "cases/late-task.json"]
        subprocess.run([sys.executable, "-B", HERE / "run.py", "--build", BUILD, "--out",
                        cls.root, *cls.select], check=True, capture_output=True, timeout=60)
        cls.before = snapshot(cls.root)

    def tearDown(self):
        self.assertEqual(self.before, snapshot(self.root))

    def command(self, root, select):
        return subprocess.run([sys.executable, "-B", HERE / "replay_lanes.py", "--build", BUILD,
                               "--run", root, *select], capture_output=True, timeout=60)

    def test_read_only_cli(self):
        result = self.command(self.root, self.select)
        self.assertEqual(result.returncode, 0)
        self.assertEqual(result.stdout.count(b"PASS"), 2)
        self.assertEqual(result.stderr, b"")

    def test_unpublished_measurements(self):
        # Keep all transmitted bytes, actuator inputs, summaries and observations.
        # Change only the hidden measurement and the receipt's trace hash.
        for name, first, count in (("common-bias-reference", 201, 199), ("late-task", 200, 10)):
            with self.subTest(name=name), tempfile.TemporaryDirectory() as tmp:
                folder = shutil.copytree(self.root / name, Path(tmp) / name)
                path = folder / "trace.jsonl"
                data = path.read_bytes().splitlines(keepends=True)
                for k in range(first, first + count):
                    row = json.loads(data[k])
                    if name == "common-bias-reference":
                        down = json.loads(data[k - 1])["plant"][5]
                        errors = [abs(x - down) for x in row["primary_down"]]
                        i = errors.index(min(errors))
                        self.assertEqual(row["height_source"][i], 1)
                        row["nav_down"][i][0] = -.5
                        row["primary_down"][i] = 0.
                        self.assertEqual(max(errors), max(abs(x - down) for x in row["primary_down"]))
                    else:
                        self.assertEqual(row["status"][1], 3)
                        self.assertEqual(row["wire"][1], "")
                        row["nav_down"][1][1] = 1000.
                    data[k] = lines([row])
                path.write_bytes(b"".join(data))
                receipt = folder / "receipt.json"
                report = json.loads(receipt.read_bytes())
                report["trace_sha256"] = file_hash(path)
                receipt.write_bytes(encode(report))
                before = snapshot(folder)
                result = self.command(tmp, ["--case", HERE / f"cases/{name}.json"])
                self.assertEqual(result.returncode, 1)
                self.assertIn(f"frame {first} lane ".encode(), result.stderr)
                self.assertIn(b"nav_down", result.stderr)
                self.assertNotIn(os.fsencode(tmp), result.stderr)
                self.assertEqual(before, snapshot(folder))

    def test_untrusted_receipt(self):
        name = "late-task"
        raw = (HERE / f"cases/{name}.json").read_bytes()
        with tempfile.TemporaryDirectory() as tmp:
            folder = shutil.copytree(self.root / name, Path(tmp) / name)
            path = folder / "receipt.json"
            report = json.loads(path.read_bytes())
            report.update(engine_sha256="0" * 64, command="unused")
            path.write_bytes(encode(report))
            with patch.object(replay, "Worker") as worker, self.assertRaisesRegex(
                    replay.ReplayError, "engine mismatch"):
                replay.verify(self.binary, Path(tmp), raw, load(raw))
            worker.assert_not_called()

    def test_matching_engine_inside_run_is_not_authorized(self):
        name = "late-task"
        raw = (HERE / f"cases/{name}.json").read_bytes()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            shutil.copytree(self.root / name, root / name)
            engine = root / self.binary.name
            shutil.copyfile(self.binary, engine)
            with patch.object(replay, "Worker") as worker, self.assertRaisesRegex(
                    replay.ReplayError, "separate trusted"):
                replay.verify(engine, root, raw, load(raw))
            worker.assert_not_called()

    @unittest.skipIf(os.name == "nt", "POSIX links")
    def test_redirected_trace_is_rejected_before_execution(self):
        name = "late-task"
        raw = (HERE / f"cases/{name}.json").read_bytes()
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            folder = shutil.copytree(self.root / name, root / name)
            trace = folder / "trace.jsonl"
            trace.unlink()
            trace.symlink_to(self.root / name / "trace.jsonl")
            with patch.object(replay, "Worker") as worker, self.assertRaisesRegex(
                    ValueError, "unsafe record path"):
                replay.verify(self.binary, root, raw, load(raw))
            worker.assert_not_called()
            result = subprocess.run([sys.executable, "-B", HERE / "run.py", "--build", BUILD,
                                     "--verify", root, "--case", HERE / f"cases/{name}.json"],
                                    capture_output=True, timeout=10)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(b"unsafe record path", result.stderr)
            self.assertNotIn(os.fsencode(tmp), result.stdout + result.stderr)

    def test_matching_crc_valid_common_position(self):
        # Position differences constrain ballot compatibility. A large shared
        # displacement can leave every vote, command and motion sample intact.
        folder = self.root / "common-bias-reference"
        case = load((folder / "scenario.json").read_bytes())
        data = (folder / "trace.jsonl").read_bytes().splitlines(keepends=True)
        row = json.loads(data[0])
        for i, text in enumerate(row["wire"]):
            packets = bytearray(base64.b64decode(text))
            for start in (0, 272):
                struct.pack_into(">2d", packets, start + 20, 12345., 6789.)
                crc = crc32c(packets[start:start + 268])
                struct.pack_into(">I", packets, start + 268, crc)
            row["wire"][i] = base64.b64encode(packets).decode("ascii")
            self.assertEqual(decode(row["wire"][i], i, 1, 0)[:2], (12345., 6789.))
        data[0] = lines([row])
        with self.assertRaisesRegex(replay.ReplayError, "frame 0 lane 0 wire"):
            replay.replay(self.binary, case, io.BytesIO(b"".join(data)))

    def test_dual_window_replays_long_interval(self):
        # The step is already outside the 100 ms window. At frame 202
        # the 1 s window has accumulated three consecutive discrepancies.
        config = dict(schema=SCHEMA, id="window", frames=210, height_check=True,
                      rate_guard=True, inertial_guard=True, dual_window=True,
                      events=[dict(kind="doppler-bias", start=110, end=210, lanes=7, mmps=75)],
                      expect=dict(status="HORIZON", attempts=210,
                                  checkpoints=[dict(frame=0, check=dict(sent=7))]))
        case = load(json.dumps(config).encode())
        data = lines(simulate(self.binary, case))
        self.assertEqual(replay.replay(self.binary, case, io.BytesIO(data)), digest(data))
        with self.assertRaisesRegex(replay.ReplayError, "frame 202 lane 0 inertial"):
            replay.replay(self.binary, dict(case, dual_window=False), io.BytesIO(data))

    def test_descent_replay_preserves_each_local_channel(self):
        from test_distributed import short_loss
        case = short_loss()
        raw = lines(simulate(self.binary, case))
        self.assertEqual(replay.replay(self.binary, case, io.BytesIO(raw)), digest(raw))
        for field, k, reason in (("descent", 31, "descent"), ("coast", 25, "extrapolation"),
                                 ("coast_control", 29, "selected height")):
            rows = [json.loads(row) for row in raw.splitlines()]
            rows[k][field][2] = None
            with self.subTest(field=field), self.assertRaisesRegex(
                    replay.ReplayError, f"frame {k} lane 2 {reason}"):
                replay.replay(self.binary, case, io.BytesIO(lines(rows)))
        with self.assertRaisesRegex(replay.ReplayError, "descent policy"):
            replay.replay(self.binary, dict(case, coast_control=False), io.BytesIO(raw))

    def test_replay_requires_original_latch_time(self):
        case = load((HERE / "cases/latch-recover.json").read_bytes())
        data = lines(simulate(self.binary, case))
        self.assertEqual(replay.replay(self.binary, case, io.BytesIO(data)), digest(data))
        for latch in (3401, 3500, 0):
            with self.subTest(latch=latch), self.assertRaisesRegex(replay.ReplayError, "frame 0 plant"):
                replay.replay(self.binary, dict(case, latch_us=latch), io.BytesIO(data))

    def test_trace_only_backup_and_derate_inputs_are_bound(self):
        from test_distributed import rate_case
        case = rate_case()
        case["events"].append(dict(kind="station-cap", start=77, end=90, stations=2, thrust_n=500))
        case = load(json.dumps(case).encode())
        raw = lines(simulate(self.binary, case))
        self.assertEqual(replay.replay(self.binary, case, io.BytesIO(raw)), digest(raw))
        rows = [json.loads(row) for row in raw.splitlines()]
        for k, i, j in ((59, 1, 1), (60, 2, 7), (65, 1, 3), (66, 0, 4), (70, 2, 8), (85, 0, 6)):
            copy = deepcopy(rows)
            copy[k]["rate_backup"][i][j] += 1
            with self.subTest(slot=j), self.assertRaisesRegex(
                    replay.ReplayError, f"frame {k} lane {i} rate backup"):
                replay.replay(self.binary, case, io.BytesIO(lines(copy)))
        with self.assertRaisesRegex(replay.ReplayError, "frame 0 descent policy"):
            replay.replay(self.binary, dict(case, rate_backup=False), io.BytesIO(raw))
        case["events"][-1]["thrust_n"] += 1
        with self.assertRaisesRegex(replay.ReplayError, "frame 77 plant"):
            replay.replay(self.binary, case, io.BytesIO(raw))

    def test_restarts_dropouts_and_sensor_inputs(self):
        config = dict(schema=SCHEMA, id="sensors", frames=48, height_check=True,
                      climb_feedforward=True, rate_guard=True, inertial_guard=True, events=[
                          dict(kind="primary-drift", start=1, end=45, lanes=1, mmps=75),
                          dict(kind="tracker-bias", start=2, end=38, lanes=2, mm=20),
                          dict(kind="tracker-drift", start=2, end=38, lanes=2, mmps=30),
                          dict(kind="doppler-bias", start=2, end=38, lanes=2, mmps=30),
                          dict(kind="imu-drop", start=8, end=9, lanes=4),
                          dict(kind="lane-pause", start=10, end=13, lanes=4),
                          dict(kind="restart", start=27, end=28, lanes=2),
                          dict(kind="station-loss", start=30, end=48, stations=1)],
                      expect=dict(status="HORIZON", attempts=48,
                                  checkpoints=[dict(frame=0, check=dict(sent=7))]))
        case = load(json.dumps(config).encode())
        data = lines(simulate(self.binary, case))
        rows = [json.loads(line) for line in data.splitlines()]
        self.assertEqual(replay.replay(self.binary, case, io.BytesIO(data)), digest(data))
        self.assertEqual(rows[20]["height_source"][0], 2)
        self.assertEqual(rows[8]["status"][2], 1)
        self.assertEqual(rows[10]["status"][2], 5)
        residual = rows[2]["allocation"][1].copy()
        residual[2] += 1.
        residual[6] += 1.
        for field, k, i, value in (("status", 8, 2, 2), ("height_source", 20, 0, 1),
                                   ("nav_down", 10, 2, [1., 0.]), ("primary_down", 13, 2, .67),
                                   ("inertial", 8, 2, [1, 0.]), ("inertial", 3, 0, [0, 99.]),
                                   ("allocation", 2, 1, residual), ("wire", 27, 1, rows[26]["wire"][1]),
                                   ("plant", 28, 5, .009)):
            with self.subTest(field=field), self.assertRaisesRegex(replay.ReplayError, f"frame {k} .*{field}"):
                changed = deepcopy(rows)
                changed[k][field][i] = value
                replay.replay(self.binary, case, io.BytesIO(lines(changed)))
        for bad in (lines(rows[:-1]), data + b"\n", lines([rows[1], *rows[1:]])):
            with self.assertRaises(replay.ReplayError):
                replay.replay(self.binary, case, io.BytesIO(bad))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--build", type=Path)
    args, other = parser.parse_known_args()
    if args.build is not None:
        BUILD = args.build.resolve()
    unittest.main(argv=[sys.argv[0], *other])
