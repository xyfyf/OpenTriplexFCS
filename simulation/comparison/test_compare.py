# SPDX-License-Identifier: GPL-3.0-or-later
"""Tiny synthetic records exercise both the streaming reader and the CLI."""
from contextlib import redirect_stderr, redirect_stdout
from hashlib import sha256
import io
import json
import math
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import compare as cmp
else:
    import compare as cmp


def encode(x):
    return json.dumps(x, separators=(",", ":")).encode("ascii") + b"\n"


def sample(k, count, height=0.):
    trim = 2400. * 9.80665 / 6.
    plant = [k+1, 4 if k+1 == count else 1, 0] + [0.] * 36
    plant[5], plant[9], plant[18] = -height, 1., -9.80665
    plant[19:25] = [trim]*6
    end = [[0, 0, 0, 3, 0, 0, 0, 0, 7, k+1, 1, 1, 1,
            trim if j < 6 else 0., 0.] for j in range(10)]
    return dict(frame=k, status=[5]*3, height_source=[0]*3, primary_down=[0.]*3,
                nav_down=[[0., 0.]]*3, wire=[""]*3, allocation=[None]*3,
                inertial=[[0, 0.]]*3, end=end, command=[trim]*6+[0.]*10, plant=plant, pending=0)


def fixture(root, engine="1", name="fixture", height=0.):
    folder = root / name
    folder.mkdir(parents=True, exist_ok=True)
    case = dict(schema="opentriplex-distributed-1", id=name, frames=3, events=[
        dict(kind="lane-pause", lanes=7, start=0, end=3)
    ], expect=dict(status="HORIZON", attempts=3, checkpoints=[dict(frame=0, check=dict(held=1023))]))
    source = encode(case)
    raw = b"".join(encode(sample(k, 3, height)) for k in range(3))
    summary = io.StringIO(newline="")
    observed = cmp.audit(cmp.load(source), io.BytesIO(raw), summary)
    table = summary.getvalue().encode("ascii")
    peaks = {key: dict(max_abs=0., frame=None, component=None) for key in cmp.GROUP_WIDTHS}
    reference = dict(schema="opentriplex-motion-reference-1", id=name, attempts=3,
                     compared=3, status="HORIZON", window_steps=100, windows=1,
                     peaks=dict(single=peaks, window=peaks),
                     max_abs_at_window_step={"1": dict(position_m=0., omega_radps=0., thrust_N=0.)})
    receipt = dict(schema="opentriplex-distributed-receipt-1", id=name, layer="host-process-sil",
                   passed=True, observed=observed, motion_reference=reference,
                   tools_sha256=dict.fromkeys(cmp.TOOLS, "3"*64), engine_sha256=engine*64,
                   scenario_sha256=sha256(source).hexdigest(), summary_sha256=sha256(table).hexdigest(),
                   trace_sha256=sha256(raw).hexdigest())
    for file, data in (("scenario.json", source), ("trace.jsonl", raw), ("summary.csv", table),
                       ("receipt.json", encode(receipt))):
        (folder / file).write_bytes(data)
    return folder


def alter(folder, filename, data):
    # Force the readers past the first hash check.
    key = {"trace.jsonl": "trace_sha256", "summary.csv": "summary_sha256",
           "scenario.json": "scenario_sha256"}[filename]
    receipt = json.loads((folder / "receipt.json").read_bytes())
    receipt[key] = sha256(data).hexdigest()
    (folder / filename).write_bytes(data)
    (folder / "receipt.json").write_bytes(encode(receipt))


def snapshot(root):
    return {file.relative_to(root): sha256(file.read_bytes()).digest()
            for file in root.rglob("*") if file.is_file()}


class Comparison(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name).resolve()
        self.left, self.right = self.home / "one", self.home / "two"
        self.first = fixture(self.left)
        self.second = fixture(self.right, "2")

    def cli(self, code, *args):
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            status = cmp.main([str(p) for p in (args or (self.left, self.right))])
        self.assertEqual(status, code)
        for text in ("fixture", str(self.home), "sentinel", "Traceback", "3"*64):
            self.assertNotIn(text, out.getvalue() + err.getvalue())
        if code == 0:
            self.assertFalse(err.getvalue())
            return json.loads(out.getvalue())
        if code == 1:
            self.assertFalse(out.getvalue())
        return err.getvalue()

    def test_different_engines_read_only_without_processes(self):
        before = snapshot(self.home)
        with patch("subprocess.Popen", side_effect=AssertionError("unexpected process")):
            result = self.cli(0)
        self.assertEqual(snapshot(self.home), before)
        self.assertEqual((result["cases"], result["frames"], result["exact_columns"]), (1, 3, 94))
        self.assertEqual(result["terminals"], dict(HORIZON=1, GROUND=0, NUMERIC=0))
        self.assertEqual(result["max_abs"], dict.fromkeys(cmp.ABSOLUTE, 0.))
        self.assertFalse(result["same_engine"])
        fixture(self.right)
        self.assertTrue(self.cli(0)["same_engine"])

    def test_empty_mismatched_or_duplicate_trees(self):
        empty = self.home / "empty"
        empty.mkdir()
        self.cli(1, empty, self.right)
        self.cli(1, self.left, self.left)
        self.cli(1, self.left, self.home / "sentinel")
        self.cli(2, "sentinel")
        fixture(self.right, "2", name="additional")
        self.cli(1)
        fixture(self.left, name="additional")
        self.assertEqual(self.cli(0)["frames"], 6)
        fixture(self.left, "4", name="additional")
        self.assertIn("mixed engines", self.cli(1))

    def test_scenario_tool_and_metadata_mismatch(self):
        source = (self.second / "scenario.json").read_bytes()
        alter(self.second, "scenario.json", source + b" ")
        self.assertIn("scenario bytes", self.cli(1))
        for path, value in (("layer", "sentinel"), ("id", "../sentinel"), ("passed", 1),
                            ("tools_sha256.run.py", "a"*64), ("engine_sha256", "x"*64),
                            ("motion_reference.status", "NUMERIC"), ("motion_reference.compared", 2),
                            ("motion_reference.windows", True), ("motion_reference.peaks", {}),
                            ("observed.frames.held", 2), ("observed.status", "GROUND"),
                            ("observed.max_hold_frames", math.inf), ("observed.attempts", 3.0)):
            fixture(self.right, "2")
            target = self.second / "receipt.json"
            report = json.loads(target.read_bytes())
            parts = path.split(".", 1) if path.startswith("tools_") else path.split(".")
            obj = report
            for key in parts[:-1]:
                obj = obj[key]
            obj[parts[-1]] = value
            target.write_bytes(encode(report))
            with self.subTest(path=path):
                self.cli(1)
        fixture(self.right, "2")
        target.write_bytes(b'{"passed":true,' + target.read_bytes()[1:])
        self.cli(1)

    def test_changes_during_review_are_rejected(self):
        original = cmp.audit_trace

        def changing(folder, case, receipt):
            original(folder, case, receipt)
            if folder == self.second:
                with (self.first / "receipt.json").open("ab") as stream:
                    stream.write(b" ")

        with patch.object(cmp, "audit_trace", side_effect=changing):
            self.assertIn("record set changed", self.cli(1))

    def test_bad_digests_lengths_order_and_nonfinite(self):
        for filename in ("scenario.json", "trace.jsonl", "summary.csv"):
            file = self.second / filename
            raw = file.read_bytes()
            file.write_bytes(raw + b" ")
            self.cli(1)
            file.write_bytes(raw)
        for filename in ("trace.jsonl", "summary.csv"):
            raw = (self.second / filename).read_bytes()
            lines = raw.splitlines(keepends=True)
            for data in (raw + lines[-1], b"".join(lines[:-1]),
                         b"".join(lines[:-2] + [lines[-1], lines[-2]]),
                         b"sentinel" * 5000 + b"\n", b""):
                alter(self.second, filename, data)
                self.cli(1)
            fixture(self.right, "2")
        row = sample(0, 3)
        for field, value in (("pending", True), ("primary_down", [math.nan]*3), ("status", [0]*3)):
            damaged = encode(dict(row, **{field: value})) + encode(sample(1, 3)) + encode(sample(2, 3))
            alter(self.second, "trace.jsonl", damaged)
            self.cli(1)

    def test_rehashed_summary_does_not_override_the_trace(self):
        rows = (self.second / "summary.csv").read_bytes().splitlines(keepends=True)
        for column, value in (("votes4", b"7"), ("height_m", b"NaN"), ("tilt_rad", b"1.0")):
            cells = rows[1].split(b",")
            cells[cmp.FIELDS.index(column)] = value
            altered = rows[0] + b",".join(cells) + b"".join(rows[2:])
            alter(self.second, "summary.csv", altered)
            self.assertIn("trace disagrees", self.cli(1))
        for header in (rows[0].replace(b"votes4", b"votes3"),
                       rows[0].replace(b"sent,paused", b"paused,sent"), rows[0].replace(b"sent,", b"")):
            data = header + b"".join(rows[1:])
            with self.assertRaises(cmp.Rejected):
                list(cmp.rows(io.BytesIO(data), 3, sha256(data).hexdigest()))

    def test_every_column_absolute_limit_or_exact(self):
        left = [b"0"] * len(cmp.FIELDS)
        maxima = dict.fromkeys(cmp.ABSOLUTE, 0.)
        for i, key in enumerate(cmp.FIELDS):
            right = left.copy()
            if key in cmp.ABSOLUTE:
                limit = cmp.ABSOLUTE[key]
                right[i] = str(limit).encode()
                cmp.compare_row(left, right, maxima, 0)
                self.assertEqual(maxima[key], limit)
                for bad in (math.nextafter(limit, math.inf), math.nan, math.inf, -math.inf):
                    right[i] = str(bad).encode()
                    with self.assertRaises(cmp.Rejected):
                        cmp.compare_row(left, right, maxima, 0)
            else:
                right[i] = b"1"
                with self.assertRaises(cmp.Rejected):
                    cmp.compare_row(left, right, maxima, 0)

    def test_real_difference_with_matching_trace_and_receipt(self):
        fixture(self.right, "2", height=1e-10)
        self.assertEqual(self.cli(0)["max_abs"]["height_m"], 1e-10)
        fixture(self.right, "2", height=2e-10)
        self.assertIn("absolute limit", self.cli(1))

    @unittest.skipIf(os.name == "nt", "POSIX links")
    def test_link_to_another_record_is_never_followed(self):
        trace = self.second / "trace.jsonl"
        trace.unlink()
        trace.symlink_to(self.first / trace.name)
        self.cli(1)


if __name__ == "__main__":
    unittest.main()
