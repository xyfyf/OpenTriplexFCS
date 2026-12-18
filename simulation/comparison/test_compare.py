# SPDX-License-Identifier: GPL-3.0-or-later
"""Tiny synthetic records exercise both the streaming reader and the CLI."""
import base64
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
from hashlib import sha256
import io
import json
import math
import os
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import compare as cmp
else:
    import compare as cmp

# Loaded by the trusted project audit above.
from ballot import crc32c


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


def packets(k, command, down=(0., 0., 0.)):
    def pair(lane):
        values = [0., 0., down[lane], 0., 0., 0., 1.] + [0.]*6 + [1.225, 0.] + command
        body = struct.pack(">31d", *values)
        copies = []
        for path in (0, 1):
            payload = struct.pack(">4s4BIII", b"OT12", 1, lane, path, 0, 1, k, 5000*k+3200) + body
            copies.append(payload + struct.pack(">I", crc32c(payload)))
        return base64.b64encode(b"".join(copies)).decode("ascii")

    return [pair(i) for i in range(3)]


def experiment(k, coast, silent):
    item = sample(k, 3)
    item["descent"] = [None]*3
    if coast:
        item["coast"] = [[0]*5 for _ in range(3)]
    if silent:
        return item
    command = item["command"]
    item["status"] = [0]*3
    item["wire"] = packets(k, command)
    item["allocation"] = [[0, 2400.*9.80665] + [0.]*7 for _ in range(3)]
    for end in item["end"]:
        end[:10] = [7, 7, 7] + [0]*7
    item["descent"] = [[0, 0, 0, 1, 0., .0004, 0., 0., 0.] for _ in range(3)]
    if coast:
        item["inertial"] = [[8, 0.] for _ in range(3)]
        item["coast"] = [[1, 0, 0, 0., 0.] for _ in range(3)]
    return item


def fixture(root, engine="1", name="fixture", height=0., *, descent=False, coast=False,
            silent=False, control=False, backup=False, change=None):
    folder = root / name
    folder.mkdir(parents=True, exist_ok=True)
    case = dict(schema="opentriplex-distributed-1", id=name, frames=3, events=[
        dict(kind="lane-pause", lanes=7, start=0, end=3)
    ], expect=dict(status="HORIZON", attempts=3, checkpoints=[dict(frame=0, check=dict(held=1023))]))
    if descent:
        case["descent"] = "direct"
        if coast:
            case.update(height_check=True, rate_guard=True, inertial_guard=True, dual_window=True,
                        coast_ms=500)
        if not silent:
            case["events"] = []
            case["expect"]["checkpoints"][0]["check"]["held"] = 0
        records = [experiment(k, coast, silent) for k in range(3)]
        if control:
            case.update(coast_control=True, events=[
                dict(kind="tracker-drop", lanes=1, start=1, end=3),
                dict(kind="down-bias", lanes=1, start=1, end=3, mm=200)])
            records[0]["coast_control"] = [None]*3
            for k in (1, 2):
                item = records[k]
                item["height_source"][0] = 2
                item["primary_down"][0] = .2
                item["wire"] = packets(k, item["command"], item["primary_down"])
                item["coast"][0] = [1, k, 0, 0., 0.]
                item["coast_control"] = [.03, None, None]
        if backup:
            case.update(coast_control=True, rate_backup=True)
            for k, item in enumerate(records):
                item["coast_control"] = [None]*3
                item["rate_backup"] = [[1, k+1, 0, 0, 0, 0, 0, 0., 0.] for _ in range(3)]
    else:
        records = [sample(k, 3, height) for k in range(3)]
    if change is not None:
        change(records[1])
    source = encode(case)
    raw = b"".join(map(encode, records))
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
        self.assertEqual(set(result), {"cases", "frames", "terminals", "exact_columns",
                                       "same_engine", "max_abs"})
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

    def test_mixed_selection_and_unpublished_diagnostics(self):
        for root, engine in ((self.left, "1"), (self.right, "2")):
            fixture(root, engine, "held", descent=True, silent=True, coast=True)
        held = self.cli(0)["descent"]
        self.assertEqual((held["lane_samples"], held["coast_frames"]), (0, 3))
        self.assertNotIn("accel_mps2", held["max_abs"])
        self.assertIn("coast_down_m", held["max_abs"])
        for root, engine in ((self.left, "1"), (self.right, "2")):
            fixture(root, engine, "plain", descent=True)
            fixture(root, engine, "measured", descent=True, coast=True)
        before = snapshot(self.home)
        with patch("subprocess.Popen", side_effect=AssertionError("unexpected process")):
            report = self.cli(0)
        self.assertEqual(snapshot(self.home), before)
        self.assertEqual((report["cases"], report["frames"], report["exact_columns"]), (4, 12, 94))
        self.assertEqual(report["max_abs"], dict.fromkeys(cmp.ABSOLUTE, 0.))
        extra = report["descent"]
        self.assertEqual((extra["cases"], extra["frames"], extra["lane_samples"],
                          extra["coast_frames"]), (3, 9, 18, 6))
        self.assertEqual(len(extra["max_abs"]), 11)
        self.assertFalse(any(extra["max_abs"].values()))

    def test_individually_valid_traces_with_identical_summaries(self):
        def valid(item):
            item["descent"][2][3:6] = [0, 0., 0.]

        def acceleration(item):
            item["descent"][1][4:6] = [1e-6, .000399]

        def surface(item):
            item["command"][12] = item["end"][6][13] = 1e-5
            item["wire"] = packets(item["frame"], item["command"])

        def coast_rate(item):
            # Within each independent estimator audit's arithmetic allowance.
            item["coast"][0][4] = 2e-11

        def yaw(item):
            item["plant"][38] = 2e-12

        fixture(self.right, "2", change=yaw)
        self.assertNotIn("descent", self.cli(0))
        for mutate, field in ((valid, "accel_valid"), (acceleration, "accel_mps2"),
                              (coast_rate, "coast_velocity_mps"), (surface, "command_surface_rad"),
                              (yaw, "yaw_rad")):
            with self.subTest(field=field):
                fixture(self.left, descent=True, coast=mutate is coast_rate)
                fixture(self.right, "2", descent=True, coast=mutate is coast_rate, change=mutate)
                self.assertEqual((self.first / "summary.csv").read_bytes(),
                                 (self.second / "summary.csv").read_bytes())
                message = self.cli(1)
                self.assertIn("case 1 frame 1", message)
                self.assertIn(field, message)

    def test_second_pass_rechecks_digest(self):
        fixture(self.left, descent=True)
        fixture(self.right, "2", descent=True)
        original = cmp.audit_trace

        def changed(folder, case, receipt):
            original(folder, case, receipt)
            if folder == self.second:
                file = self.first / "trace.jsonl"
                file.write_bytes(b" " + file.read_bytes())

        with patch.object(cmp, "audit_trace", side_effect=changed):
            self.assertIn("trace digest mismatch", self.cli(1))

    def test_control_height_reaches_paired_trace_report(self):
        def offset(delta):
            def change(item):
                item["coast_control"][0] += delta
            return change

        fixture(self.left, descent=True, coast=True, control=True, change=offset(8e-11))
        fixture(self.right, "2", descent=True, coast=True, control=True)
        report = self.cli(0)["descent"]
        self.assertEqual((report["coast_control_frames"], report["coast_control_samples"]), (3, 2))
        self.assertAlmostEqual(report["max_abs"]["coast_control_down_m"], 8e-11, delta=1e-16)
        # Each side passes the independent audit; paired deltas still exceed the bound.
        fixture(self.right, "2", descent=True, coast=True, control=True, change=offset(-8e-11))
        self.assertIn("coast_control_down_m", self.cli(1))

    def test_optional_rate_backup_and_cross_engine_limits(self):
        def perturb(item):
            item["rate_backup"][2][7] += 2e-11
        fixture(self.left, descent=True, coast=True, backup=True)
        fixture(self.right, "2", descent=True, coast=True, backup=True)
        report = self.cli(0)["descent"]
        self.assertEqual((report["rate_backup_frames"], report["rate_backup_uses"]), (3, 0))
        self.assertEqual(report["max_abs"]["backup_mps"], 0.)
        fixture(self.right, "2", descent=True, coast=True, backup=True, change=perturb)
        self.assertIn("lane 2 rate_backup absolute limit exceeded integrated_mps", self.cli(1))

    @unittest.skipIf(os.name == "nt", "POSIX links")
    def test_link_to_another_record_is_never_followed(self):
        trace = self.second / "trace.jsonl"
        trace.unlink()
        trace.symlink_to(self.first / trace.name)
        self.cli(1)


class DetailLimits(unittest.TestCase):
    def setUp(self):
        self.row = dict(frame=7, descent=[[0]*9 for _ in range(3)],
                        coast=[[0]*5 for _ in range(3)], command=[0.]*16, plant=[0.]*39,
                        coast_control=[None]*3, rate_backup=[[0]*9 for _ in range(3)])

    def compare(self, other):
        result = cmp.DescentComparison()
        result.frame(self.row, other, 7, True, True, True)
        return result.max_abs

    def test_every_integer_and_null_position(self):
        for group, (fields, _) in cmp.DIAGNOSTICS.items():
            for lane in range(3):
                other = deepcopy(self.row)
                other[group][lane] = None
                with self.assertRaises(cmp.Rejected):
                    self.compare(other)
                for j in range(len(fields)):
                    for wrong in (False, 0., 1):
                        other = deepcopy(self.row)
                        other[group][lane][j] = wrong
                        with self.assertRaises(cmp.Rejected):
                            self.compare(other)
        self.row["descent"] = [None]*3
        other = deepcopy(self.row)
        other["coast"][2][2] = 1
        with self.assertRaisesRegex(cmp.Rejected, "lane 2 coast discrete mismatch used"):
            self.compare(other)

    def test_every_absolute_boundary(self):
        paths = [(("plant", 38), cmp.YAW)]
        paths.extend((("command", j), spec) for j, spec in enumerate(cmp.COMMAND))
        for group, (exact, fields) in cmp.DIAGNOSTICS.items():
            for lane in range(3):
                paths.extend(((group, lane, j), spec) for j, spec in enumerate(fields, len(exact)))
        for path, (name, limit) in paths:
            other = deepcopy(self.row)
            vector = other
            for key in path[:-1]:
                vector = vector[key]
            vector[path[-1]] = -limit
            self.assertEqual(self.compare(other)[name], limit)
            for bad in (math.nextafter(limit, math.inf), math.inf, math.nan, False, "sentinel"):
                vector[path[-1]] = bad
                with self.assertRaises(cmp.Rejected):
                    self.compare(other)

    def test_swaps_cannot_hide_behind_equal_peaks(self):
        for group, index in (("descent", 5), ("coast", 3), ("rate_backup", 8), ("command", None)):
            self.setUp()
            if index is None:
                self.row[group][0] = .01
            else:
                self.row[group][0][index] = .01
            other = deepcopy(self.row)
            other[group][0], other[group][1] = other[group][1], other[group][0]
            with self.assertRaises(cmp.Rejected):
                self.compare(other)

    def test_order_shape_and_coast_presence(self):
        for key, value in (("frame", 7.), ("frame", 8), ("descent", []),
                           ("coast", [None]*3), ("plant", [0.]*38), ("command", [0.]*17)):
            with self.assertRaises(cmp.Rejected):
                self.compare(dict(self.row, **{key: value}))
        with self.assertRaises(cmp.Rejected):
            cmp.DescentComparison().frame(self.row, self.row, 7, False)
        other = deepcopy(self.row)
        del other["coast"]
        with self.assertRaises(cmp.Rejected):
            self.compare(other)

    def test_optional_control_height_placement_and_limit(self):
        del self.row["rate_backup"], self.row["coast_control"]
        name, limit = cmp.COAST_CONTROL
        for lane in range(3):
            one = dict(self.row, coast_control=[None]*3)
            one["coast_control"][lane] = 0.
            two = deepcopy(one)
            two["coast_control"][lane] = -limit
            checked = cmp.DescentComparison()
            checked.frame(one, two, 7, True, True)
            report = checked.report()
            self.assertEqual(report["coast_control_frames"], 1)
            self.assertEqual(report["coast_control_samples"], 1)
            self.assertEqual(report["max_abs"][name], limit)
            for value in (None, True, "sentinel", math.nan, math.inf,
                          math.nextafter(limit, math.inf)):
                two["coast_control"][lane] = value
                with self.assertRaises(cmp.Rejected):
                    cmp.DescentComparison().frame(one, two, 7, True, True)
            two["coast_control"] = [None]*3
            two["coast_control"][(lane+1) % 3] = 0.
            with self.assertRaisesRegex(cmp.Rejected, "usage mismatch"):
                cmp.DescentComparison().frame(one, two, 7, True, True)
        with self.assertRaises(cmp.Rejected):
            cmp.DescentComparison().frame(one, two, 7, True)
        for other in (self.row, dict(self.row, coast_control=[None]*2)):
            with self.assertRaises(cmp.Rejected):
                cmp.DescentComparison().frame(one, other, 7, True, True)

    def test_rate_backup_shape_dependencies_and_sample_count(self):
        self.row["rate_backup"][2][4] = 1
        for bad in (None, [], [[0]*9]*2, [[0]*8]*3):
            with self.assertRaises(cmp.Rejected):
                self.compare(dict(self.row, rate_backup=bad))
        partial = dict(self.row)
        del partial["rate_backup"]
        check = cmp.DescentComparison()
        with self.assertRaises(cmp.Rejected):
            self.compare(partial)
        with self.assertRaises(cmp.Rejected):
            check.frame(self.row, self.row, 7, True, True)
        with self.assertRaises(cmp.Rejected):
            check.frame(self.row, self.row, 7, True, False, True)
        check.frame(self.row, self.row, 7, True, True, True)
        self.assertEqual(check.report()["rate_backup_uses"], 1)

if __name__ == "__main__":
    unittest.main()
