# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline rendering, receipt checks and privacy regression tests."""
import base64
import csv
from hashlib import sha256
import io
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

if __package__:
    from . import build
else:
    import build


def row(frame):
    item = dict.fromkeys(build.FIELDS, 0)
    item.update(frame=frame, applied=1023, sent=7)
    for i in range(10):
        for field in ("seen", "eligible", "votes"):
            item[f"{field}{i}"] = 7
    return item


def dump(value):
    return json.dumps(value, separators=(",", ":")).encode("ascii")


class Viewer(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.folder = self.root / "internal-folder"
        self.folder.mkdir()
        self.rows = [row(k) for k in range(4)]
        self.rows[1].update(seen9=6, eligible9=6, votes9=6, winner9=1, blocked9=1,
                            different_source=512, different_view=512)
        self.rows[2].update(seen4=6, eligible4=6, votes4=6, winner4=1, blocked4=1,
                            different_source=16, different_view=16, off_vector=1)
        self.rows[3].update(seen4=4, eligible4=4, votes4=0, winner4=3, blocked4=3,
                            applied=1007, held=16, holds4=1, different_view=16, off_vector=1)
        self.case = {"schema": "opentriplex-distributed-1", "id": "user-supplied-name",
                     "frames": 4, "events": [], "expect": {"attempts": 4, "status": "HORIZON",
                     "checkpoints": [{"frame": 1, "check": {"winner9": 1}}]}}
        self.fields = sorted(build.FIELDS)

    def save(self, status="HORIZON"):
        self.case["expect"]["status"] = status
        scenario = dump(self.case)
        output = io.StringIO(newline="")
        writer = csv.DictWriter(output, self.fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(self.rows)
        summary = output.getvalue().encode("ascii")
        events = build.EVENTS + tuple(k for k in build.DIAGNOSTICS if k in self.fields)
        if set(build.INERTIAL) <= set(self.fields):
            events += build.VERTICAL[:5]
        first = dict.fromkeys(events)
        counts = dict.fromkeys(events, 0)
        for k, item in enumerate(self.rows):
            for event in events:
                if item[event]:
                    counts[event] += 1
                    if first[event] is None:
                        first[event] = k
        review = {"schema": "opentriplex-distributed-receipt-1", "layer": "host-process-sil",
                  "id": self.case["id"], "passed": True, "scenario_sha256": sha256(scenario).hexdigest(),
                  "summary_sha256": sha256(summary).hexdigest(),
                  "observed": {"attempts": 4, "status": status, "first": first,
                               "frames": counts, "max_hold_frames": 1},
                  "motion_reference": {"schema": "opentriplex-motion-reference-1",
                                       "id": self.case["id"], "status": status,
                                       "compared": 4-int(status == "NUMERIC"), "attempts": 4}}
        (self.folder / "scenario.json").write_bytes(scenario)
        (self.folder / "summary.csv").write_bytes(summary)
        (self.folder / "receipt.json").write_bytes(dump(review))
        return review

    def diagnostic_rows(self):
        self.fields.extend(reversed(build.EXTRA))
        self.fields.append("measured")
        for item in self.rows:
            item.update(dict.fromkeys(build.EXTRA, 0))
            item["measured"] = 7
        self.rows[0].update(limits=17, roll_rad=.41, down_mps=5.01)
        self.rows[1].update(thrust_bound=33, peak_force_residual_n=150., peak_moment_residual_nm=50.)
        self.rows[2].update(allocation_limited=5, peak_force_residual_n=151., peak_moment_residual_nm=79.)
        self.rows[3].update(allocation_limited=1, peak_force_residual_n=0., peak_moment_residual_nm=51.)

    def test_loss_feedforward_diagnostics(self):
        self.diagnostic_rows()
        self.case["id"] = "loss-feedforward"
        self.case["climb_feedforward"] = True
        self.case["expect"]["checkpoints"].append(
            {"frame": 2, "check": {"allocation_limited": 5, "peak_force_residual_n": [150., 152.]}})
        receipt = self.save()
        title, _, frames = build.extract(self.folder)
        self.assertEqual(title, -1)  # four synthetic frames, not the public climb
        self.assertEqual(receipt["observed"]["first"]["thrust_bound"], 1)
        self.assertEqual(receipt["observed"]["frames"]["allocation_limited"], 2)
        self.assertEqual(frames[0][7], 17)
        self.assertEqual(frames[1][20:], [0, 33, 150., 50.])
        self.assertEqual(frames[2][20:], [5, 0, 151., 79.])
        self.assertEqual(frames[3][20:], [1, 0, 0., 51.])
        for lang in ("en", "zh-CN"):
            page = build.render(build.extract(self.folder), lang)
            for text in ("loss", "分配残差超阈", "推力请求接近边界", "未记录", "Not recorded",
                         "No residual sample", "≥6999 N", 'id="diagnostics"'):
                self.assertIn(text, page)
            self.assertNotIn(self.case["id"], page)

    def test_reject_incomplete_diagnostics(self):
        self.diagnostic_rows()
        for key in build.EXTRA:
            self.fields.remove(key)
            saved = [r.pop(key) for r in self.rows]
            self.save()
            with self.subTest(field=key), self.assertRaises(ValueError):
                build.extract(self.folder)
            self.fields.append(key)
            for item, value in zip(self.rows, saved):
                item[key] = value
        for section, key, changed in (("first", "allocation_limited", 0), ("frames", "thrust_bound", 2),
                                      ("frames", "allocation_limited", True), ("first", "thrust_bound", None)):
            receipt = self.save()
            receipt["observed"][section][key] = changed
            (self.folder / "receipt.json").write_bytes(dump(receipt))
            with self.subTest(key=key, section=section), self.assertRaises(ValueError):
                build.extract(self.folder)

    def test_vertical_projection_and_rehashed_errors(self):
        self.diagnostic_rows()
        self.case.update(height_check=True, rate_guard=True, inertial_guard=True, dual_window=True)
        self.fields.extend(build.INERTIAL)
        for item in self.rows:
            item.update(dict.fromkeys(build.INERTIAL, 0))
        self.rows[1].update(primary_step=3, doppler_step=7, unavailable=7,
                            raw_error_m=.04, peak_down_error_m=.06)
        self.rows[2].update(reference=7, pair_used=5)
        self.save()
        data = build.extract(self.folder)
        self.assertEqual(data[2][1][24:], [3, 7, 0, 0, 7, 7, .04, .06, 0.])
        self.assertEqual(data[2][2][26:28], [7, 5])
        for change in (dict(measured=6), dict(reference=1), dict(doppler_step=8),
                       dict(primary_step=8), dict(pair_used=1), dict(peak_down_error_m=-.1)):
            original = self.rows[1].copy()
            self.rows[1].update(change)
            self.save()
            with self.subTest(change=change), self.assertRaises(ValueError):
                build.extract(self.folder)
            self.rows[1] = original
        self.case.update(inertial_guard=False, dual_window=False)
        self.save()
        with self.assertRaises(ValueError):
            build.extract(self.folder)

    def test_impossible_diagnostic_masks_and_residuals(self):
        self.diagnostic_rows()
        for k, changes in (
                (0, {"limits": 1}), (1, {"limits": 2}), (2, {"allocation_limited": 8}),
                (2, {"thrust_bound": 64}), (3, {"thrust_bound": 16}),
                (2, {"peak_moment_residual_nm": -1}), (2, {"peak_force_residual_n": "NaN"}),
                (1, {"allocation_limited": 1}), (1, {"peak_force_residual_n": 150.001}),
                (1, {"peak_moment_residual_nm": 150.001})):
            previous = self.rows[k].copy()
            self.rows[k].update(changes)
            self.save()
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                build.extract(self.folder)
            self.rows[k] = previous

    def test_held_thrust_request_without_sent_proposals(self):
        self.diagnostic_rows()
        self.rows[2]["thrust_bound"] = 32
        item = self.rows[3]
        item.update(sent=0, applied=0, held=1023, different_view=0, off_vector=0,
                    allocation_limited=0, peak_moment_residual_nm=0, thrust_bound=32)
        for i in range(10):
            for key, value in (("seen", 0), ("eligible", 0), ("votes", 0),
                               ("winner", 3), ("blocked", 7), ("holds", 1)):
                item[f"{key}{i}"] = value
        self.save()
        self.assertEqual(build.extract(self.folder)[2][-1][20:], [0, 32, 0., 0.])
        for change in ({"allocation_limited": 1}, {"peak_force_residual_n": 1.},
                       {"peak_moment_residual_nm": .1}, {"thrust_bound": 0}):
            self.rows[3] = item | change
            self.save()
            with self.subTest(change=change), self.assertRaises(ValueError):
                build.extract(self.folder)

    def test_legacy_receipt_cannot_claim_new_diagnostics(self):
        receipt = self.save()
        receipt["observed"]["frames"]["thrust_bound"] = 0
        (self.folder / "receipt.json").write_bytes(dump(receipt))
        with self.assertRaises(ValueError):
            build.extract(self.folder)

    def test_two_versions_and_projection(self):
        self.save()
        data = build.extract(self.folder)
        title, terminal, frames = data
        self.assertEqual((title, terminal, len(frames)), (-1, 0, 4))
        self.assertEqual(frames[1][3:7], [512, 512, 0, 0])
        self.assertEqual(frames[2][3:7], [16, 16, 1, 0])
        self.assertEqual(frames[3][3:7], [16, 0, 1, 16])
        packed = frames[3][14]
        self.assertEqual((packed & 7, packed >> 9 & 3, packed >> 14), (4, 3, 1))
        self.fields.reverse()
        self.fields.insert(3, "measured")
        for r in self.rows:
            r["measured"] = 7
        self.save()
        self.assertEqual(data, build.extract(self.folder))

    def test_terminal_semantics(self):
        self.save("NUMERIC")
        self.assertEqual(build.extract(self.folder)[1], 2)
        self.rows[-1]["height_m"] = -.75
        for status in ("HORIZON", "NUMERIC"):
            self.save(status)
            with self.assertRaises(ValueError):
                build.extract(self.folder)
        self.save("GROUND")
        self.assertEqual(build.extract(self.folder)[1], 1)

    def test_digests_and_receipt(self):
        for target in ("summary.csv", "scenario.json"):
            self.save()
            with (self.folder / target).open("ab") as stream:
                stream.write(b" ")
            with self.assertRaises(ValueError):
                build.extract(self.folder)
        for key, value in (("passed", False), ("id", "other"), ("schema", "future")):
            report = self.save()
            report[key] = value
            (self.folder / "receipt.json").write_bytes(dump(report))
            with self.assertRaises(ValueError):
                build.extract(self.folder)
        for field in ("first", "frames"):
            report = self.save()
            report["observed"][field]["held"] = 0
            (self.folder / "receipt.json").write_bytes(dump(report))
            with self.assertRaises(ValueError):
                build.extract(self.folder)

    def test_rehashed_but_inconsistent(self):
        for name, value in (("winner4", 3), ("seen4", 8), ("votes4", 1), ("frame", 7),
                            ("holds4", 300), ("different_source", 0), ("different_view", 0),
                            ("height_m", "NaN"), ("down_mps", "inf"), ("tilt_rad", -1),
                            ("off_vector", 2), ("sent", 2), ("applied", 0)):
            prior = self.rows[2][name]
            self.rows[2][name] = value
            self.save()
            with self.subTest(name=name), self.assertRaises(ValueError):
                build.extract(self.folder)
            self.rows[2][name] = prior

    def test_unsafe_input(self):
        attack = "</script><script>untrusted()</script>"
        review = self.save()
        review["extra"] = {"private": attack}
        (self.folder / "receipt.json").write_bytes(dump(review))
        html = build.render(build.extract(self.folder), "en")
        for value in (attack, "untrusted", self.case["id"], self.folder.name,
                      review["summary_sha256"], review["scenario_sha256"]):
            self.assertNotIn(value, html)
        self.rows[1]["height_m"] = attack
        self.save()
        with self.assertRaises(ValueError):
            build.extract(self.folder)
        with self.assertRaises(ValueError):
            build.render([0, 0, [attack]], "en")
        self.case["id"] = attack
        self.save()
        with self.assertRaises(ValueError):
            build.extract(self.folder)

    def test_header_and_duplicate_key(self):
        for field in ("winner4", "unknown"):
            self.fields.append(field)
            self.save()
            with self.assertRaises(ValueError):
                build.extract(self.folder)
            self.fields.pop()
        report = dump(self.save())
        (self.folder / "receipt.json").write_bytes(b'{"passed":true,' + report[1:])
        with self.assertRaises(ValueError):
            build.extract(self.folder)

    def test_only_public_scenarios_receive_curated_titles(self):
        for name in ("clean-inertial", "conversion-monitor"):
            group = "missions" if name.startswith("conversion") else "cases"
            source = (build.HERE.parent / "distributed" / group / (name + ".json")).read_bytes()
            self.assertEqual(build.public_title(name, source), build.PUBLIC.index(name))
            self.assertEqual(build.public_title(name, source + b" "), -1)
        self.case.update(id="clean-inertial",
                         events=[dict(kind="lane-pause", lanes=1, start=2, end=3)])
        self.save()
        self.assertEqual(build.extract(self.folder)[0], -1)

    @unittest.skipIf(os.name == "nt", "POSIX links")
    def test_redirected_summary_or_result_folder(self):
        self.save()
        link = self.root / "other"
        link.symlink_to(self.folder, target_is_directory=True)
        with self.assertRaisesRegex(ValueError, "unsafe record path"):
            build.extract(link)
        summary = self.folder / "summary.csv"
        moved = self.root / "outside.csv"
        summary.rename(moved)
        summary.symlink_to(moved)
        with self.assertRaisesRegex(ValueError, "unsafe record path"):
            build.extract(self.folder)
        with self.assertRaisesRegex(ValueError, "unsafe record path"):
            build.read(self.folder, "summary.csv", 32768)

    def test_offline_page(self):
        self.save()
        data = build.extract(self.folder)
        for lang in ("zh-CN", "en"):
            page = build.render(data, lang)
            self.assertIn(f'<html lang="{lang}">', page)
            self.assertIn("default-src 'none'", page)
            self.assertIn("connect-src 'none'", page)
            self.assertNotRegex(page, r"(?i)https?://|\bsrc=|\bhref=|fetch\(|innerHTML|eval\(")
            for tag in ("style", "script"):
                bodies = re.findall(f"<{tag}>(.*?)</{tag}>", page, re.S)
                self.assertEqual(len(bodies), 1)
                fingerprint = base64.b64encode(sha256(bodies[0].encode()).digest()).decode()
                self.assertIn(f"{tag}-src 'sha256-{fingerprint}'", page)

    def test_cli_never_overwrites_inputs(self):
        self.save()
        target = self.root / "review.html"
        base = [sys.executable, "-B", str(build.HERE / "build.py"), str(self.folder), "--out"]
        for path, expected in ((target, 0), (target, 2), (self.folder/"inside.html", 1)):
            result = subprocess.run([*base, str(path)], capture_output=True)
            self.assertEqual(result.returncode, expected)
            self.assertNotIn(str(self.folder).encode(), result.stdout + result.stderr)
        self.assertFalse((self.folder/"inside.html").exists())
        self.assertEqual(target.read_bytes(), build.render(build.extract(self.folder), "zh-CN").encode())


if __name__ == "__main__":
    unittest.main()
