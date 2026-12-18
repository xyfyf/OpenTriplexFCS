# SPDX-License-Identifier: GPL-3.0-or-later
"""Recovery display regressions using only synthetic rows and the local catalog."""

import csv
import hashlib
import io
import json
from pathlib import Path
import re
import tempfile
import unittest
from unittest.mock import patch

import recovery_cases as cases
import recovery_metrics as report
import recovery_view as view
from test_metrics import BASE, sample


def frame(k=0, **kw):
    item, row = sample(k, **kw)
    item["coast"] = [[0, 0, 0, 0., 0.] for _ in range(3)]
    item["height_source"] = [0, 0, 0]
    return item, row


def display_report(vectors):
    """Minimal matrix fixture. Never launch a worker or depend on prior output."""
    stream = io.StringIO()
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(report.FIELDS)
    for v in vectors:
        terminal = v.case["expect"]["status"]
        attempts = v.case["expect"]["attempts"]
        data = dict.fromkeys(view.COUNTS, 0)
        data.update(dict.fromkeys(report.TIMES))
        data.update(v.expected)
        data.update(attempts=attempts, steps=attempts-int(terminal == "NUMERIC"),
                    rate_ready_lane_frames=data["rate_used_lane_frames"])
        if terminal == "GROUND":
            data.update(crossing_s=1., down_mps=1.)
        writer.writerow((*report.Collector(v.case).preamble(v),
                         *(data.get(k) for k in report.FIELDS[len(report.INPUTS):])))
    return stream.getvalue().encode("ascii")


def copy_plot(folder, v, start, prefixes):
    # The prefix comparison is performed before any bytes are exported.
    if v.name in view.PAIR:
        prefixes[v.name] = b"match", ["opaque", v.name, "opaque"]
    return [[start]]


class Projection(unittest.TestCase):
    def test_request_actual_and_missing_publication(self):
        item, row = frame(request=(0., *BASE[1:]), actual=(2050., *BASE[1:]),
                          winners=(3,)*10, proposals=(None, None, None), reboot=4)
        point = view.project_row(item, row, 0, False)
        self.assertEqual(point[2:4], [1023, 4])
        self.assertEqual(point[4:10], [0., *BASE[1:]])
        self.assertEqual(point[10:16], [2050., *BASE[1:]])
        self.assertEqual(point[16:22], [3]*6)
        self.assertEqual(point[22:25], [[1, -1, 0, None, 0, None]]*3)
        item["end"][0][2:4] = [3, 0]
        row["held"] = 1022
        with self.assertRaises(ValueError):
            view.project_row(item, row, 0, False)

    def test_numeric_attempt_keeps_request_and_omits_uncommitted_motion(self):
        item, row = frame(5, status=3)
        point = view.project_row(item, row, 5, False)
        self.assertEqual(point[:2], [None, None])
        self.assertEqual(point[4:10], list(BASE))
        self.assertEqual(point[10:16], [None]*6)
        item["plant"][0] += 1
        with self.assertRaises(ValueError):
            view.project_row(item, row, 5, False)

    def test_ready_used_and_selection_are_independent(self):
        item, row = frame(923, diagnosis=(1, 0, 0), winners=(2,)*10)
        item["height_source"] = [2, 2, 0]
        item["rate_backup"] = [[1, 40, 3, 1, used, 0, 0, 1., 1.25] for used in (1, 0)]
        item["rate_backup"].append([1, 40, 0, 0, 0, 0, 0, 1., 0.])
        point = view.project_row(item, row, 923, True)
        self.assertEqual(point[16:22], [2]*6)
        self.assertEqual([x[4:] for x in point[22:25]], [[5, 1.25], [4, 1.25], [2, None]])
        for i in (0, 1):
            item["rate_backup"][i][4] ^= 1
            with self.assertRaises(ValueError):
                view.project_row(item, row, 923, True)
            item["rate_backup"][i][4] ^= 1
        with self.assertRaises(ValueError):
            view.project_row(item, row, 923, False)

    def test_compatibility_and_blocked_lane(self):
        # Only lanes 1 and 2 agree within 250 N. Lane 2 is blocked.
        item, row = frame(936, winners=(3,)*10, proposals=((3500.,)*6, BASE, BASE))
        for end in item["end"]:
            end[8] = 4
        point = view.project_row(item, row, 936, False, True)
        self.assertEqual(point[-2:], [4, 4])
        self.assertEqual(point[16:22], [3]*6)
        self.assertNotIn(item["wire"][1], json.dumps(point))
        item["end"][1][8] = 0
        with self.assertRaises(ValueError):
            view.project_row(item, row, 936, False, True)

    def test_rate_states_and_invalid_fields(self):
        invalid = [0, 0, 0, 0, 0, 0, 0, 0., 0.]
        self.assertEqual(view.backup(invalid, -1, 2), [1, None])
        for index, code in ((5, 6), (6, 7)):
            pulse = list(invalid)
            pulse[index] = 1
            self.assertEqual(view.backup(pulse, 0, 2), [code, None])
        for index, value in ((0, True), (1, -1), (2, 1601), (3, 1), (4, 1), (5, 2),
                             (7, float("nan")), (8, 1e-15)):
            bad = list(invalid)
            bad[index] = value
            with self.assertRaises(ValueError):
                view.backup(bad, -1, 2)


class RecoveryPage(unittest.TestCase):
    def test_standard_and_full_use_same_reviewed_traces(self):
        with patch.object(view, "project", side_effect=copy_plot):
            for full, count in ((False, 62), (True, 290)):
                vectors = cases.select(full=full)
                body = view.payload(display_report(vectors), vectors, Path("unused"))
                matrix, frames = json.loads(body)
                self.assertEqual(len(matrix), count)
                self.assertEqual(len(frames), 62)
                self.assertEqual(set(frames), view.NAMES)
                self.assertEqual(frames["recover-rates-rate"], [[0]])
                self.assertNotIn("opaque", body)
                self.assertNotIn("unused", body)
                self.assertEqual(sum(r["terminal"] == "NUMERIC" for r in matrix), 6 if full else 2)

    def test_wrong_selection_matrix_and_prefix(self):
        vectors = cases.select()
        source = display_report(vectors)
        for subset in (vectors[:-1], list(reversed(vectors)), vectors+[vectors[0]]):
            with self.assertRaises(ValueError):
                view.selection(subset)
        for invalid in (source.replace(b"attempts", b"extra", 1), source.replace(b"one-slow", b"other", 1),
                        source.replace(b"GROUND", b"file:///private", 1), source+b"\n"):
            with self.assertRaises(ValueError):
                view.payload(invalid, vectors, Path("unused"))

        def changed(folder, v, start, prefixes):
            result = copy_plot(folder, v, start, prefixes)
            if v.name in view.PAIR:
                prefixes[v.name] = v.name, prefixes[v.name][1]
            return result

        with patch.object(view, "project", side_effect=changed):
            with self.assertRaisesRegex(ValueError, "sender comparison"):
                view.payload(source, vectors, Path("unused"))

    def test_offline_page_and_exact_csp(self):
        text = view.render("[[],{}]").decode()
        self.assertIn('<meta name="opentriplex-output" content="local-recovery">', text)
        self.assertIn("connect-src 'none'", text)
        for tag in ("style", "script"):
            block, = re.findall(f"<{tag}>(.*?)</{tag}>", text, re.S)
            self.assertIn(f"{tag}-src 'sha256-{view.digest(block)}'", text)
        for fragment in ("http:", "https:", "/*RECOVERY*/", "innerHTML", "fetch(", "localStorage",
                         "trace.jsonl", "summary.csv", "receipt.json", "file:///"):
            self.assertNotIn(fragment, text)
        for dirty in ('["</script>"]', '["file:///x"]', "alert(1)", "[1;2]", "[window.location]",
                      "[[],NaN]", "[[],{}]\n"):
            with self.assertRaises(ValueError):
                view.render(dirty)

    def test_destination(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run, build = root / "run", root / "build"
            run.mkdir()
            build.mkdir()
            vectors = cases.select()
            dest = root / "review.html"
            view.destination(dest, run, build, vectors)
            dest.write_text("preserve", encoding="ascii")
            for path in (dest, run / "a.html", build / "a.html", root / "a.txt",
                         root / "missing" / "a.html", view.HERE / "out.html"):
                with self.assertRaises(ValueError):
                    view.destination(path, run, build, vectors)
            self.assertEqual(dest.read_text(encoding="ascii"), "preserve")

    def test_projection_digests(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            item, row = frame()
            v = cases.select()[0]
            v.case["expect"]["attempts"] = 1
            receipt = dict(id=v.name, schema="opentriplex-distributed-receipt-1", passed=True,
                           layer="host-process-sil")
            csvfile = io.StringIO()
            writer = csv.DictWriter(csvfile, fieldnames=list(row))
            writer.writeheader()
            writer.writerow(row)
            for file, content in (("summary.csv", csvfile.getvalue().encode("ascii")),
                                  ("scenario.json", v.source),
                                  ("trace.jsonl", (json.dumps(item)+"\n").encode("ascii"))):
                (root / file).write_bytes(content)
                receipt[file.split(".")[0]+"_sha256"] = hashlib.sha256(content).hexdigest()
            (root / "receipt.json").write_text(json.dumps(receipt), encoding="ascii")
            self.assertEqual(len(view.project(root, v, 0, {})), 1)
            for file in ("trace.jsonl", "scenario.json", "summary.csv"):
                path = root / file
                raw = path.read_bytes()
                path.write_bytes(raw+b" ")
                with self.assertRaises(ValueError):
                    view.project(root, v, 0, {})
                path.write_bytes(raw)


if __name__ == "__main__":
    unittest.main()
