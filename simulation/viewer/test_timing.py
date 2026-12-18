# SPDX-License-Identifier: GPL-3.0-or-later
"""Local timing page. No external assets, raw records, identifiers or executable inputs."""
import copy
import hashlib
import json
from pathlib import Path
import re
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import timing
else:
    import timing

build = timing.build


def example():
    display = [0.] * 33
    display[10] = display[14] = 7 | 7 << 3 | 7 << 6 | 1 << 9
    display[31] = .1
    item = {"frame": 0, "plant": [1] + [0.] * 38, "command": [0.] * 16,
            "end": [[7, 7, 7, 1, 0, 0, 0, 0, 0, 0, 1, 1, 1, 0., 0.] for _ in range(10)],
            "pending": 0}
    item["command"][4] = item["end"][4][13] = 1001.
    item["plant"][19 + 4] = 998.
    row = {"frame": "0", "pending": "0", "new_boot4": "0", "late": "0", "revalidated": "0"}
    return item, row, display


class Timing(unittest.TestCase):
    def test_projection(self):
        item, row, display = example()
        self.assertEqual(timing.sample(item, row, display, 0, 4),
                         [7, 7, 7, 0, 0, 0, 0, 0, .1, 1001., 998.])
        item["plant"][19] = 55.
        display[6], display[20], display[21] = 1023, 2, 1
        self.assertEqual(timing.sample(item, row, display, 0, 0), [0., 0., 0., 55., 1, 1, 1])
        for field, index, wrong in (("command", 4, 1000.), ("plant", 23, float("nan")),
                                    ("plant", 23, 7001.), ("plant", 5, 2.), ("plant", 8, .03)):
            bad = copy.deepcopy(item)
            bad[field][index] = wrong
            with self.subTest(field=field), self.assertRaises(ValueError):
                timing.sample(bad, row, display, 0, 4)
        for key in row:
            bad = dict(row)
            bad[key] = "1"
            with self.subTest(key=key), self.assertRaises(ValueError):
                timing.sample(item, bad, display, 0, 4)
        for slot, wrong in ((0, 3), (3, 2), (5, 1), (6, -1), (7, 8), (9, True), (13, 12.)):
            bad = copy.deepcopy(item)
            bad["end"][4][slot] = wrong
            with self.subTest(slot=slot), self.assertRaises(ValueError):
                timing.sample(bad, row, display, 0, 4)

    def test_changed_trace_or_source(self):
        name = timing.CASES[0]
        with tempfile.TemporaryDirectory() as tmp, patch.object(timing, "LENGTHS", (1,)):
            folder = Path(tmp)
            item, row, display = example()
            case = (build.HERE.parent / "distributed" / "cases" / (name + ".json")).read_bytes()
            summary = (",".join(row) + "\n" + ",".join(row.values()) + "\n").encode()
            trace = json.dumps(item).encode()
            receipt = dict(scenario_sha256=hashlib.sha256(case).hexdigest(),
                           summary_sha256=hashlib.sha256(summary).hexdigest(),
                           trace_sha256=hashlib.sha256(trace).hexdigest())
            files = {"scenario.json": case, "summary.csv": summary,
                     "trace.jsonl": trace, "receipt.json": json.dumps(receipt).encode()}
            for file, content in files.items():
                (folder / file).write_bytes(content)
            data = [build.PUBLIC.index(name), 0, [display]]
            self.assertEqual(len(timing.project(folder, name, data)), 1)
            for file in ("scenario.json", "summary.csv", "trace.jsonl"):
                (folder / file).write_bytes(files[file] + b" ")
                with self.subTest(file=file), self.assertRaises(ValueError):
                    timing.project(folder, name, data)
                (folder / file).write_bytes(files[file])

    def test_complete_public_runs(self):
        data = {}
        for name, size in zip(timing.CASES, timing.LENGTHS, strict=True):
            path = build.HERE.parent / "distributed" / "cases" / (name + ".json")
            case = build.load(path.read_bytes())
            self.assertEqual(size, case["expect"]["attempts"])
            self.assertEqual(case.get("latch_us", 0),
                             3400 if name in timing.CUTOFF else 3500 if "latched" in name else 0)
            data[name] = [[0.] * (11 if name in timing.CUTOFF else 7) for _ in range(size)]
            if name in timing.LOSS:
                data[name][-1][0] = -.751
        html = timing.render(data)
        self.assertNotIn("http:", html)
        self.assertNotIn("https:", html)
        self.assertNotIn("/*SERIES*/", html)
        self.assertIn("connect-src 'none'", html)
        self.assertIn("local-timing", html)
        for tag in ("script", "style"):
            body = re.search("<" + tag + ">(.*?)</" + tag + ">", html, re.DOTALL)[1]
            self.assertIn("sha256-" + build.digest(body), html)
        name = timing.LOSS[-1]
        for bad in ("</script>", float("inf"), False):
            data[name][0][2] = bad
            with self.assertRaises(ValueError):
                timing.render(data)
        data[name][0][2] = 0.
        data[name][-1][0] = 0.
        with self.assertRaises(ValueError):
            timing.render(data)
        del data[name]
        with self.assertRaises(ValueError):
            timing.render(data)


if __name__ == "__main__":
    unittest.main()
