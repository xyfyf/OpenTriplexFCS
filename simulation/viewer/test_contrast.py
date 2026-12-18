# SPDX-License-Identifier: GPL-3.0-or-later
"""Fixed public comparisons. Inputs are prechecked, never embedded as text."""
import re
import unittest

if __package__:
    from . import contrast
else:
    import contrast


class Contrast(unittest.TestCase):
    def setUp(self):
        self.name = contrast.CASES[0]
        self.rows = [[0] * 33 for _ in range(1000)]
        for k, row in enumerate(self.rows):
            row[0] = k * .001
            row[9] = row[29] = 7
        self.data = [contrast.build.PUBLIC.index(self.name), 0, self.rows]

    def test_numeric_projection_only(self):
        self.rows[100][28] = 7
        self.rows[100][10] = "omitted-endpoint"
        projection = contrast.project(self.name, self.data)
        self.assertEqual(projection[100], [.1, 7, 0, 0, 0, 0, 7, 7, 0, 0, 0])
        self.assertEqual(len(contrast.CASES), len(set(contrast.CASES)))
        self.assertEqual(len(contrast.CASES), 14)
        html = contrast.render({key: projection * (contrast.FRAMES[key] // len(projection))
                                for key in contrast.CASES})
        self.assertIn('content="local-comparison"', html)
        self.assertNotRegex(html, r"(?i)https?://|\bsrc=|fetch\(|innerHTML|eval\(")
        for marker in ("omitted-endpoint", "/*NAMES*/", "/*SERIES*/", "@JS@", "@CSS@"):
            self.assertNotIn(marker, html)
        for kind in ("script", "style"):
            contents = re.findall(f"<{kind}>(.*?)</{kind}>", html, re.S)
            self.assertEqual(len(contents), 1)
            self.assertIn(f"{kind}-src 'sha256-{contrast.build.digest(contents[0])}'", html)

    def test_mismatched_projection(self):
        for bad in (["unknown", 0, self.rows], [self.data[0], 1, self.rows],
                    [self.data[0], 0, self.rows[1:]]):
            with self.assertRaises(ValueError):
                contrast.project(self.name, bad)
        for index, value in ((9, 0), (9, 8), (30, "<script>"), (24, False), (0, float("nan"))):
            old = self.rows[88][index]
            self.rows[88][index] = value
            with self.subTest(index=index), self.assertRaises(ValueError):
                contrast.project(self.name, self.data)
            self.rows[88][index] = old

    def test_missing_case_or_tampered_payload(self):
        projection = contrast.project(self.name, self.data)
        entries = {key: projection * (contrast.FRAMES[key] // len(projection))
                   for key in contrast.CASES[1:]}
        with self.assertRaises(ValueError):
            contrast.render(entries)
        entries[self.name] = projection
        with self.assertRaises(ValueError):
            contrast.render(dict(entries, **{"stepped-reference": projection}))
        projection[0][0] = "</script>"
        with self.assertRaises(ValueError):
            contrast.render(entries)

    def test_long_comparison_is_not_truncated(self):
        name = "successive-faults"
        inputs = [contrast.build.PUBLIC.index(name), 0, self.rows * 3]
        self.assertEqual(len(contrast.project(name, inputs)), 3000)
        inputs[2] = self.rows
        with self.assertRaises(ValueError):
            contrast.project(name, inputs)


if __name__ == "__main__":
    unittest.main()
