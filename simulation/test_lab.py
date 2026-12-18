# SPDX-License-Identifier: GPL-3.0-or-later
"""Test the public lab index, output boundaries and verification order."""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest
from unittest import mock

if __package__:
    from . import lab
else:
    import lab


class Lab(unittest.TestCase):
    def entries(self, full):
        return {item[0]: ("HORIZON", 12) for _, _, cases in lab.selection(full) for item in cases}

    def test_navigation(self):
        for full in (False, True):
            entries = self.entries(full)
            for language in ("zh-CN", "en"):
                html = lab.catalog(entries, full, language)
                found = re.findall(r'href="([a-z0-9-]+)\.html#' + language + '"', html)
                self.assertEqual(sorted(found), sorted(entries))
                self.assertIn(f'lang="{language}"', html)
                self.assertIn(f'<strong>{len(entries)}</strong>', html)
                self.assertIn('<meta name="opentriplex-output" content="local-lab">', html)
                self.assertNotIn("https:", html)
                self.assertNotIn("<script", html)
                self.assertNotIn(str(lab.ROOT), html)
                self.assertIn("HORIZON", html)
                self.assertEqual("conversion-feedforward" in found, full)

    def test_case_labels(self):
        selected = self.entries(True)
        self.assertEqual(set(selected), set(lab.viewer.PUBLIC))
        for name in selected:
            group = "missions" if name.startswith("conversion") else "cases"
            self.assertTrue((lab.HERE / "distributed" / group / (name + ".json")).is_file())

    def test_untrusted_text(self):
        for value in (("HORIZON", True), ("test", 1), ("GROUND", "<img>"), ("NUMERIC", 0)):
            entries = self.entries(True)
            entries["station-split"] = value
            with self.assertRaises(ValueError):
                lab.catalog(entries, True, "zh-CN")

    def test_no_overwrite_or_nested_outputs(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp).resolve()
            for dest in (folder, lab.ROOT / "temp-lab", folder / "reports"):
                with self.assertRaises(ValueError):
                    lab.lab(dest, build=folder, existing=folder)
            self.assertFalse(any(folder.iterdir()))

    def test_failure_keeps_index_closed(self):
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(lab, "command") as invoke:
            invoke.side_effect = subprocess.CalledProcessError(1, "simulation")
            folder = Path(tmp)
            with self.assertRaises(subprocess.CalledProcessError):
                lab.lab(folder / "out", build=folder)
            self.assertFalse((folder / "out" / "review").exists())

    def test_existing_run_requires_build(self):
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(lab, "command") as invoke:
            root = Path(tmp)
            with self.assertRaises(ValueError):
                lab.lab(root / "out", existing=root / "data")
            invoke.assert_not_called()

    def test_full_replay_checks_before_rendering(self):
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(lab, "command") as run, \
                mock.patch.object(lab, "write_pages") as pages:
            root = Path(tmp).resolve()
            lab.lab(root / "out", build=root, existing=root / "data", full=True)
            self.assertEqual(run.call_count, 3)
            self.assertIn("--verify", run.call_args_list[0].args)
            self.assertNotIn("--out", run.call_args_list[0].args)
            self.assertIn("--full", run.call_args_list[1].args)
            self.assertIn("--review", run.call_args_list[2].args)
            pages.assert_called_once_with(root / "data", root / "out" / "review", True)


if __name__ == "__main__":
    unittest.main()
