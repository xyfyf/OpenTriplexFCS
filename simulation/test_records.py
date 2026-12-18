# SPDX-License-Identifier: GPL-3.0-or-later
"""Local-only checks of distributed evidence layouts."""
import errno
import os
from pathlib import Path
import stat
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

if __package__:
    from . import records
else:
    import records


class Layout(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.home = Path(temp.name).resolve()
        self.root = self.home / "run"
        self.case = self.root / "case"
        self.case.mkdir(parents=True)
        for name in records.FILES:
            (self.case / name).write_bytes(b"fixture")

    def test_snapshot_tracks_edits_but_ignores_unselected_files(self):
        baseline = records.validate_run(self.root, ("case",))
        (self.case / "unused").write_bytes(b"ignored")
        self.assertEqual(records.validate_run(self.root, ("case",)), baseline)
        (self.case / "trace.jsonl").write_bytes(b"replaced")
        self.assertNotEqual(records.validate_run(self.root, ("case",)), baseline)

    def test_fixed_names_and_bounded_regular_files(self):
        for name in ("../case", "/case", "c:case", "case/other", "", "."):
            with self.subTest(name=name), self.assertRaises(ValueError):
                records.validate_run(self.root, [name])
        with self.assertRaises(ValueError):
            records.validate_case(self.case, ("../unused",))
        scenario = self.case / "scenario.json"
        scenario.write_bytes(b"x" * 131073)
        with self.assertRaisesRegex(ValueError, "oversized"):
            records.validate_case(self.case)
        scenario.unlink()
        scenario.mkdir()
        with self.assertRaisesRegex(ValueError, "unsafe"):
            records.validate_run(self.root, ("case",))

    def test_windows_reparse_points_rejected_even_with_regular_mode(self):
        original = Path.lstat
        for target in (self.root, self.case, self.case / "summary.csv"):
            def fake_lstat(path):
                info = original(path)
                if path == target:
                    return SimpleNamespace(st_mode=info.st_mode,
                                           st_file_attributes=stat.FILE_ATTRIBUTE_REPARSE_POINT)
                return info

            with self.subTest(name=target.name), patch.object(Path, "lstat", fake_lstat), \
                    self.assertRaisesRegex(ValueError, "unsafe"):
                records.validate_run(self.root, ("case",))

    @unittest.skipIf(os.name == "nt", "POSIX links")
    def test_root_case_parent_and_file_links(self):
        alias = self.home / "alias"
        alias.symlink_to(self.root, target_is_directory=True)
        with self.assertRaisesRegex(ValueError, "unsafe"):
            records.validate_run(alias, ("case",))
        with self.assertRaisesRegex(ValueError, "unsafe"):
            records.validate_case(alias / "case")
        (self.root / "other").symlink_to(self.case, target_is_directory=True)
        with self.assertRaisesRegex(ValueError, "unsafe"):
            records.validate_run(self.root, ("other",))
        trace = self.case / "trace.jsonl"
        trace.unlink()
        trace.symlink_to(self.case / "receipt.json")
        with self.assertRaisesRegex(ValueError, "unsafe"):
            records.validate_run(self.root, ("case",))

    def test_fifo_refused_before_open(self):
        trace = self.case / "trace.jsonl"
        trace.unlink()
        if hasattr(os, "mkfifo"):
            try:
                os.mkfifo(trace)
            except OSError as error:
                if error.errno != errno.ENOTSUP:
                    raise
            else:
                with self.assertRaisesRegex(ValueError, "unsafe"):
                    records.validate_case(self.case)
                return
        # Windows and some WSL mounts cannot create a named FIFO. Exercise
        # the same stat check with an anonymous pipe's actual file type.
        reader, writer = os.pipe()
        self.addCleanup(os.close, reader)
        self.addCleanup(os.close, writer)
        with patch.object(Path, "lstat", return_value=os.fstat(reader)), \
                self.assertRaisesRegex(ValueError, "unsafe"):
            records._check(trace, False)


if __name__ == "__main__":
    unittest.main()
