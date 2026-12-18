# SPDX-License-Identifier: GPL-3.0-or-later
"""Check both QR baselines and reject any additional plot change."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import transition12 as migration


class Transition(unittest.TestCase):
    def setUp(self):
        self.files = tempfile.TemporaryDirectory()
        self.addCleanup(self.files.cleanup)
        self.root = Path(self.files.name)
        self.base = self.root / "legacy"
        with redirect_stdout(io.StringIO()):
            migration.reference(self.base, scaled=False)

    def test_original_and_scaled_cannot_be_interchanged(self):
        current = self.root / "scaled"
        with redirect_stdout(io.StringIO()):
            migration.reference(current)
        for folder, summary, series in ((self.base, migration.GCC_AFTER, migration.SERIES_AFTER),
                                        (current, migration.QR_TILT, migration.QR_SERIES)):
            self.assertEqual(migration.ev.digest(folder / "tilt.csv"), summary)
            self.assertEqual(migration.ev.digest(folder / "series.json"), series)
        with self.assertRaisesRegex(ValueError, "pre-QR"):
            migration.apply_qr(current)
        with redirect_stdout(io.StringIO()), self.assertRaisesRegex(ValueError, "series.json"):
            migration.compare11.compare(self.base, current)

    def test_changed_historical_trace(self):
        path = self.base / "series.json"
        raw = json.loads(path.read_bytes())
        raw["flight"]["rating-actual"][255][10] = 0.
        path.write_text(json.dumps(raw, separators=(",", ":"))+"\n", encoding="ascii", newline="\n")
        with self.assertRaisesRegex(ValueError, "pre-QR"):
            migration.apply_qr(self.base)

    def test_changed_review_table(self):
        path = self.root / "qr-changes.csv"
        path.write_bytes((migration.DATA / path.name).read_bytes() + b"\n")
        with patch.object(migration, "DATA", self.root), self.assertRaisesRegex(ValueError, "table"):
            migration.apply_qr(self.base)

    def test_unknown_coordinate_or_discrete_field(self):
        # Recompute a temporary table digest to reach the semantic checks.
        path = self.root / "qr-changes.csv"
        raw = (migration.DATA / path.name).read_bytes()
        for old, new in ((b"23500,cross_m", b"23400,cross_m"), (b"final_h", b"rejected"),
                         (b"-9e-05", b"-8e-05"), (b"12.0004691", b"12.0004692")):
            with self.subTest(change=new):
                self.assertIn(old, raw)
                path.write_bytes(raw.replace(old, new, 1))
                with patch.object(migration, "DATA", self.root), \
                        patch.object(migration, "QR_CHANGES", migration.ev.digest(path)), \
                        self.assertRaises(ValueError):
                    migration.apply_qr(self.base)

    def test_raw_values_even_when_a_plot_rounds_them_away(self):
        trace = "frame,cross_m,north_m\n23500,-0.0000949,3223.700912\n26800,-0.0028539,3224.004186\n"
        result = subprocess.CompletedProcess([], 0, trace, "TILT outcome=TRACK frames=27600 code=OK")
        with patch.object(migration.subprocess, "run", return_value=result), redirect_stdout(io.StringIO()):
            migration.check_rating(Path(__file__), True)
            for data in (trace.replace("004186", "004187"), trace.replace("23500", "23501"),
                         trace+"23500,-0.0000949,3223.700912\n", trace.replace("949", "950")):
                result.stdout = data
                with self.assertRaisesRegex(ValueError, "printed value"):
                    migration.check_rating(Path(__file__), True)


if __name__ == "__main__":
    unittest.main()
