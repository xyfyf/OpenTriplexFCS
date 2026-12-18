# SPDX-License-Identifier: GPL-3.0-or-later
"""Check the transition plan, observation contract and evidence links offline."""
import csv
from pathlib import Path
import re
import unittest

import reentry11 as spec

ROOT = Path(__file__).resolve().parents[2]


class ReentryTest(unittest.TestCase):
    def test_complete_plan(self):
        cases = list(spec.plan())
        self.assertEqual(len(cases), 1064)
        self.assertEqual(len(set(cases)), len(cases))
        self.assertEqual(len(spec.TABLE), 25)
        for site in (*spec.CONTROLS, *spec.TABLE):
            selected = [case for case in cases if case[-1] == site]
            frames = {0} if site in spec.CONTROLS else {0, 1} if site in spec.WAITS else {0, 1, 2}
            clocks = {"checked"} if site.startswith("tap-") else {"single", "checked"}
            self.assertEqual({case[4] for case in selected}, frames)
            self.assertEqual({case[3] for case in selected}, clocks)
            self.assertEqual(len(selected), 8*len(frames)*len(clocks))

    def test_bad_observations(self):
        case = ("integrity178", "tilt", "warm", "single", 2, "commit-after")
        valid = "178,1,18,0,2,3,3,3,0,1,1,0,12,0,0"
        self.assertEqual(spec.verify(case, valid+"\n"), valid)
        for j, field in enumerate(spec.FIELDS):
            cells = valid.split(",")
            cells[j] = str(int(cells[j])+1)
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, "unexpected "+field):
                spec.verify(case, ",".join(cells)+"\n")
        for text in ("", valid, valid+"\n\n", valid+",0\n", (valid+"\n")*2):
            with self.assertRaises(ValueError):
                spec.verify(case, text)

    def test_original_counterexamples(self):
        for event, row in [
            ("prepare-before", "653,1,18,0,0,0,0,0,1,0,1,0,2,2,2"),
            ("wait", "653,1,18,0,0,1,1,1,0,1,1,0,4,5,5"),
            ("timeout", "653,0,16,0,0,1,1,1,0,1,1,0,4,5,5"),
            ("report-fail", "653,1,15,0,0,1,1,0,1,0,1,1,4,4,4"),
        ]:
            case = ("vxworks653", "hover", "cold", "checked", 0, event)
            self.assertEqual(spec.verify(case, row+"\n"), row)

    def test_evidence_boundaries(self):
        def index(name):
            with (ROOT/name).open(encoding="utf-8-sig", newline="") as stream:
                return {row["id"]: row for row in csv.DictReader(stream)}

        requirements = index("runtime/trace.csv")
        gates = index("assurance/gates.csv")
        physical = index("assurance/hil_cases.csv")
        studies = (("F04", ("SW-05", "SYS-07"), ("A06", "A07"), "H03"),
                   ("F06", ("HW-15", "SW-04"), ("A09",), "H09"))
        for lang in ("", ".zh-CN"):
            folder = ROOT/"assurance/simulation"
            text = (folder/f"Interfaces{lang}.md").read_text(encoding="utf-8")
            for path in re.findall(r"\]\(([^)]+)\)", text):
                if not path.startswith("https://"):
                    target = (folder/path).resolve()
                    self.assertTrue(target.is_relative_to(ROOT) and target.is_file(), path)
            for hazard, related, reviews, trial in studies:
                for key in (hazard, *related, *reviews, trial):
                    self.assertIn(key, text)
                for key in related:
                    self.assertEqual(requirements[key]["status"], "OPEN")
                for key in reviews:
                    self.assertIn(hazard, gates[key]["hazards"].split())
                    self.assertIn(key, physical[trial]["gate_ids"].split())
                    self.assertEqual(gates[key]["status"], "OPEN")
                self.assertIn(hazard, physical[trial]["hazards"].split())
                self.assertEqual(physical[trial]["execution"], "NOT_RUN")


if __name__ == "__main__":
    unittest.main()
