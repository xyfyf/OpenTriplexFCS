# SPDX-License-Identifier: GPL-3.0-or-later
"""Check experiment alignment, independent reduction and report input isolation."""
import unittest

import compare
import report
import transition


def sample(pid=False):
    rows = []
    for k in range(compare.TICKS):
        row = dict.fromkeys(report.COMMON, "0")
        row.update(dict.fromkeys(report.TERMS, "0" if pid else ""))
        row.update(frame=str(k), time_s=str((k+1)*compare.DT), votes="7",
                   angle_deg="1", disturbance_nm="480" if 400 <= k < 2400 else "0")
        rows.append(row)
    return rows


class ExperimentTests(unittest.TestCase):
    def test_transition_pairs(self):
        trial = dict(id="aft", arguments="loss2 --onset 87", group="loss",
                     outcome="FORWARD", code="OK", frames="27600", rejected="0",
                     limited="0", max_h_error=".2", max_v_error=".3",
                     max_cross=".1", withheld_mps="0", kwh="35")
        stop = dict(trial, outcome="STOP", code="LIMIT", frames="18100")
        pair, = transition.differences([trial], [stop])
        self.assertEqual((pair["new_stop"], pair["changed_outcome"], pair["matched_duration"]),
                         (1, 1, 0))
        for key in ("id", "arguments", "group"):
            with self.assertRaises(ValueError):
                transition.differences([trial], [dict(trial, **{key: "wrong"})])
        with self.assertRaises(ValueError):
            transition.differences([trial, trial], [trial, trial])
        with self.assertRaises(ValueError):
            transition.differences([trial], [])

    def test_bad_csv(self):
        for text in ("a,a\n1,2", "a,b\n1,NaN", "a,b\n1", "a\n1,2", "a\n1\n2"):
            with self.assertRaises(ValueError):
                compare.parse(text, 1)

    def test_trace(self):
        score = dict(scenario="roll_pos", controller="PID", disturbed_frames="2000",
                     clipped="0", i_blocked="0", switches="0", loaded_iae_deg_s="10",
                     recovery_iae_deg_s="10", rms_20_22_deg="1", peak_deg="1",
                     max_moment_step_nm="0", allocation_deficit_nm="0", model_lag_nm="0")
        rows = sample(True)
        compare.check_trace(rows, score)
        for key, value in (("time_s", "1.0"), ("disturbance_nm", "0"), ("i_rad_s2", "-.2"),
                           ("allocated_nm", "0.1"), ("lane", "1"), ("votes", "6"),
                           ("plant_nm", "0.1"), ("demand_nm", "990"), ("i_blocked", "1")):
            with self.subTest(key=key):
                old = rows[500][key]
                rows[500][key] = value
                with self.assertRaises(ValueError):
                    compare.check_trace(rows, score)
                rows[500][key] = old

    def test_html(self):
        self.assertEqual(report.CASES, compare.CASES)
        rows = sample()
        rows[1]["extra"] = "</script><script>breach</script>"
        pid = sample(True)
        traces = {n: {"P": rows, "PID": pid} for n in report.CASES}
        html = report.render(traces)
        self.assertNotIn("breach", html)
        self.assertIn("Content-Security-Policy", html)
        self.assertNotIn("/*TRACES*/", html)
        self.assertNotIn("https://", html)
        for field, value in (("disturbance_nm", "-1"), ("lane", "4"), ("votes", "0"),
                             ("time_s", "nan"), ("p_rad_s2", "inf"), ("plant_nm", "</script>")):
            with self.subTest(field=field):
                old = pid[40][field]
                pid[40][field] = value
                with self.assertRaises(ValueError):
                    report.render(traces)
                pid[40][field] = old


if __name__ == "__main__":
    unittest.main()
