# SPDX-License-Identifier: GPL-3.0-or-later
"""Source selection, intervention counts and station response checks."""
from collections import Counter
from copy import deepcopy
import csv
import json
from pathlib import Path
import unittest
from unittest.mock import patch

import recovery_cases as cases
import recovery_metrics as metrics
from test_metrics import sample


class Configuration(unittest.TestCase):
    def test_coverage_and_canonical_inputs(self):
        for full, n, attempts, statuses in ((False, 62, 119083, (45, 15, 2)),
                                            (True, 290, 679565, (222, 62, 6))):
            vectors = cases.select(full=full)
            self.assertEqual(len(vectors), n)
            self.assertEqual(sum(x.case["expect"]["attempts"] for x in vectors), attempts)
            self.assertEqual(Counter(x.case["expect"]["status"] for x in vectors),
                             dict(zip(("GROUND", "HORIZON", "NUMERIC"), statuses)))
            for x in vectors:
                self.assertEqual(cases.load(x.source), x.case)
                self.assertEqual(x.source, (json.dumps(json.loads(x.source),
                                                      sort_keys=True, indent=2)+"\n").encode("ascii"))
        self.assertEqual(len(metrics.FIELDS), len(set(metrics.FIELDS)))
        self.assertEqual(len(metrics.FIELDS), 94)
        self.assertEqual(len(cases.select(family="response")), 120)
        self.assertEqual({x.family for x in vectors}, set(cases.FAMILIES))

    def test_controlled_interventions(self):
        for group in cases.groups():
            with self.subTest(group=group.name):
                stimuli = []
                for mode in group.modes:
                    obj = cases.load(group.source(mode, "HORIZON", group.inputs["frames"]))
                    self.assertEqual((obj.pop("evidence_policy"), obj.pop("rate_backup")),
                                     cases.MODES[mode])
                    del obj["id"]
                    stimuli.append(obj)
                self.assertTrue(len(stimuli) >= 2 and all(c == stimuli[0] for c in stimuli))
        self.assertEqual([v.name for v in cases.select(names=("common-rate", "one-fast-base"))],
                         ["one-fast-base", "common-rate"])

    def test_no_learning_from_report(self):
        tests = cases.catalog()
        with (cases.HERE / "recovery_expected.csv").open(encoding="ascii", newline="") as stream:
            r = csv.reader(stream)
            next(r)
            row = next(r)
        for key, value in (("id", "../file"), ("terminal", "missing"), ("attempts", "05"),
                           ("lane1_confirm_frame", row[2]), ("wrong_lane_frames", "5000"),
                           ("held_frames", "99999"), ("limits_frames", "-1"),
                           ("rate_used_lane_frames", "1"), ("allocation_limited_frames", "0.0")):
            damaged = row.copy()
            damaged[cases.HEADER.index(key)] = value
            with self.subTest(field=key), self.assertRaises(ValueError):
                cases.compile_row(damaged, tests)
        for options in (dict(full=True, family="rates"), dict(family="unknown"),
                        dict(names=["../x"]), dict(names=["common-rate"]*2)):
            with self.assertRaises(ValueError):
                cases.select(**options)

    def test_output_regression_is_mandatory(self):
        v, = cases.select(names=["common-base"])
        values = dict.fromkeys(metrics.metrics.FIELDS, 0)
        values.update(v.expected)
        with patch.object(metrics.metrics, "measure", return_value=values):
            self.assertIn(b"common-base", metrics.extract([v], Path()))
            for name in ("peak_request_step_n", "switch_over_800_n_station_frames", "limits_frames",
                         "held_frames", "lane0_confirm_frame"):
                with self.subTest(key=name), patch.dict(values, {name: 9999}), self.assertRaises(ValueError):
                    metrics.extract([v], Path())


class Evidence(unittest.TestCase):
    def test_capped_demand_is_not_lost_thrust(self):
        cap = dict(kind="station-cap", stations=8, start=1, end=3, thrust_n=3500)
        case = dict(events=[cap], latch_us=3500, rate_backup=False)
        for bad in ([cap, cap], [dict(cap, stations=3)]):
            with self.assertRaises(ValueError):
                metrics.Collector(dict(case, events=bad))
        observation = metrics.Collector(case)
        request = (4000.,)*6
        for k in range(6):
            item, row = sample(k, diagnosis=(8, 8, 1) if k >= 2 else (0,)*3)
            item["command"][3] = 0. if k >= 1 else 4000.
            observation(item, row, None, request)
            request = item["command"]
        self.assertEqual(observation.counts["derated_steps"], 1)
        self.assertEqual(observation.counts["first_zero"], 1)
        self.assertEqual(observation.counts["first_post_clear_zero"], 3)
        self.assertEqual(observation.counts["post_clear_zero_frames"], 3)
        self.assertEqual(observation.counts["post_clear_active_lane_frames"], 6)
        self.assertEqual(observation.counts["wrong_lane_frames"], 4)
        fresh = metrics.Collector(dict(case, latch_us=0))
        item, row = sample(1)
        item["command"][3] = 0.
        fresh(item, row, None, (4000.,)*6)
        self.assertEqual(fresh.counts["derated_steps"], 0)
        item["command"][3] = 4000.
        item["plant"][1] = 3
        fresh(item, row, None, (4000.,)*6)
        self.assertEqual(fresh.counts["derated_steps"], 0)

    def test_ready_published_and_selected_are_distinct(self):
        case = dict(rate_backup=True, events=[dict(kind="station-loss", stations=1, start=1, end=8)])
        observation = metrics.Collector(case)
        row = dict(held=0, limits=0)
        for k in range(1, 8):
            item, _ = sample(k, diagnosis=(1, 1, 1) if k >= 3 else (0, 0, 0))
            item.update(rate_backup=[[1, 40, k+2, 1, int(lane == 1 and k >= 3), 0, 0, .4, .5]
                                     for lane in range(3)], height_source=[0, 2, 0])
            if k > 4:
                item["end"][0][3] = 1
            previous = [k]+[0.]*7+[.75]
            item["plant"][8] = 12.
            observation(item, dict(row, held=int(k in (2, 3, 4, 7))), previous, None)
        counts = observation.counts
        self.assertEqual([counts[key] for key in ("first_ready", "first_rate_use", "rate_ready_lane_frames",
                         "rate_used_lane_frames", "rate_used_frames", "rate_selected_frames",
                         "max_hold_frames", "peak_rate_error_mps")], [1, 3, 21, 5, 5, 3, 3, .25])
        for bad in (None, False, True, "1", 2, 0):
            changed = deepcopy(item)
            changed["rate_backup"][1][4] = bad
            with self.subTest(value=bad), self.assertRaises(ValueError):
                metrics.Collector(case)(changed, row, previous, None)
        del item["rate_backup"]
        with self.assertRaises(ValueError):
            metrics.Collector(case)(item, row, previous, None)


if __name__ == "__main__":
    unittest.main()
