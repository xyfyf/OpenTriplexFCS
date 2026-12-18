# SPDX-License-Identifier: GPL-3.0-or-later
"""Independent sign, exact arithmetic, counterexample and tampering checks."""
from copy import deepcopy
import csv
from fractions import Fraction as Q
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import authority_check as check, run
else:
    import authority_check as check
    import run


def central_wrench(t):
    a, b, c, d, e, f = t
    return (sum(t), 4*(a-d)+Q(17, 10)*(b-e)+Q(11, 10)*(c-f),
            Q(7, 10)*(a+b+d+e-2*c-2*f), Q(2, 25)*(a-b+c-d+e-f))


class Study(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = run.solve()
        cls.tables = check.review(cls.data)
        cls.cases = cls.data["cases"]
        cls.center = cls.cases["cg0-loss0"]
        cls.stations, cls.centers, cls.weight = check.geometry()

    def test_exact_trim_and_combined_bound(self):
        self.assertEqual(self.center["max_trim_N"]["thrust_N"],
                         [["0", "7000", "3500", "0", "7000", "3500"]])
        # Check the linear identity on the five surviving unit vectors.
        for k in range(1, 6):
            t = tuple(int(i == k) for i in range(6))
            force, roll, pitch, yaw = central_wrench(t)
            self.assertEqual(112*force+60*roll+80*pitch-825*yaw, 336*t[1]-6*t[3])
        for key, burden in (("max_trim_N", 0), ("max_axis_N", 825*174),
                            ("max_box_N", 60*96+80*124+825*174)):
            self.assertEqual(Q(self.center[key]["value"]), Q(336*7000-burden, 112))

    def test_lower_weight_needs_a_witness(self):
        # A smaller force does not automatically preserve a fixed moment.
        # Remove a zero-moment share from each of the six separate solutions.
        force = 2000*Q("9.80665")
        single = self.center["max_axis_N"]
        scale = (Q(single["value"])-force)/6
        self.assertGreater(scale, 0)
        for row, sign in zip(single["thrust_N"], check.AXES):
            t = tuple(Q(x)-k*scale for x, k in zip(row, (0, 2, 1, 0, 2, 1)))
            self.assertTrue(t[0] == 0 and all(0 <= x <= 7000 for x in t))
            self.assertEqual(central_wrench(t), (force, 96*sign[0], 124*sign[1], 174*sign[2]))
        self.assertGreater(112*force+60*96+80*124+825*174, 336*7000)
        self.assertLess(2100*Q("9.80665"), Q(self.center["max_trim_N"]["value"]))
        self.assertGreater(2100*Q("9.80665"), Q(single["value"]))

    def test_higher_rating_does_not_combine_axes(self):
        force = Q("23535.96")
        self.assertLessEqual(Q(self.center["axis_rating_N"]["value"]), 8300)
        self.assertGreater(Q(self.center["box_rating_N"]["value"]), 8300)
        self.assertEqual(112*force+60*96+80*124+825*174-336*8300, Q("6457.52"))
        self.assertGreater(Q(self.center["yaw_neg"]["value"]), Q(1, 50))
        self.assertLess(Q(self.center["box_rad_s2"]["value"]), Q(1, 50))
        self.assertNotIn("box_rad_s2", self.cases["cg2-loss2"])

    def test_reflected_geometry(self):
        for left, right in ((0, 0), (1, 1), (2, 2), (3, 4), (4, 3)):
            for j in range(3):
                a, b = self.cases[f"cg{left}-loss{j}"], self.cases[f"cg{right}-loss{j+3}"]
                for key, proof in a.items():
                    other = key
                    if key.startswith(("roll_", "yaw_")):
                        other = key[:-3] + ("neg" if key.endswith("pos") else "pos")
                    self.assertEqual(proof["value"], b[other]["value"])

    def test_coverage_and_worst_point(self):
        rows = list(csv.DictReader(io.StringIO(self.tables["coverage.csv"].decode("ascii"))))
        self.assertEqual(len(self.cases), 30)
        self.assertEqual(sum(map(len, self.cases.values())), 318)
        self.assertEqual(sum(len(p["thrust_N"]) for c in self.cases.values() for p in c.values()), 1206)
        counts = {Q(r["rating_N"]): tuple(int(r[k]) for k in ("trim", "axis", "box")) for r in rows}
        self.assertEqual(counts[7000], (2, 2, 2))
        self.assertEqual(counts[8300], (24, 20, 18))
        self.assertEqual(counts[9200], (30, 28, 28))
        self.assertEqual(counts[9300], (30, 30, 30))
        limits = {key: Q(c["box_rating_N"]["value"]) for key, c in self.cases.items()}
        peak = max(limits.values())
        self.assertEqual(peak, Q(24279359, 2625))
        self.assertEqual({k for k, v in limits.items() if v == peak}, {"cg2-loss2", "cg2-loss5"})

    def test_reject_bad_separating_planes(self):
        for key, wrong in (("normal", [0, 0, 0, 0]), ("normal", [112, 60, 80, -824]),
                           ("normal", [112, 60, 80, True]), ("binding", [1, 1, 1]),
                           ("binding", [1, 0, 0]), ("value", "19578.3"), ("value", "1e20000")):
            bad = dict(self.center["max_box_N"], **{key: wrong})
            with self.subTest(key=key, wrong=wrong), self.assertRaises(ValueError):
                check.certificate(bad, self.stations, (0, 0), 0, None, 7000, Q(1, 50), check.CORNERS)

    def test_reject_changed_or_missing_corner(self):
        for mutation in ("missing", "duplicate", "failed", "overflow", "change", "partial"):
            proof = deepcopy(self.center["max_box_N"])
            rows = proof["thrust_N"]
            if mutation == "missing":
                rows.pop()
            elif mutation == "duplicate":
                rows[2] = rows[0]
            elif mutation == "failed":
                rows[0][0] = "1"
            elif mutation == "overflow":
                rows[1][1] = "7001"
            elif mutation == "change":
                rows[3][4] = str(Q(rows[3][4]) + Q(1, 10**20))
            else:
                rows[2].pop()
            with self.subTest(mutation=mutation), self.assertRaises(ValueError):
                check.certificate(proof, self.stations, (0, 0), 0, None, 7000, Q(1, 50), check.CORNERS)

    def test_evidence_scope(self):
        for patch_data in (dict(schema="future"), dict(cases={}),
                           dict(inputs=dict(self.data["inputs"], mass_kg=2500))):
            with self.assertRaises(ValueError):
                check.review(dict(self.data, **patch_data))
        original = check.published()[0, 0]
        for key in ("min_station_N", "mass_bound_kg", "bound_N", "x"):
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, "baseline"):
                check.evaluate(self.center, self.stations, (0, 0), 0, self.weight,
                               dict(original, **{key: "1"}))

    def test_standalone_review_and_non_overwrite(self):
        with tempfile.TemporaryDirectory() as d, patch.object(run, "solve", side_effect=AssertionError):
            root = Path(d) / "result"
            run.save(root, self.data, self.tables)
            with patch("builtins.print"):
                check.verify(root)
            with self.assertRaises(FileExistsError):
                run.save(root, self.data, self.tables)
            for name, data in self.tables.items():
                (root / name).write_bytes(data + b"\n")
                with self.assertRaisesRegex(ValueError, "changed"):
                    check.verify(root)
                (root / name).write_bytes(data)
            (root / "certificates.json").write_bytes(b'{"a":0,"a":1}')
            with self.assertRaisesRegex(ValueError, "duplicate"):
                check.verify(root)
        with self.assertRaisesRegex(ValueError, "outside"):
            run.save(check.ROOT, self.data, self.tables)

    def test_solver_rejects_rank_loss(self):
        with self.assertRaisesRegex(ValueError, "rank"):
            run.affine_solver([(1, 0, 0, 0)]*5, 0)
        with self.assertRaises(ValueError):
            json.loads('{"bad":1,"bad":2}', object_pairs_hook=check.unique)


if __name__ == "__main__":
    unittest.main()
