# SPDX-License-Identifier: GPL-3.0-or-later
"""Compare the yaw study with independently enumerated thrust-box vertices."""
from copy import deepcopy
import csv
from fractions import Fraction as Q
import io
from itertools import combinations, product
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

if __package__:
    from . import yaw, yaw_check as check
else:
    import yaw
    import yaw_check as check


def project(stations, cg, lost):
    """Two equilibrium equations leave at most two non-bound thrusts at a vertex."""
    live = set(range(6)) - {lost}
    x = [s["x"] - cg[0] for s in stations]
    y = [s["y"] - cg[1] for s in stations]
    points = set()
    for i, j in combinations(sorted(live), 2):
        det = x[i]*y[j] - x[j]*y[i]
        if not det:
            continue
        for limits in product((0, 7000), repeat=3):
            t = [Q(0)]*6
            for k, value in zip(sorted(live - {i, j}), limits):
                t[k] = Q(value)
            u = -sum(a*b for a, b in zip(t, x))
            v = -sum(a*b for a, b in zip(t, y))
            t[i], t[j] = (u*y[j]-v*x[j])/det, (v*x[i]-u*y[i])/det
            if 0 <= t[i] <= 7000 and 0 <= t[j] <= 7000:
                points.add((sum(a*s["q_over_t_m"] for a, s in zip(t, stations)), sum(t)))
    return points


def cut(cloud, at):
    """Cut all chords, without ordering vertices or using the polygon edges."""
    values = [f for n, f in cloud if n == at]
    for (a, b), (c, d) in combinations(sorted(cloud), 2):
        if a < at < c:
            values.append(((c-at)*b + (at-a)*d)/(c-a))
    return (min(values), max(values)) if values else None


class Yaw(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.request = check.Request()
        cls.data = yaw.solve(cls.request)
        cls.tables = check.review(cls.data)
        cls.stations, cls.centers, cls.weight = check.base.geometry()
        cls.shapes = {(i, j): check.certificate(cls.data["cases"][f"cg{i}-loss{j}"],
                                              cls.stations, cg, j)
                      for i, cg in enumerate(cls.centers) for j in range(6)}

    def test_all_projected_vertices_and_chords(self):
        self.assertEqual(len(self.shapes), 30)
        self.assertEqual(sum(map(len, self.shapes.values())), 186)
        for (i, j), shape in self.shapes.items():
            cloud = project(self.stations, self.centers[i], j)
            self.assertTrue({p[:2] for p in shape} <= cloud)
            self.assertEqual(check.maximum(shape).force, max(f for _, f in cloud))
            for n in (-2000, -174, Q(-2, 3), 0, Q(7, 3), 174, 348, 2000):
                hit = check.section(shape, 0, n)
                self.assertEqual(tuple(p.force for p in hit) if hit else None, cut(cloud, n))
            for limit in (0, Q(311, 3), 348, 5000):
                forces = [f for n, f in cloud if abs(n) <= limit]
                for bound in (-limit, limit):
                    forces.extend(cut(cloud, bound) or ())
                self.assertEqual(check.maximum(shape, limit).force, max(forces))
            at_weight = cut({(f, n) for n, f in cloud}, self.weight)
            closest = check.bias(shape, self.weight)
            if at_weight is None:
                self.assertIsNone(closest)
            else:
                self.assertEqual(closest.yaw, max(at_weight[0], min(at_weight[1], 0)))
                self.assertEqual(sum(closest.thrust), self.weight)
                self.assertEqual(closest.thrust[j], 0)
                self.assertTrue(all(0 <= t <= 7000 for t in closest.thrust))

    def test_central_hand_bounds(self):
        # Prove both identities on the five healthy basis vectors. The two
        # bounds intersect at the unique outer-loss peak, not at zero yaw.
        for k in range(1, 6):
            t = tuple(int(i == k) for i in range(6))
            a, b, c, d, e, f = t
            roll = 4*(a-d) + Q(17, 10)*(b-e) + Q(11, 10)*(c-f)
            pitch = Q(7, 10)*(a+b+d+e-2*c-2*f)
            moment = Q(2, 25)*(a-b+c-d+e-f)
            self.assertEqual(812*sum(t)+420*roll+580*pitch-5775*moment, 2394*b+42*e)
            self.assertEqual(2*sum(t)+25*moment, 4*(c+e))
        shape = self.shapes[0, 0]
        self.assertEqual(check.maximum(shape)[:2], (Q(4640, 13), Q(306000, 13)))
        self.assertEqual(check.maximum(shape, 348).force, 23475)
        self.assertEqual(check.section(shape, 0, 174)[1].force, Q("22237.5"))
        self.assertEqual(check.section(shape, 0, -174)[1].force, Q(336*7000-825*174, 112))

    def test_minimum_yaw_and_fractional_boundary(self):
        for lost, moment in enumerate((Q(2451428, 6875), Q(902118, 2875))):
            self.assertEqual(check.bias(self.shapes[0, lost], self.weight).yaw, moment)
            self.assertEqual(check.bias(self.shapes[0, lost+3], self.weight).yaw, -moment)
            for limit, expected in ((moment, 1), (moment-Q(1, 10**18), 0)):
                row = check.summarize(self.shapes[0, lost], check.Request(limit=limit), self.weight)
                self.assertEqual(row["limited_weight"], expected)
        for lost in (2, 5):
            self.assertEqual(check.maximum(self.shapes[0, lost]).force, 21000)
            self.assertIsNone(check.bias(self.shapes[0, lost], self.weight))
            self.assertEqual(check.bias(self.shapes[1, lost], self.weight).yaw, 0)
        self.assertIsNone(check.bias(self.shapes[1, 0], self.weight))

    def test_fixed_maximum_does_not_guarantee_weight(self):
        # Even the smallest attainable force at this signed yaw exceeds W.
        query = check.Request(rating=Q(8300), fixed=Q(1425))
        row = check.summarize(self.shapes[0, 1], query, self.weight)
        self.assertEqual((row["fixed_min_N"], row["fixed_max_N"]), (Q(718200, 29), Q(726000, 29)))
        self.assertGreater(row["fixed_min_N"], self.weight)
        self.assertEqual((row["fixed_feasible"], row["fixed_weight"]), (1, 0))
        row = check.summarize(self.shapes[0, 0], query, self.weight)
        self.assertEqual(row["fixed_feasible"], 0)
        self.assertIsNone(row["fixed_max_N"])
        self.assertEqual(row["nearest_weight_yaw_Nm"], 0)

    def test_tangent_and_infeasible_cuts(self):
        shape = self.shapes[0, 0]
        y = Q(6272, 9)
        lo, hi = check.section(shape, 0, y)
        self.assertEqual(lo, hi)
        self.assertEqual(lo.force, Q(47600, 3))
        self.assertIsNone(check.section(shape, 0, y+Q(1, 10**10)))
        self.assertEqual(check.maximum(shape, 0).force, 21000)
        self.assertEqual(check.bias(shape, 0).yaw, 0)
        with self.assertRaises(ValueError):
            check.maximum(shape, -1)
        with self.assertRaises(ValueError):
            check.scale(shape, 0)

    def test_coverage(self):
        rows = csv.DictReader(io.StringIO(self.tables["coverage.csv"].decode("ascii")))
        table = {Q(r["rating_N"]): tuple(int(r[k]) for k in
                 ("trim", "within_174", "within_limit", "free")) for r in rows}
        self.assertEqual(table[7000], (2, 8, 12, 18))
        self.assertEqual(table[8300], (24, 28, 28, 28))
        self.assertEqual(table[9200], (30, 30, 30, 30))

    def test_bad_edges_vertices_and_inputs(self):
        for mutation in ("skip", "duplicate", "reverse", "force", "yaw", "failed", "normal",
                         "fraction", "bool", "query", "station", "missing"):
            data = deepcopy(self.data)
            poly = data["cases"]["cg0-loss0"]
            if mutation == "skip":
                poly.pop()
            elif mutation == "duplicate":
                poly.append(poly[0])
            elif mutation == "reverse":
                poly.reverse()
            elif mutation == "force":
                poly[0]["force_N"] = "0"
            elif mutation == "yaw":
                poly[0]["yaw_Nm"] = "1"
            elif mutation == "failed":
                poly[0]["thrust_N"][0] = "1"
            elif mutation == "normal":
                poly[0]["normal"][2] += 1
            elif mutation == "fraction":
                poly[0]["thrust_N"][0] = "0/1"
            elif mutation == "bool":
                poly[0]["normal"][1] = False
            elif mutation == "query":
                data["inputs"]["fixed_yaw_Nm"] = "-174"
            elif mutation == "station":
                data["inputs"]["station_ids"].reverse()
            else:
                data["cases"].pop("cg0-loss0")
            with self.subTest(mutation=mutation), self.assertRaises(ValueError):
                check.review(data)

    def test_standalone_tables_and_files(self):
        with tempfile.TemporaryDirectory() as home, patch("builtins.print"), \
                patch.object(yaw.reserve, "supports", side_effect=AssertionError):
            root = Path(home).resolve() / "outputs"
            yaw.reserve.save(root, self.data, self.tables)
            check.verify(root)
            with self.assertRaises(FileExistsError):
                yaw.reserve.save(root, self.data, self.tables)
            with self.assertRaisesRegex(ValueError, "query"):
                check.verify(root, check.Request(fixed=Q(-174)))
            for name, raw in self.tables.items():
                (root / name).write_bytes(raw + b"\n")
                with self.assertRaisesRegex(ValueError, "changed table"):
                    check.verify(root)
                (root / name).write_bytes(raw)
            cert = root / "certificates.json"
            cert.write_bytes(b'{"a":0,"a":1}')
            with self.assertRaisesRegex(ValueError, "duplicate"):
                check.verify(root)
            cert.write_bytes(b"0"*2_000_001)
            with self.assertRaisesRegex(ValueError, "oversized"):
                check.verify(root)
            if os.name != "nt":
                alias = root.parent / "alias"
                alias.symlink_to(root, target_is_directory=True)
                with self.assertRaisesRegex(ValueError, "unsafe"):
                    check.verify(alias)


if __name__ == "__main__":
    unittest.main()
