# SPDX-License-Identifier: GPL-3.0-or-later
"""Exact simultaneous moment reserve for a single failed station in static hover."""
import argparse
from fractions import Fraction as Q
from itertools import combinations
import json
from math import gcd, lcm
from pathlib import Path
import sys

if __package__:
    from . import authority_check as check
else:
    import authority_check as check


def dot(a, b):
    return sum(x*y for x, y in zip(a, b, strict=True))


def det3(triple):
    (a, b, c), (d, e, f), (g, h, i) = triple
    return a*(e*i-f*h) + b*(f*g-d*i) + c*(d*h-e*g)


def supports(columns):
    """A facet in four dimensions is parallel to three independent generators."""
    scale = lcm(*(x.denominator for col in columns for x in col))
    integer = tuple(tuple(int(scale*x) for x in col) for col in columns)
    normals = set()
    for triple in combinations(integer, 3):
        cofactor = tuple((-1)**j * det3([r[:j]+r[j+1:] for r in triple]) for j in range(4))
        divisor = gcd(*cofactor)
        if divisor:
            for sign in (-1, 1):
                normals.add(tuple(sign*x//divisor for x in cofactor))
    for normal in sorted(normals):
        upper = sum(max(0, dot(normal, v)) for v in integer)
        yield normal, Q(upper, scale)


def affine_solver(columns, lost):
    """Independently recover all solutions of B t = w as p(w) + z u."""
    rows = [[Q(x) for x in row] + [Q(i == k) for k in range(4)]
            for i, row in enumerate(zip(*columns))]
    pivots = []
    for j in range(5):
        i = len(pivots)
        pivot = next((k for k in range(i, 4) if rows[k][j]), None)
        if pivot is None:
            continue
        rows[i], rows[pivot] = rows[pivot], rows[i]
        rows[i] = [x/rows[i][j] for x in rows[i]]
        for k in range(4):
            if k != i:
                rows[k] = [x-rows[k][j]*y for x, y in zip(rows[k], rows[i])]
        pivots.append(j)
    check.require(len(pivots) == 4, "rank-deficient surviving stations")
    free, = set(range(5)) - set(pivots)
    z = [Q(1)]*5
    for j, row in zip(pivots, rows):
        z[j] = -row[free]

    def allocation(target, cap):
        p = [Q(0)]*5
        for j, row in zip(pivots, rows):
            p[j] = dot(row[5:], target)
        low, high = Q(0), cap
        for offset, slope in zip(p, z):
            if slope:
                a, b = sorted((-offset/slope, (cap-offset)/slope))
                low, high = max(low, a), min(high, b)
            else:
                check.require(0 <= offset <= cap, "fixed station outside capacity")
        check.require(low <= high, "no thrusts attain the proposed limit")
        u = (low+high)/2
        result = [str(x+y*u) for x, y in zip(p, z)]
        result.insert(lost, "0")
        return result

    return allocation


def optimize(faces, allocate, force, cap, accel, directions):
    # Every normal n gives n0 F + slope a <= C h. Keep the tightest
    # bound of the requested sign, then prove attainability at every vertex.
    candidates = []
    for normal, h in faces:
        factors = tuple(x*b for x, b in zip(normal[1:], check.INERTIA))
        slope, sign = max((dot(factors, d), d) for d in directions)
        if force is None and normal[0] > 0:
            candidates.append(((cap*h - accel*slope)/normal[0], normal, sign))
        elif cap is None and h > 0:
            candidates.append(((normal[0]*force + accel*slope)/h, normal, sign))
        elif accel is None and slope > 0:
            candidates.append(((cap*h - normal[0]*force)/slope, normal, sign))
    check.require(candidates, "no finite support bound")
    value, normal, binding = (max if cap is None else min)(candidates)
    force, cap, accel = (value if x is None else x for x in (force, cap, accel))
    witnesses = []
    for direction in directions:
        torque = tuple(s*b*accel for s, b in zip(direction, check.INERTIA))
        witnesses.append(allocate((force, *torque), cap))
    return dict(value=str(value), normal=list(normal), binding=list(binding), thrust_N=witnesses)


def solve():
    stations, centers, weight = check.geometry()
    cases = {}
    for i, (cx, cy) in enumerate(centers):
        for lost in range(6):
            columns = tuple((1, cy-s["y"], s["x"]-cx, s["q_over_t_m"])
                            for j, s in enumerate(stations) if j != lost)
            faces = list(supports(columns))
            allocate = affine_solver(columns, lost)
            case = {}
            for key, force, cap, accel, directions in check.experiments(weight):
                if accel is None and check.ANCHOR * Q(case["max_trim_N"]["value"]) < check.RATING*weight:
                    continue
                case[key] = optimize(faces, allocate, force, cap, accel, directions)
            cases[f"cg{i}-loss{lost}"] = case
    return dict(schema=check.SCHEMA, inputs=check.inputs(stations, centers, weight), cases=cases)


def save(directory, data, tables):
    directory = directory.resolve()
    check.require(not directory.is_relative_to(check.ROOT), "keep results outside the repository")
    directory.mkdir(exist_ok=False, parents=True)
    raw = (json.dumps(data, sort_keys=True, indent=2) + "\n").encode("ascii")
    for name, contents in {**tables, "certificates.json": raw}.items():
        with (directory / name).open("xb") as f:
            f.write(contents)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--out", type=Path, help="new directory outside the repository")
    mode.add_argument("--verify", type=Path, help="check an existing study without solving it")
    args = parser.parse_args()
    try:
        if args.verify:
            check.verify(args.verify)
            return 0
        data = solve()
        tables = check.review(data)
        if args.out:
            save(args.out, data, tables)
        count = sum(len(c) for c in data["cases"].values())
        print(f"Verified {count} optima and 30 published bounds at 2400 kg")
        point = data["cases"]["cg0-loss0"]
        values = (float(Q(point["max_" + k + "_N"]["value"])) for k in ("trim", "axis", "box"))
        print("CG 0, station 0 lost at 7000 N per healthy station")
        print("Maximum upward N   trim {:.6f}   axis {:.6f}   box {:.6f}".format(*values))
        print("Minimum rating N at 2400 kg   axis {:.6f}   box {:.6f}".format(
            float(Q(point["axis_rating_N"]["value"])), float(Q(point["box_rating_N"]["value"]))))
        print("Cases supporting trim, separate axes and simultaneous reserve")
        print(tables["coverage.csv"].decode("ascii"), end="")
    except (OSError, ValueError, TypeError, KeyError, ArithmeticError, RecursionError) as error:
        print("Study failed:", str(error) if type(error) is ValueError else type(error).__name__,
              file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
