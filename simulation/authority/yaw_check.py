# SPDX-License-Identifier: GPL-3.0-or-later
"""Verify the entire yaw/thrust polygon without importing either optimizer."""
import argparse
import csv
from fractions import Fraction as Q
import io
import json
from math import gcd
import os
from pathlib import Path
import re
import stat
import sys
from typing import NamedTuple

if __package__:
    from . import authority_check as base
else:
    import authority_check as base

require = base.require
SCHEMA = "opentriplex-static-yaw-1"
REFERENCE = base.INERTIA[2] * base.RESERVE  # 174 N m, a comparison only
ERRORS = (OSError, ValueError, TypeError, KeyError, ArithmeticError, RecursionError)


class Request(NamedTuple):
    rating: Q = Q(base.RATING)
    fixed: Q = REFERENCE
    limit: Q = 2 * REFERENCE


class Point(NamedTuple):
    yaw: Q
    force: Q
    thrust: tuple


def inputs(stations, centers, weight, request):
    common = base.inputs(stations, centers, weight)
    model = {key: common[key] for key in ("mass_kg", "weight_N", "rating_N", "station_ids",
                                         "station_x_y_reaction_m", "cg_offsets_m")}
    return dict(**model, rating_query_N=str(request.rating), fixed_yaw_Nm=str(request.fixed),
                yaw_limit_Nm=str(request.limit), reference_limit_Nm=str(REFERENCE),
                rating_sweep_N=list(map(str, base.SWEEP)))


def certificate(proof, stations, cg, lost):
    """Attained vertices and outward supports on every edge prove both inclusions."""
    require(type(proof) is list and 3 <= len(proof) <= 32, "invalid polygon length")
    cx, cy = cg
    points = []
    for item in proof:
        require(type(item) is dict and set(item) == {"yaw_Nm", "force_N", "thrust_N", "normal"},
                "invalid vertex fields")
        yaw, force = base.rational(item["yaw_Nm"]), base.rational(item["force_N"])
        row = item["thrust_N"]
        require(type(row) is list and len(row) == 6, "expected six thrusts")
        thrust = tuple(map(base.rational, row))
        require(thrust[lost] == 0 and all(0 <= x <= base.RATING for x in thrust),
                "failed station or thrust bound")
        # Rebuild the resultant about the origin, then shift to the CG.
        require(sum(thrust) == force and
                sum(t*s["y"] for t, s in zip(thrust, stations)) == cy*force and
                sum(t*s["x"] for t, s in zip(thrust, stations)) == cx*force and
                sum(t*s["q_over_t_m"] for t, s in zip(thrust, stations)) == yaw,
                "wrench mismatch")
        points.append(Point(yaw, force, thrust))
    require(len({p[:2] for p in points}) == len(points), "repeated vertex")
    for i, item in enumerate(proof):
        normal = item["normal"]
        require(type(normal) is list and len(normal) == 4 and
                all(type(x) is int and abs(x) < 10**12 for x in normal) and gcd(*normal) == 1,
                "invalid edge normal")
        a, b, c, d = normal
        j = (i + 1) % len(points)
        p, q = points[i], points[j]
        require(a*(q.yaw-p.yaw) < d*(q.force-p.force), "edge orientation")
        # For any combination of bounded station thrusts, n.w <= support.
        bound = base.RATING * sum(max(0, a + b*(cy-s["y"]) + c*(s["x"]-cx) +
                                      d*s["q_over_t_m"]) for k, s in enumerate(stations)
                                  if k != lost)
        for k, point in enumerate(points):
            value = a*point.force + d*point.yaw
            require(value == bound if k in (i, j) else value < bound, "edge support gap")
    return tuple(points)


def scale(points, rating):
    """All zero-moment equalities are homogeneous in the six thrusts."""
    require(rating > 0, "nonpositive rating")
    ratio = Q(rating) / base.RATING
    return tuple(Point(p.yaw*ratio, p.force*ratio, tuple(t*ratio for t in p.thrust))
                 for p in points)


def between(p, q, axis, level):
    if p[axis] == level:
        return p
    if q[axis] == level:
        return q
    f = (level - p[axis]) / (q[axis] - p[axis])
    require(0 < f < 1, "interpolation outside segment")
    t = tuple(a + f*(b-a) for a, b in zip(p.thrust, q.thrust))
    return Point(p.yaw + f*(q.yaw-p.yaw), sum(t), t)


def section(points, axis, level):
    """Return both endpoints, including tangent points and edges on the cut."""
    hits = [p for p in points if p[axis] == level]
    for p, q in zip(points, points[1:] + points[:1]):
        if (p[axis] - level)*(q[axis] - level) < 0:
            hits.append(between(p, q, axis, level))
    if not hits:
        return None
    return min(hits), max(hits)


def maximum(points, limit=None):
    """Extrema of a clipped polygon occur at vertices or cut endpoints."""
    require(limit is None or limit >= 0, "negative yaw limit")
    candidates = [p for p in points if limit is None or abs(p.yaw) <= limit]
    cuts = (0,) if limit is None else (-limit, 0, limit)
    for yaw in cuts:
        hit = section(points, 0, yaw)
        if hit:
            candidates.append(hit[1])
    return max(candidates, key=lambda p: (p.force, -abs(p.yaw)))


def bias(points, weight):
    hit = section(points, 1, weight)
    if not hit:
        return None
    lo, hi = hit
    if lo.yaw <= 0 <= hi.yaw:
        return between(lo, hi, 0, 0)
    return min(hit, key=lambda p: abs(p.yaw))


def summarize(points, request, weight):
    actual = scale(points, request.rating)
    exact = section(actual, 0, request.fixed)
    trim = section(actual, 0, 0)[1]
    reference = maximum(actual, REFERENCE)
    limited = maximum(actual, request.limit)
    free = maximum(actual)
    closest = bias(actual, weight)
    require((closest is not None) == (free.force >= weight) and
            (limited.force >= weight) == (closest is not None and abs(closest.yaw) <= request.limit),
            "inconsistent weight section")
    row = dict(rating_N=request.rating, trim_max_N=trim.force, fixed_yaw_Nm=request.fixed,
               fixed_feasible=int(bool(exact)), fixed_min_N=exact[0].force if exact else None,
               fixed_max_N=exact[1].force if exact else None,
               fixed_weight=int(bool(exact and exact[0].force <= weight <= exact[1].force)),
               max_at_174_limit_N=reference.force, yaw_limit_Nm=request.limit,
               limited_max_N=limited.force, limited_yaw_Nm=limited.yaw,
               limited_weight=int(limited.force >= weight),
               free_max_N=free.force, free_yaw_Nm=free.yaw, free_margin_N=free.force-weight,
               weight_feasible=int(closest is not None),
               nearest_weight_yaw_Nm=closest.yaw if closest else None)
    for i in range(6):
        row[f"weight_T{i}_N"] = closest.thrust[i] if closest else None
    return row


def review(data, request=Request()):
    stations, centers, weight = base.geometry()
    require(type(data) is dict and set(data) == {"schema", "inputs", "cases"} and
            data["schema"] == SCHEMA, "unknown study")
    require(json.dumps(data["inputs"], sort_keys=True) ==
            json.dumps(inputs(stations, centers, weight, request), sort_keys=True),
            "different geometry or query")
    require(request.rating > 0 and request.limit >= 0, "invalid rating or yaw limit")
    cases = data["cases"]
    baseline = base.published()
    require(type(cases) is dict and len(cases) == len(baseline), "wrong number of cases")
    rows, shapes = [], []
    for (i, lost), published in sorted(baseline.items()):
        cg = centers[i]
        points = certificate(cases[f"cg{i}-loss{lost}"], stations, cg, lost)
        require(section(points, 0, 0)[1].force == Q(published["bound_N"]),
                "published trim disagrees")
        shapes.append(points)
        rows.append(dict(cg=i, x_m=cg[0], y_m=cg[1], lost=lost,
                         **summarize(points, request, weight)))
    coverage = []
    for cap in base.SWEEP:
        offsets = [bias(scale(shape, cap), weight) for shape in shapes]
        valid = [abs(p.yaw) for p in offsets if p is not None]
        coverage.append(dict(rating_N=cap, total=len(shapes), trim=valid.count(0),
                             within_174=sum(x <= REFERENCE for x in valid),
                             yaw_limit_Nm=request.limit, within_limit=sum(x <= request.limit for x in valid),
                             free=len(valid)))
    return {"summary.csv": base.table(rows), "coverage.csv": base.table(coverage)}


def directory(path, creating=False):
    root = path.absolute()
    for part in (*reversed(root.parents), root):
        try:
            info = part.lstat()
        except FileNotFoundError:
            if creating:
                break
            raise
        require(stat.S_ISDIR(info.st_mode) and
                not getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT,
                "unsafe study directory")


def bounded(path, limit):
    info = path.lstat()
    require(stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and
            not getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT,
            "unsafe evidence file")
    require(info.st_size <= limit, "oversized evidence file")
    with path.open("rb") as stream:
        require(os.path.samestat(info, os.fstat(stream.fileno())), "changed file")
        data = stream.read(info.st_size + 1)
    require(len(data) == info.st_size, "changed evidence size")
    return data


def verify(path, request=Request()):
    directory(path)
    contents = bounded(path / "certificates.json", 2_000_000)
    data = json.loads(contents.decode("ascii"), object_pairs_hook=base.unique)
    tables = review(data, request)
    for name, expected in tables.items():
        require(bounded(path / name, 131072) == expected, "changed table")
    display(data, tables, request)


def display(data, tables, request):
    count = sum(map(len, data["cases"].values()))
    print(f"Verified 30 polygons, {count} vertices and {count} edge bounds")
    print(f"CG 0, rating {request.rating} N, fixed yaw {request.fixed} N m,"
          f" absolute limit {request.limit} N m")
    fields = ("lost", "trim_max_N", "fixed_min_N", "fixed_max_N", "fixed_weight",
              "limited_max_N", "limited_weight", "free_max_N", "nearest_weight_yaw_Nm")
    print(*fields, sep="   ")
    for row in csv.DictReader(io.StringIO(tables["summary.csv"].decode("ascii"))):
        if row["cg"] == "0":
            print(*(row[k] or "infeasible" for k in fields), sep="   ")
    print(tables["coverage.csv"].decode("ascii"), end="")


def number(text):
    if len(text) > 40 or not re.fullmatch(
            r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+|[0-9]+/[1-9][0-9]*)", text):
        raise argparse.ArgumentTypeError("use a decimal or p/q with a positive denominator")
    return Q(text)


def arguments(description, solve=False):
    cli = argparse.ArgumentParser(description=description)
    if solve:
        mode = cli.add_mutually_exclusive_group()
        mode.add_argument("--out", type=Path, help="new directory outside the repository")
        mode.add_argument("--verify", type=Path, help="verify a saved study without solving")
    else:
        cli.add_argument("directory", type=Path)
    cli.add_argument("--rating", type=number, default=Q(base.RATING), help="healthy station N (7000)")
    cli.add_argument("--fixed-yaw", type=number, default=REFERENCE, help="signed moment N m (+174)")
    cli.add_argument("--yaw-limit", type=number, default=2*REFERENCE, help="absolute moment N m (348)")
    args = cli.parse_args()
    if args.rating <= 0 or args.yaw_limit < 0:
        cli.error("rating must be positive and yaw limit nonnegative")
    return args, Request(args.rating, args.fixed_yaw, args.yaw_limit)


def reason(error):
    return str(error) if type(error) is ValueError else type(error).__name__


if __name__ == "__main__":
    options, query = arguments(__doc__)
    try:
        verify(options.directory, query)
    except ERRORS as failure:
        sys.exit("Verification failed: " + reason(failure))
