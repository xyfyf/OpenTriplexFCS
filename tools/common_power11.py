"""Exact rational screening of shared electrical supply losses in the synthetic vehicle.
A thrust allocation is feasible here only for static, vertical thrust at zero airspeed.
This is a design comparison. No reliability, electrical or flight credit.
"""
# SPDX-License-Identifier: GPL-3.0-or-later
from __future__ import annotations

import argparse
import csv
from fractions import Fraction as Q
from functools import lru_cache
from itertools import combinations, product
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT/"engineering/config"
GEOMETRY = json.loads((CONFIG/"geometry.json").read_text(encoding="utf8"), parse_float=Q)
REFERENCE = json.loads((CONFIG/"jas_reference.json").read_text(encoding="utf8"), parse_float=Q)
STATIONS = GEOMETRY["stations"]
CENTERS = tuple(tuple(row) for row in GEOMETRY["cg_offsets_m"])
BASE = tuple(tuple(row) for row in REFERENCE["synthetic_only"]["feeds"])
SPLIT = tuple(tuple(row) for row in REFERENCE["synthetic_only"]["split"])
GRAVITY, MASS = GEOMETRY["gravity"], 2400
PAIRS = tuple(combinations(range(4), 2))
N1 = (1, 2, 4, 8)
N2 = tuple((1 << a) | (1 << b) for a, b in PAIRS)


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def dot(a, b):
    return sum((x*y for x, y in zip(a, b, strict=True)), Q(0))


def inverse(matrix):
    rows = [[Q(x) for x in row] + [Q(i == j) for j in range(3)] for i, row in enumerate(matrix)]
    for j in range(3):
        pivot = next((i for i in range(j, 3) if rows[i][j]), None)
        if pivot is None:
            return None
        rows[j], rows[pivot] = rows[pivot], rows[j]
        rows[j] = [x / rows[j][j] for x in rows[j]]
        for i in range(3):
            if i != j:
                rows[i] = [x - rows[i][j]*y for x, y in zip(rows[i], rows[j])]
    return [r[3:] for r in rows]


def arms(cg):
    return tuple((cg[1]-s["y"], s["x"]-cg[0], s["q_over_t_m"]) for s in STATIONS)


@lru_cache(maxsize=None)
def bases(cg):
    # Maximize sum(T) subject to A T = 0 and 0 <= T <= cap.
    # For any y the bound is sum_i cap_i * max(0, 1 + A_i' y).
    a = arms(cg)
    options = []
    for free in combinations(range(6), 3):
        inv = inverse([a[i] for i in free])
        if inv is None:
            continue
        y = [-sum(row) for row in inv]
        reduced = tuple(1 + dot(arm, y) for arm in a)
        require(all(reduced[i] == 0 for i in free), "dual basis")
        options.append((free, tuple(zip(*inv)), reduced, y))
    return options


@lru_cache(maxsize=None)
def maximum(cg, caps):
    a = arms(cg)
    for free, inv, reduced, y in bases(cg):
        # Complementary slackness fixes the signs at every strict bound.
        upper = sum(c * max(r, 0) for c, r in zip(caps, reduced))
        fixed = [i for i in range(6) if i not in free]
        ties = [i for i in fixed if reduced[i] == 0]
        for choices in product((0, 1), repeat=len(ties)):
            t = [Q(cap) if rc > 0 else Q(0) for cap, rc in zip(caps, reduced)]
            for i, choice in zip(ties, choices):
                t[i] = Q(caps[i]*choice)
            rhs = [-sum(t[j]*a[j][i] for j in fixed) for i in range(3)]
            for j, row in zip(free, inv):
                t[j] = dot(row, rhs)
            if any(x < 0 or x > cap for x, cap in zip(t, caps)):
                continue
            require(all(dot(t, col) == 0 for col in zip(*a)), "moment residual")
            require(sum(t) == upper, "nonzero primal-dual gap")
            # The achieved objective equals a valid global upper bound.
            return upper, tuple(t), tuple(y)
    raise ValueError(("No exact certificate", cg, caps))


def label(mapping):
    return "-".join(f"{a}{b}" for a, b in mapping)


def capacities(mapping, mask):
    def remaining(pair):
        return sum(not (mask & (1 << p)) for p in pair)
    return tuple(Q(st["max_N"]*remaining(pair), 2) for st, pair in zip(STATIONS, mapping))


@lru_cache(maxsize=None)
def robust(caps):
    return min(maximum(cg, caps)[0] for cg in CENTERS)


def ranking(mapping):
    low = min(robust(capacities(mapping, mask)) for mask in N1)
    dual = min(robust(capacities(mapping, mask)) for mask in N2)
    changes = sum(len(set(a)-set(b)) for a, b in zip(mapping, BASE))
    return low, dual, -changes


def variants():
    # Label the two winding feeds of each station as an unordered pair.
    # Require exactly three winding assignments on every feed.
    for mapping in product(PAIRS, repeat=6):
        if all(sum(i in pair for pair in mapping) == 3 for i in range(4)):
            yield mapping


def screen():
    require(len(STATIONS) == 6 and tuple(s["id"] for s in STATIONS) ==
            ("LO", "LI", "LT", "RO", "RI", "RT"), "station order")
    require(all(s["max_N"] == 7000 for s in STATIONS), "cap")
    require(REFERENCE["synthetic_only"]["single_winding_fraction"] == Q(1, 2), "winding model")
    scores = {m: ranking(m) for m in variants()}
    distinct = [m for m in scores if len(set(m)) == 6]
    require(len(scores) == 1860 and len(distinct) == 720 and BASE in scores and
            SPLIT in scores, "mapping enumeration")
    best = max(distinct, key=scores.get)
    balanced = max(scores, key=scores.get)
    designs = {"baseline": BASE, "best_unique": best, "best_balanced": balanced, "split": SPLIT}
    expected = {
        "baseline": (Q(1725000, 89), Q(183750, 19)),
        "best_unique": (Q(21000), Q(14000)),
        "best_balanced": (Q(1102500, 41), Q(14000)),
        "split": (Q(1102500, 41), Q(0)),
    }
    require(label(balanced) == "01-23-03-03-12-12" and scores[balanced][2] == -3,
            "dynamic layout and static optimum diverged")
    require(all(scores[mapping][:2] == expected[key] for key, mapping in designs.items()),
            "single and double losses at worst CG")
    results = []
    for name, mapping in designs.items():
        for cg in CENTERS:
            for mask in range(16):
                caps = capacities(mapping, mask)
                peak, thrust, dual = maximum(cg, caps)
                require(all(0 <= t <= c for t, c in zip(thrust, caps)), "primal feasibility")
                bound = sum(cap*max(0, 1+dot(arm, dual)) for cap, arm in zip(caps, arms(cg)))
                require(bound == peak == sum(thrust), "certificate check")
                results.append(dict(design=name, feeds=label(mapping),
                                    cg_x=float(cg[0]), cg_y=float(cg[1]), mask=mask,
                                    loss_count=mask.bit_count(), maximum_N=str(peak),
                                    mass_bound_kg=f"{float(peak/GRAVITY):.5f}",
                                    supports_2400=int(peak >= MASS*GRAVITY),
                                    caps=" ".join(map(str, caps)), thrust=" ".join(map(str, thrust)),
                                    dual=" ".join(map(str, dual))))
    print(f"Balanced mappings={len(scores)}, all six pairs distinct={len(distinct)}")
    for key, mapping in designs.items():
        a, b, changes = scores[mapping]
        print(f"{key} {label(mapping)} worst single={float(a/GRAVITY):.4f} kg "
              f"worst pair={float(b/GRAVITY):.4f} kg reassigned windings={-changes}")
    print("Exact static certificates:", len(results))
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, help="New CSV for the selected layouts")
    args = parser.parse_args()
    records = screen()
    if args.out:
        with args.out.open("x", encoding="ascii", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(records[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(records)
