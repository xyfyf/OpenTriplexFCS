"""Static six-station sizing and winding derating sensitivity. No installation credit."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import csv
from pathlib import Path
from common_power11 import (BASE, CENTERS, GRAVITY, MASS, Q, STATIONS, bases, maximum,
                            require, label, N1)

ALT = ((0, 1), (2, 3), (0, 3), (0, 3), (1, 2), (1, 2))


def caps(mapping, lost, fraction):
    return tuple(Q(s["max_N"])*(fraction if any(lost & (1 << k) for k in pair) else 1)
                 for s, pair in zip(STATIONS, mapping))


def threshold(mapping, lost, cg, weight):
    # For a single bus outage every dual vertex gives an affine upper
    # bound a+b*f on supported weight. All must reach the requested weight.
    # Verify sufficiency independently by constructing a primal at f*.
    at_zero, at_one = caps(mapping, lost, 0), caps(mapping, lost, 1)
    minimum = Q(0)
    for _, _, rc, _ in bases(cg):
        a = sum(max(r, 0)*c for r, c in zip(rc, at_zero))
        b = sum(max(r, 0)*(u-v) for r, u, v in zip(rc, at_one, at_zero))
        if a < weight:
            require(b > 0, "unsatisfiable at every winding rating")
            minimum = max(minimum, (weight-a)/b)
    force = maximum(cg, caps(mapping, lost, minimum))[0]
    require(force >= weight and (not minimum or force == weight), "primal at threshold")
    return minimum


def sizing():
    records = []
    for i, cg in enumerate(CENTERS):
        for j in range(6):
            available = tuple(Q(0 if j == k else 7000) for k in range(6))
            force = maximum(cg, available)[0]
            rating = 7000*MASS*GRAVITY/force
            rerate = tuple(c*rating/7000 for c in available)
            require(maximum(cg, rerate)[0] == MASS*GRAVITY, "sizing residual")
            records.append(dict(kind="station", cg=i, x=float(cg[0]), y=float(cg[1]), index=j,
                                bound_N=str(force), mass_bound_kg=f"{float(force/GRAVITY):.6f}",
                                min_station_N=f"{float(rating):.6f}", min_winding_fraction="",
                                exact_fraction="", feeds=""))
        for design, mapping in (("baseline", BASE), ("alternative", ALT)):
            for k, bit in enumerate(N1):
                fraction = threshold(mapping, bit, cg, MASS*GRAVITY)
                force = maximum(cg, caps(mapping, bit, Q(1, 2)))[0]
                records.append(dict(kind=design, cg=i, x=float(cg[0]), y=float(cg[1]), index=k,
                                    bound_N=str(force), mass_bound_kg=f"{float(force/GRAVITY):.6f}",
                                    min_station_N="", min_winding_fraction=f"{float(fraction):.8f}",
                                    exact_fraction=str(fraction), feeds=label(mapping)))
    for design in ("station", "baseline", "alternative"):
        rows = [r for r in records if r["kind"] == design]
        limiting = min(rows, key=lambda r: Q(r["bound_N"]))
        if design == "station":
            print("Worst single-station loss:", limiting)
        else:
            f = max(Q(r["exact_fraction"]) for r in rows)
            print(design, "worst required single-winding fraction", f, f"{float(f):.8f}")
    return records


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path)
    args = p.parse_args()
    data = sizing()
    if args.out:
        with args.out.open("x", encoding="ascii", newline="") as stream:
            writer = csv.DictWriter(stream, list(data[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(data)
