# SPDX-License-Identifier: GPL-3.0-or-later
"""Verify exact static thrust allocations and separating inequalities without the solver."""
import csv
from fractions import Fraction as Q
import io
from itertools import product
import json
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[2]
GEOMETRY = ROOT / "engineering" / "config" / "geometry.json"
BASELINE = ROOT / "docs" / "v011" / "data" / "authority.csv"
SCHEMA = "opentriplex-static-reserve-1"
# Use the 2,400 kg plant of tilt_plant11.cpp and inertias of tilt_internal.h.
# The 2,500 kg field in the geometry file belongs to another experiment.
MASS = 2400
INERTIA = (4800, 6200, 8700)
RESERVE = Q(1, 50)
RATING = 7000
ANCHOR = 8300
SWEEP = (7000, Q("7845.32"), 8000, 8300, 8500, 9000, 9200, 9300)
ZERO = ((0, 0, 0),)
AXES = ((-1, 0, 0), (1, 0, 0), (0, -1, 0), (0, 1, 0), (0, 0, -1), (0, 0, 1))
CORNERS = tuple(product((-1, 1), repeat=3))
NAMES = ("roll_neg", "roll_pos", "pitch_neg", "pitch_pos", "yaw_neg", "yaw_pos")


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def unique(pairs):
    result = dict(pairs)
    require(len(result) == len(pairs), "duplicate key")
    return result


def geometry():
    model = json.loads(GEOMETRY.read_bytes(), parse_float=Q, object_pairs_hook=unique)
    stations = model["stations"]
    centers = model["cg_offsets_m"]
    require(model["basis"] == "SYNTHETIC_T6_STATIC_V1" and model["gravity"] == Q("9.80665")
            and [s["id"] for s in stations] == ["LO", "LI", "LT", "RO", "RI", "RT"]
            and all(s["max_N"] == RATING for s in stations) and len(centers) == 5,
            "unexpected geometry, rating or station order")
    return stations, centers, MASS * model["gravity"]


def inputs(stations, centers, weight):
    return dict(mass_kg=MASS, weight_N=str(weight), inertia_kg_m2=list(INERTIA),
                reserve_rad_s2=str(RESERVE), rating_N=RATING, anchor_N=ANCHOR,
                station_ids=[s["id"] for s in stations],
                station_x_y_reaction_m=[[str(s[k]) for k in ("x", "y", "q_over_t_m")] for s in stations],
                cg_offsets_m=[[str(x), str(y)] for x, y in centers],
                axis_order=[list(d) for d in AXES], box_order=[list(d) for d in CORNERS])


def experiments(weight):
    # Each tuple names one unknown. Maximize force or reserve, minimize
    # healthy station capacity. One common value must cover every direction.
    yield "max_trim_N", None, RATING, 0, ZERO
    yield "max_axis_N", None, RATING, RESERVE, AXES
    yield "max_box_N", None, RATING, RESERVE, CORNERS
    yield "axis_rating_N", weight, None, RESERVE, AXES
    yield "box_rating_N", weight, None, RESERVE, CORNERS
    for name, direction in zip(NAMES, AXES):
        yield name, weight, ANCHOR, None, (direction,)
    yield "box_rad_s2", weight, ANCHOR, None, CORNERS


def rational(text):
    require(type(text) is str and len(text) <= 80 and re.fullmatch(r"-?[0-9]+(/[1-9][0-9]*)?", text),
            "expected exact fraction")
    value = Q(text)
    require(text == str(value), "noncanonical fraction")
    return value


def certificate(proof, stations, cg, lost, force, cap, accel, directions):
    """Equality at a valid support bound rules out every strict improvement."""
    require(type(proof) is dict and set(proof) == {"value", "normal", "binding", "thrust_N"},
            "unexpected certificate format")
    v = rational(proof["value"])
    require(v >= 0, "negative limit")
    n = proof["normal"]
    require(type(n) is list and len(n) == 4 and all(type(x) is int for x in n),
            "invalid separating normal")
    sign = proof["binding"]
    require(type(sign) is list and all(type(x) is int for x in sign)
            and tuple(sign) in directions, "invalid binding direction")
    cx, cy = cg
    support = sum(max(0, n[0] + n[1]*(cy-s["y"]) + n[2]*(s["x"]-cx)
                      + n[3]*s["q_over_t_m"]) for j, s in enumerate(stations) if j != lost)
    slope = sum(k * b * d for k, b, d in zip(n[1:], INERTIA, sign))
    if force is None:
        require(n[0] > 0, "normal does not bound force")
        force = v
    elif cap is None:
        require(support > 0, "normal does not bound rating")
        cap = v
    else:
        require(accel is None and slope > 0, "normal does not bound reserve")
        accel = v
    require(n[0]*force + slope*accel == cap*support, "nonzero gap to supporting plane")
    rows = proof["thrust_N"]
    require(type(rows) is list and len(rows) == len(directions), "missing or extra thrust witness")
    for row, direction in zip(rows, directions):
        require(type(row) is list and len(row) == 6, "expected six thrusts")
        t = tuple(map(rational, row))
        require(t[lost] == 0 and all(0 <= x <= cap for x in t), "failed station or thrust bounds")
        require(sum(t) == force, "total thrust mismatch")
        # Compute roll and pitch about the origin first and shift to CG.
        roll = cy*force - sum(x*s["y"] for x, s in zip(t, stations))
        pitch = sum(x*s["x"] for x, s in zip(t, stations)) - cx*force
        yaw = sum(x*s["q_over_t_m"] for x, s in zip(t, stations))
        target = tuple(accel*b*d for b, d in zip(INERTIA, direction))
        require((roll, pitch, yaw) == target, "moment mismatch")
    return v


def published():
    reference = {}
    with BASELINE.open(encoding="ascii", newline="") as f:
        for row in csv.DictReader(f):
            if row["kind"] != "station":
                continue
            key = int(row["cg"]), int(row["index"])
            require(key not in reference, "duplicate published case")
            reference[key] = row
    require(set(reference) == set(product(range(5), range(6))), "incomplete published baseline")
    return reference


def evaluate(proofs, stations, cg, lost, weight, original):
    require(type(proofs) is dict, "missing case")
    out = {}
    # Derive the trim rating by linear homogeneity, only after proving the
    # maximum at 7,000 N. A missing hover equilibrium has no reserve radius.
    for key, force, cap, accel, directions in experiments(weight):
        if accel is None and out["trim_rating_N"] > ANCHOR:
            continue
        out[key] = certificate(proofs[key], stations, cg, lost, force, cap, accel, directions)
        if key == "max_trim_N":
            require(out[key] > 0, "zero trim capability")
            out["trim_rating_N"] = RATING * weight / out[key]
    require(set(proofs) == set(out) - {"trim_rating_N"}, "unexpected result")
    require((Q(original["x"]), Q(original["y"])) == tuple(cg)
            and Q(original["bound_N"]) == out["max_trim_N"]
            and abs(Q(original["min_station_N"]) - out["trim_rating_N"]) <= Q(1, 2_000_000)
            and abs(Q(original["mass_bound_kg"]) - MASS*out["max_trim_N"]/weight) <= Q(1, 2_000_000),
            "published station baseline disagrees")
    require(out["trim_rating_N"] <= out["axis_rating_N"] <= out["box_rating_N"]
            and out["max_trim_N"] >= out["max_axis_N"] >= out["max_box_N"],
            "inconsistent set inclusion")
    if "box_rad_s2" in out:
        out["axis_rad_s2"] = min(out[name] for name in NAMES)
        require(out["box_rad_s2"] <= out["axis_rad_s2"]
                and (out["axis_rad_s2"] >= RESERVE) == (out["axis_rating_N"] <= ANCHOR)
                and (out["box_rad_s2"] >= RESERVE) == (out["box_rating_N"] <= ANCHOR),
                "inconsistent rating and reserve")
    return out


def table(rows):
    output = io.StringIO()
    writer = csv.DictWriter(output, fieldnames=rows[0], lineterminator="\n")
    writer.writeheader()
    for row in rows:
        writer.writerow({k: f"{float(v):.6f}" if isinstance(v, Q) else v for k, v in row.items()})
    return output.getvalue().encode("ascii")


def review(data):
    stations, centers, weight = geometry()
    require(type(data) is dict and set(data) == {"schema", "inputs", "cases"} and data["schema"] == SCHEMA,
            "unsupported certificate version")
    require(json.dumps(data["inputs"], sort_keys=True) ==
            json.dumps(inputs(stations, centers, weight), sort_keys=True), "unexpected study inputs")
    cases = data["cases"]
    baseline = published()
    require(type(cases) is dict and len(cases) == len(baseline), "wrong number of cases")
    rows = []
    for (i, lost), original in sorted(baseline.items()):
        cg = centers[i]
        key = f"cg{i}-loss{lost}"
        try:
            out = evaluate(cases[key], stations, cg, lost, weight, original)
        except (ValueError, KeyError, TypeError, ArithmeticError) as error:
            reason = str(error) if type(error) is ValueError else type(error).__name__
            raise ValueError(f"{key} {reason}") from None
        row = dict(cg=i, x_m=cg[0], y_m=cg[1], lost=lost)
        for field in ("max_trim_N", "max_axis_N", "max_box_N", "trim_rating_N", "axis_rating_N", "box_rating_N"):
            row[field] = out[field]
        row["trim_at_8300"] = int(out["trim_rating_N"] <= ANCHOR)
        for j, name in enumerate(NAMES):
            row[name + "_Nm"] = out[name]*INERTIA[j//2] if name in out else None
        for field in ("axis_rad_s2", "box_rad_s2"):
            row[field] = out.get(field)
        rows.append(row)
    coverage = [dict(rating_N=c, total=len(rows),
                     trim=sum(r["trim_rating_N"] <= c for r in rows),
                     axis=sum(r["axis_rating_N"] <= c for r in rows),
                     box=sum(r["box_rating_N"] <= c for r in rows)) for c in SWEEP]
    return {"summary.csv": table(rows), "coverage.csv": table(coverage)}


def verify(directory):
    path = directory / "certificates.json"
    require(path.stat().st_size <= 2_000_000, "oversized certificate file")
    data = json.loads(path.read_bytes(), object_pairs_hook=unique)
    for name, expected in review(data).items():
        require((directory / name).read_bytes() == expected, "changed summary or coverage")
    print("Verified 30 static cases, baseline bounds and both tables")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("Usage: python -B simulation/authority/authority_check.py RESULT_DIRECTORY")
    try:
        verify(Path(sys.argv[1]))
    except (OSError, ValueError, TypeError, KeyError, ArithmeticError, RecursionError) as error:
        sys.exit("Verification failed: " + (str(error) if type(error) is ValueError
                                            else type(error).__name__))
