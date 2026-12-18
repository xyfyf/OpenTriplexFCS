# SPDX-License-Identifier: GPL-3.0-or-later
"""Rebuild the original or scaled QR baseline from immutable 0.11 data.

The pre-change GCC column separates old host rounding from the voter
change. No current output is used to construct the expected data.
"""
import argparse
import csv
from decimal import Decimal
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

import compare11
import evidence11 as ev
from evidence11 import require

DATA = ev.ROOT / "docs/v012/data"
GCC_BEFORE = "39ec69922ce9f868b6f3d88d86bd7befe1485fa18b7076e83edc1d0bda16820d"
GCC_AFTER = "2e6875c7a2abbd35e1f908fcc9ad5116e18a58f96254a0e562b6562f284e0946"
SERIES_AFTER = "b4e148c2a525cadd7bfa5e7d0a84667226cbd0eb35bdb30f63103731ac4d2f50"
QR_CHANGES = "b740c3f1a05f7a9b3399a201d2ab22d8a1145a9c650bca538f23d2da1a140d9b"
QR_TILT = "5ec1d25f2ca1de36424289a4be41ab9bdff9d35218b86df122b1d03f65c8857e"
QR_SERIES = "d64f3e86f44c0b83a612aa77fdff2d69a238c69693677d9662d2879d8a7c1111"
# Zero-based plotted sample -> frame, field, unrounded printed values from
# the old system hypot and the scaled norm respectively.
PROBES = {255: (23500, "cross_m", "-0.0000950", "-0.0000949"),
          288: (26800, "north_m", "3224.004185", "3224.004186")}


def apply_qr(dest):
    """Apply an explicitly versioned change set to the verified host baseline."""
    path = DATA / "qr-changes.csv"
    require(ev.digest(path) == QR_CHANGES, "changed QR comparison table")
    require(ev.digest(dest / "tilt.csv") == GCC_AFTER and
            ev.digest(dest / "series.json") == SERIES_AFTER, "unexpected pre-QR input")
    rows = ev.read(dest / "tilt.csv")
    index = {row["id"]: row for row in rows}
    series = json.loads((dest / "series.json").read_text(encoding="ascii"))
    seen, cases, samples = set(), set(), set()
    for r in ev.read(path):
        case, field, old, new = (r[k] for k in ("case", "field", "legacy", "scaled"))
        key = (r["table"], case, r["sample"], field)
        require(key not in seen and old != new and Decimal(old).is_finite() and
                Decimal(new).is_finite(), "invalid QR difference")
        seen.add(key)
        if r["table"] == "tilt.csv":
            require(not r["sample"] and not r["frame"] and field in compare11.MEASURED["tilt.csv"]
                    and index[case][field] == old, "invalid QR summary value")
            cases.add(case)
            index[case][field] = new
        else:
            i = int(r["sample"])
            require(r["table"] == "series.json" and case == "rating-actual" and i in PROBES,
                    "unexpected QR trace change")
            frame, column, original, revised = PROBES[i]
            point = series["flight"][case][i]
            j = series["fields"].index(column)
            require(field == column and int(r["frame"]) == point[0] == frame and
                    point[j] == float(old) == round(float(original), 5) and
                    float(new) == round(float(revised), 5), "QR plot coordinate or value")
            point[j] = float(new)
            samples.add(i)
    require((len(seen), len(cases), samples) == (42, 19, set(PROBES)), "QR change population")
    write_tilt(rows, dest / "tilt.csv", QR_TILT)
    (dest / "series.json").write_text(json.dumps(series, separators=(",", ":"), allow_nan=False) + "\n",
                                     encoding="ascii", newline="\n")
    require(ev.digest(dest / "series.json") == QR_SERIES, "scaled QR traces differ")
    print("Verified scaled QR norm. 40 continuous fields in 19 summaries and two plotted values.")


def check_rating(binary, scaled):
    """Exercise the two rounding boundaries even on a short CI run."""
    command = [binary.resolve(strict=True), "feed1", "--alternate-feeds", "--cg-x", ".12",
               "--onset", "5", "--winding", ".4", "--assumed-winding", ".4", "--stride", "100"]
    result = subprocess.run(command, capture_output=True, text=True, timeout=180)
    require(result.returncode == 0 and result.stderr.startswith("TILT ") and
            "outcome=TRACK " in result.stderr and "frames=27600 " in result.stderr, "rating-actual outcome")
    points = list(csv.DictReader(result.stdout.splitlines()))
    for frame, field, old, new in PROBES.values():
        values = [p[field] for p in points if p["frame"] == str(frame)]
        require(values == [new if scaled else old], ("rating-actual printed value", frame, field))
    print("PASS rating-actual at frames 23500 and 26800")


def write_tilt(rows, path, expected):
    with path.open("w", encoding="ascii", newline="") as f:
        writer = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    require(ev.digest(path) == expected, ("reviewed tilt baseline differs", ev.digest(path)))


def reference(dest, *, scaled=True):
    """Apply only the listed, version-specific observations in a scratch copy."""
    shutil.copytree(ev.SNAPSHOT, dest)
    before, after = (ev.read(dest / "tilt.csv") for _ in range(2))
    original = {r["id"]: r for r in before}
    revised = {r["id"]: r for r in after}
    series = json.loads((dest / "series.json").read_text(encoding="ascii"))
    seen, affected = set(), set()
    figures = accepted = 0
    for change in ev.read(DATA / "control-changes.csv"):
        table, case, sample, field, old, pre, post = change.values()
        key = table, case, sample, field
        require(key not in seen and old != post, key)
        seen.add(key)
        require(all(Decimal(v).is_finite() for v in (old, pre, post)), key)
        if table == "series.json":
            require(case == "adc-raw" and sample == "50" and old == pre, key)
            data = series["flight"][case][int(sample)]
            col = series["fields"].index(field)
            require(str(data[col]) == old, key)
            data[col] = float(post)
            figures += 1
        else:
            require(table == "tilt.csv" and not sample and original[case][field] == old, key)
            allowed = field in compare11.MEASURED[table]
            if not allowed:
                require(old == pre and (field == "rejected" or
                        (case, field, old, post) == ("loss-mass-166", "frames", "25896", "25879")), key)
            if pre != post:
                affected.add(case)
                accepted += 1
            original[case][field] = pre
            revised[case][field] = post
    require((len(seen), len(affected), accepted, figures) == (465, 38, 422, 8), "change population")
    write_tilt(before, dest / "tilt.csv", GCC_BEFORE)
    write_tilt(after, dest / "tilt.csv", GCC_AFTER)
    (dest / "series.json").write_text(json.dumps(series, separators=(",", ":"), allow_nan=False) + "\n",
                                     encoding="ascii", newline="\n")
    require(ev.digest(dest / "series.json") == SERIES_AFTER, "reviewed traces differ")
    if scaled:
        apply_qr(dest)
    names = sorted([*ev.FILES, "series.json"])
    (dest / "SHA256SUMS").write_text("".join(ev.digest(dest / f) + "  " + f + "\n" for f in names),
                                    encoding="ascii", newline="\n")
    print("38 affected summaries. Unchanged outcomes. loss-mass-166 stops 17 frames earlier.")
    print("Voter change affects eight adc-raw values. Historical data left intact.")


def check_quorum(binary):
    """Exercise the change in stop time even without the full envelope sweep."""
    result = subprocess.run([binary.resolve(strict=True), "loss4", "--mass", "2100", "--onset", "65",
                             "--summary"], capture_output=True, text=True, timeout=180)
    require(result.returncode == 3 and not result.stdout and result.stderr.startswith("TILT "),
            ("loss-mass-166 exit", result.returncode, result.stderr[:200]))
    fields = [x.split("=", 1) for x in result.stderr.split()[1:]]
    observed = dict(fields)
    require(len(fields) == len(observed), "duplicate field in tilt summary")
    expected = dict(case="loss4", outcome="STOP", code="QUORUM", frames="25879",
                    rejected="45", fault="13003")
    require(all(observed.get(k) == v for k, v in expected.items()), ("loss-mass-166", observed))
    print("PASS loss-mass-166: 25,879 commits, 45 reduced votes, QUORUM")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("observations", nargs="?", type=Path, help="Output from tools/evidence11.py --extract")
    p.add_argument("--binary", type=Path, help="Check loss-mass-166 and rating-actual on this host")
    p.add_argument("--legacy-qr", action="store_true", help="Reproduce the previous system hypot build")
    opt = p.parse_args()
    if opt.binary:
        check_quorum(opt.binary)
        check_rating(opt.binary, not opt.legacy_qr)
    ev.verify(ev.SNAPSHOT)
    with tempfile.TemporaryDirectory(prefix="triplex-baseline-") as work:
        base = Path(work) / "expected"
        reference(base, scaled=not opt.legacy_qr)
        if opt.observations:
            # Same comparator as the 0.11 release, including exact discrete fields.
            compare11.compare(base, opt.observations.resolve())
        else:
            ev.verify(base)
