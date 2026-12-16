"""Inspect field-level differences between two independently captured paired11.py runs."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import csv
from hashlib import sha256
from math import copysign
from pathlib import Path
import paired11 as paired


def load(root):
    with (root/"paired.csv").open(encoding="ascii", newline="") as f:
        rows = list(csv.DictReader(f))
    table = {row["case"]: row for row in rows}
    paired.require(len(rows) == len(table) == 19, "invalid receipt count")
    for args, count, group in paired.GROUPS:
        for name, size in group.items():
            r = table[name]
            paired.require((r["direct_args"], r["direct_frames"], r["committed"], r["bytes_per_frame"]) ==
                           (args, str(count), str(size), "392"), (name, "scenario definition"))
            paired.require(r["direct_prefix_sha256"] == r["vxworks653_sha256"] ==
                           r["integrity178_sha256"], (name, "fixture mismatch"))
    return table


def raw(root, name, receipt):
    path = root/(name+".bin")
    expected = int(receipt["committed"])
    paired.require(path.stat().st_size == paired.STATE.size*expected, (name, "length"))
    body = path.read_bytes()
    paired.require(sha256(body).hexdigest() == receipt["direct_prefix_sha256"], (name, "digest"))
    paired.audit(body, expected)
    return body


def deviations(a, b):
    n = len(paired.FIELDS)
    counts, first, maximum, peak, signs = [0]*n, [-1]*n, [0.]*n, [-1]*n, [0]*n
    for frame, (x, y) in enumerate(zip(paired.STATE.iter_unpack(a), paired.STATE.iter_unpack(b), strict=True)):
        for i, (v, w) in enumerate(zip(x, y, strict=True)):
            if v == w:
                if i < 8 or v != 0 or copysign(1, v) == copysign(1, w):
                    continue
                signs[i] += 1
            if first[i] < 0:
                first[i] = frame
            counts[i] += 1
            d = abs(v-w)
            if d > maximum[i]:
                maximum[i], peak[i] = d, frame
    return [dict(field=field, changed=counts[i], sign_only=signs[i], first=first[i],
                 max_abs=maximum[i], peak_frame=peak[i]) for i, field in enumerate(paired.FIELDS)]


def compare(left, right, out):
    a, b = load(left), load(right)
    records, differences = [], []
    for name in a:
        x, y = raw(left, name, a[name]), raw(right, name, b[name])
        delta = deviations(x, y)
        paired.require((x == y) == (not any(r["changed"] for r in delta)), name)
        for index, row in enumerate(delta):
            if index < 8 and row["changed"]:
                differences.append((name, row["field"], row["first"]))
            records.append(dict(case=name, frames=a[name]["committed"], **row))
    if out:
        with out.open("x", newline="", encoding="ascii") as f:
            writer = csv.DictWriter(f, list(records[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(records)
    if differences:
        raise ValueError(("Discrete divergences", differences))
    for start, end, label in ((8, 11, "position_m"), (11, 14, "velocity_mps"), (14, 18, "quaternion"),
                              (18, 21, "rate_rad_s"), (21, 27, "actual_N"), (27, 37, "actual_rad"),
                              (37, 43, "requested_N"), (43, 53, "requested_rad")):
        group = [r for r in records if r["field"] in paired.FIELDS[start:end]]
        top = max(group, key=lambda row: row["max_abs"])
        print(label, "max_abs", format(top["max_abs"], ".9g"), top["case"], top["field"], top["peak_frame"])
    print("Discrete fields match. Changed binary64 cells", sum(r["changed"] for r in records),
          "including zero sign differences", sum(r["sign_only"] for r in records))
    print("Shared scenarios repeat prefixes. There is no physical acceptance criterion in this comparison.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("left", type=Path)
    p.add_argument("right", type=Path)
    p.add_argument("--out", type=Path, help="New CSV with one row per field and case")
    options = p.parse_args()
    compare(options.left, options.right, options.out)
