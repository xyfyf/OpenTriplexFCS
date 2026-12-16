"""Regenerate the two retained host selection counterexamples, independently of the full sweep."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import csv
import math
from pathlib import Path

from portability11 import FIELDS, STATE, execute
import tilt11


CASES = ("loss2-35", "lag-55")
GAPS = ("request_N", "request_rad", "displacement_m")
HEADER = ["id", "frame", *["a_"+k for k in FIELDS[1:8]], *["b_"+k for k in FIELDS[1:8]], *GAPS]


def event(name, a, b):
    if a[:8] == b[:8]:
        return None
    tilt11.require(a[0] == b[0], "unaligned frames")
    row = dict(id=name, frame=a[0])
    for prefix, data in (("a_", a), ("b_", b)):
        row.update({prefix+k: x for k, x in zip(FIELDS[1:8], data[1:8], strict=True)})
    for column, (lo, hi) in zip(GAPS, ((37, 43), (43, 53), (8, 11)), strict=True):
        delta = max(abs(a[i]-b[i]) for i in range(lo, hi))
        tilt11.require(math.isfinite(delta), (name, column))
        row[column] = format(delta, ".12g")
    return row


def run(a, b, out):
    entries = []
    configs = {case[0]: case[2] for case in tilt11.suite(True)}
    for key in CASES:
        m, x = execute(a.resolve(strict=True), configs[key])
        n, y = execute(b.resolve(strict=True), configs[key])
        tilt11.require(m["frames"] == n["frames"] == "27600" and
                       m["outcome"] == n["outcome"] == "FORWARD", key)
        count = len(entries)
        for u, v in zip(STATE.iter_unpack(x), STATE.iter_unpack(y), strict=True):
            item = event(key, u, v)
            if item:
                entries.append(item)
        print(key, "different discrete frames", len(entries)-count, "equal stream", x == y)
    with out.open("x", encoding="ascii", newline="") as f:
        writer = csv.DictWriter(f, HEADER, lineterminator="\n")
        writer.writeheader()
        writer.writerows(entries)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("first", type=Path)
    p.add_argument("second", type=Path)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    run(args.first, args.second, args.out)
