"""Run identical simulations on two user-selected host builds and compare every accepted frame.

The drivers must both execute on this host. Only summary numbers leave the process pool.
No tolerance, independence, or target credit is implied.
"""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from pathlib import Path
import subprocess
import sys

import tilt11
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"runtime/avionics"))
import differential11
from paired11 import FIELDS, STATE, require

CATEGORIES = {
    "position_m": (8, 11), "velocity_mps": (11, 14), "quaternion": (14, 18), "rate_rad_s": (18, 21),
    "actual_N": (21, 27), "actual_rad": (27, 37), "requested_N": (37, 43), "requested_rad": (43, 53),
}


def execute(binary, args):
    run = subprocess.run([binary, *args.split(), "--states"], capture_output=True, timeout=120)
    require(run.returncode in (0, 3) and run.stderr.startswith(b"TILT "), (args, run.stderr[:160]))
    summary = dict(item.split("=") for item in run.stderr.decode("ascii").split()[1:])
    n = int(summary["frames"])
    require(len(run.stdout) == n*STATE.size and n <= 27600 and
            (run.returncode == 0) == (n == 27600), ("stream size", args))
    return summary, run.stdout


def trial(job):
    a, b, case = job
    key, group, args, _, _ = case
    m, left = execute(a, args)
    n, right = execute(b, args)
    row = dict(id=key, group=group, frames=int(m["frames"]), other_frames=int(n["frames"]),
               code=m["code"], other_code=n["code"], outcome=m["outcome"], other_outcome=n["outcome"])
    size = min(len(left), len(right))
    if left == right:
        row["first_discrete"] = -1
        for k in FIELDS[:8]:
            row["d_"+k] = 0
        row["binary64_changes"] = 0
        for label in CATEGORIES:
            row[label] = "0"
            row["frame_"+label] = -1
        return row
    deviation = differential11.deviations(left[:size], right[:size])
    row["first_discrete"] = min((r["first"] for r in deviation[:8] if r["changed"]), default=-1)
    for r in deviation[:8]:
        row["d_"+r["field"]] = r["changed"]
    row["binary64_changes"] = sum(r["changed"] for r in deviation[8:])
    for label, (lo, hi) in CATEGORIES.items():
        largest = max(deviation[lo:hi], key=lambda x: x["max_abs"])
        row[label] = format(largest["max_abs"], ".10g")
        row["frame_"+label] = largest["peak_frame"]
    return row


def audit(rows):
    divergent = []
    total = 0
    for r in rows:
        total += min(int(r["frames"]), int(r["other_frames"]))
        if (any(r[k] != r["other_"+k] for k in ("frames", "outcome", "code"))
                or int(r["first_discrete"]) >= 0):
            divergent.append(r["id"])
    print("Trajectories", len(rows), "common frames", total, "discrete differences", len(divergent))
    for k in FIELDS[:8]:
        print(k, "cells", sum(int(r["d_"+k]) for r in rows))
    for label in CATEGORIES:
        peak = max(rows, key=lambda r: float(r[label]))
        print(label, peak[label], peak["id"], peak["frame_"+label])
    return divergent


def run(a, b, out, jobs, full, strict=False):
    bins = [item.resolve(strict=True) for item in (a, b)]
    cases = list(tilt11.suite(full))
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        rows = []
        for row in pool.map(trial, ((*bins, case) for case in cases)):
            rows.append(row)
            if len(rows) % 100 == 0:
                print("Compared", len(rows), "of", len(cases), flush=True)
    with out.open("x", encoding="ascii", newline="") as stream:
        writer = csv.DictWriter(stream, list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    changes = audit(rows)
    if changes:
        print("Review discrete divergences:", changes[:20], file=sys.stderr)
        return 3
    if strict and any(r["binary64_changes"] for r in rows):
        print("Binary64 differences in strict comparison", file=sys.stderr)
        return 4
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("first", type=Path)
    p.add_argument("second", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--jobs", type=int, default=2, choices=range(1, 9))
    p.add_argument("--full", action="store_true")
    p.add_argument("--strict", action="store_true", help="Also reject binary64 differences")
    args = p.parse_args()
    sys.exit(run(args.first, args.second, args.out, args.jobs, args.full, args.strict))
