# SPDX-License-Identifier: GPL-3.0-or-later
"""Pair complete P and PID tilt campaigns by scenario ID, then probe aft-station timing."""
from __future__ import annotations

import argparse
import csv
import math
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
import tempfile

from compare import ROOT, require, run, write

sys.path.insert(0, str(ROOT / "tools"))
import tilt11  # noqa: E402


def differences(left, right):
    require(len(left) == len(right) > 0, "different campaign sizes")
    pairs = []
    seen = set()
    for a, b in zip(left, right):
        require(a["id"] not in seen and all(a[k] == b[k] for k in ("id", "arguments", "group")),
                "duplicate, reordered or unmatched stimuli")
        seen.add(a["id"])
        pair = {k: a[k] for k in ("id", "arguments", "group")}
        for key in ("outcome", "code", "frames", "rejected", "limited", "max_h_error",
                    "max_v_error", "max_cross", "withheld_mps", "kwh"):
            for tag, series in (("P", a), ("PID", b)):
                pair[f"{tag}_{key}"] = series[key]
        # Comparing trajectory errors across unequal durations is misleading.
        pair["matched_duration"] = int(a["frames"] == b["frames"])
        pair["changed_outcome"] = int(a["outcome"] != b["outcome"])
        pair["new_stop"] = int(a["outcome"] != "STOP" and b["outcome"] == "STOP")
        pairs.append(pair)
    return pairs


def edge_cases(full):
    times = [87., 93.20, 93.25]
    if full:
        times = [k/4 for k in range(347, 373)] + [93.05, 93.10, 93.15, 93.20, 93.24, 93.25]
    for station in (2, 5):
        for t in times:
            yield station, t, 2400, 0
        if full:
            for mass, wind, grid in ((2400, 3, (91.5, 92., 92.5, 93.)),
                                      (2400, 6, (89.5, 89.75, 90., 90.25, 90.5, 90.75)),
                                      (2500, 0, (92., 92.5, 93., 93.2)),
                                      (2600, 0, (87., 88., 89., 90., 91.))):
                for t in grid:
                    yield station, t, mass, wind


def probe(binary, case):
    station, onset, mass, wind = case
    args = [binary, f"loss{station}", "--onset", str(onset), "--mass", str(mass),
            "--wind-n", str(wind), "--stride", "5"]
    with tempfile.TemporaryFile("w+", encoding="ascii", newline="") as trace:
        p = subprocess.run(args, stdout=trace, stderr=subprocess.PIPE, text=True, timeout=90)
        require(p.stderr.startswith("TILT "), "missing trial status")
        summary = dict(token.split("=", 1) for token in p.stderr.split()[1:])
        outcome, code = summary["outcome"], summary["code"]
        require((p.returncode == 0 and code == "OK" and outcome != "STOP")
                or (p.returncode == 3 and code != "OK" and outcome == "STOP"), "invalid termination")
        trace.seek(0)
        reader = csv.reader(trace)
        fields = next(reader)
        phase, pressure, k = (fields.index(name) for name in ("phase", "pitot_mps", "frame"))
        minimum = None
        rows = 0
        for row in reader:
            frame = int(row[k])
            require(len(row) == len(fields) and frame < int(summary["frames"]) and
                    (frame == 5*rows or frame == 27599), "unexpected frame")
            rows += 1
            if row[phase] == "forward":
                speed = float(row[pressure])
                require(math.isfinite(speed) and speed >= 0, "invalid airspeed")
                minimum = speed if minimum is None else min(minimum, speed)
        require(rows == (int(summary["frames"])+4)//5 + int(summary["frames"] == "27600"), "short trace")
    if mass == 2400 and not wind:
        if onset == 93.25:
            require((outcome, code) == ("STOP", "NO_EXIT"), "lost low-speed negative control")
        else:
            require(outcome == "FORWARD" and minimum is not None and minimum > 22. and
                    int(summary["rejected"]) == 0, f"reference conversion regression {case}")
    return {"station": station, "onset_s": onset, "mass_kg": mass, "wind_n_mps": wind,
            **{k: summary[k] for k in ("outcome", "code", "frames", "fault", "limited", "rejected")},
            "sampled_forward_pitot_min_mps": "" if minimum is None else minimum,
            "sampled_below_22": "" if minimum is None else int(minimum < 22.)}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--build", type=Path, required=True, help="parent of 24-P and 24-PID build trees")
    ap.add_argument("--out", type=Path, required=True, help="new result directory outside source")
    ap.add_argument("--full", action="store_true", help="include the exploratory grids")
    ap.add_argument("--jobs", type=int, choices=range(1, 9), default=2)
    args = ap.parse_args()
    dest = args.out.resolve()
    require(not dest.is_relative_to(ROOT) and not dest.exists(), "choose a new external directory")
    dest.mkdir(parents=True)
    trials = {}
    for label in ("P", "PID"):
        expected = "24-" + label
        build = args.build / expected
        require(run(build, "triplex_tilt", "--profile").strip() == expected, "profile mismatch")
        binary = build / ("triplex_tilt.exe" if sys.platform == "win32" else "triplex_tilt")
        trials[label] = tilt11.run(binary, full=args.full, jobs=args.jobs)
    paired = differences(trials["P"], trials["PID"])
    write(dest / "transition.csv", paired)
    print("Paired outcomes", Counter((r["P_outcome"], r["PID_outcome"]) for r in paired), flush=True)
    with ThreadPoolExecutor(args.jobs) as pool:
        edges = list(pool.map(lambda c: probe(binary, c), edge_cases(args.full)))
    write(dest / "boundaries.csv", edges)
    print("24-PID timing probes", Counter((r["outcome"], r["code"]) for r in edges),
          "sampled below 22 m/s", sum(r["sampled_below_22"] == 1 for r in edges))
    require(not any(r["new_stop"] for r in paired), "new PID stops, inspect transition.csv")


if __name__ == "__main__":
    main()
