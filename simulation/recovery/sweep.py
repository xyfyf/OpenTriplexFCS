# SPDX-License-Identifier: GPL-3.0-or-later
"""Repeat the 138 s managed mission across climb and crosswind inputs."""
import argparse
import csv
import math
from pathlib import Path
import re
import subprocess
import sys


def simulate(binary, climb, east):
    command = [str(binary), "nominal", "--managed", "--turn", "20", "--wing-climb",
               str(climb), "--wind-e", str(east), "--summary"]
    result = subprocess.run(command, capture_output=True, text=True, timeout=90)
    fields = dict(re.findall(r"(\w+)=(\S+)", result.stderr))
    metrics = ["max_h_error", "max_v_error", "cruise_min", "max_cross", "final_h", "final_v"]
    numbers = [float(fields.get(key, "nan")) for key in metrics]
    passed = (result.returncode == 0 and fields.get("outcome") == "TRACK" and
              fields.get("frames") == "27600" and fields.get("requested_return") == "0" and
              fields.get("last_mode") == "rotor" and int(fields.get("accepted_frames", 0)) > 0
              and all(map(math.isfinite, numbers)))
    if not passed:
        print("Failed:", *command, result.stderr, file=sys.stderr)
    return [climb, east, fields.get("outcome", "ERROR"), *numbers, int(passed)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    args = parser.parse_args()
    output = csv.writer(sys.stdout, lineterminator="\n")
    output.writerow(["height_change_m", "east_wind_mps", "outcome", "peak_height_error_m",
                     "peak_speed_error_mps", "min_cruise_tilt_deg", "peak_cross_m",
                     "final_height_m", "final_speed_mps", "passed"])
    passed = 0
    for climb in (-6, -3, 0, 3, 6, 8):
        for east in (-3, 0, 3):
            row = simulate(args.binary.resolve(), climb, east)
            output.writerow(row)
            passed += row[-1]
    print(f"{passed}/18 managed missions passed", file=sys.stderr)
    return int(passed != 18)


if __name__ == "__main__":
    raise SystemExit(main())
