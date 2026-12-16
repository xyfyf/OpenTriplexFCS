"""Repeat the v0.11 host study into a new, external directory (Python 3.12)."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def run(build, out, jobs, repeats):
    build = build.resolve(strict=True)
    out = out.resolve()
    if out.is_relative_to(ROOT):
        raise ValueError("Select a new results directory outside the checkout.")
    out.mkdir(parents=True, exist_ok=False)
    for program, *args in (
            ("tools/tilt11.py", "triplex_tilt", "--jobs", jobs, "--full", "--out", out/"tilt"),
            ("tools/common11.py", "triplex_common", "--full", "--out", out/"height"),
            ("tools/pad11.py", "triplex_pad", "--jobs", jobs, "--full", "--out", out/"pad"),
            ("tools/outages11.py", "triplex_outages", "--out", out/"sources"),
            ("tools/restarts11.py", build, "--out", out/"restarts.csv"),
            ("tools/windows11.py", build, "--jobs", jobs, "--out", out/"windows.csv"),
            ("tools/common_power11.py", "--out", out/"power.csv"),
            ("tools/authority11.py", "--out", out/"authority.csv"),
            ("runtime/avionics/test_contracts11.py",),
            ("runtime/avionics/test_project11.py",),
            ("runtime/avionics/paired11.py", build, "--out", out/"paired.csv"),
            ("runtime/avionics/capture11.py", build, "--out", out/"host", "--repeat", repeats)):
        if str(args[0] if args else "").startswith("triplex_"):
            args[0] = build/(args[0]+(".exe" if os.name == "nt" else ""))
        print("Running", program, flush=True)
        subprocess.run([sys.executable, "-B", program, *map(str, args)], cwd=ROOT, check=True)
    print("Full data in", out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--jobs", type=int, choices=range(1, 9), default=4)
    parser.add_argument("--repeat", type=int, choices=range(1, 11), default=3)
    options = parser.parse_args()
    run(options.build, options.out, options.jobs, options.repeat)
