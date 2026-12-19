# SPDX-License-Identifier: GPL-3.0-or-later
"""Run or recheck the recovery comparisons. Reproducing a failure is an expected result."""
import argparse
import csv
from pathlib import Path
import subprocess
import sys

from recovery_cases import FAMILIES, select
from run import study


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--build", required=True, type=Path, help="trusted CMake build with triplex_node")
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path, help="new directory outside the checkout")
    mode.add_argument("--verify", type=Path, help="read-only verification of local records")
    p.add_argument("--replay", action="store_true", help="replay the C++ lanes and plant")
    p.add_argument("--view", type=Path, help="write a new local HTML file (standard or full)")
    selection = p.add_mutually_exclusive_group()
    selection.add_argument("--full", action="store_true")
    selection.add_argument("--family", choices=FAMILIES)
    selection.add_argument("--id", action="append", help="repeat for individual recovery cases")
    args = p.parse_args(argv)
    try:
        vectors = select(args.full, args.family, args.id or ())
        study(args.build, args.verify or args.out, vectors, bool(args.verify), args.replay,
              args.view, recovery=True)
        attempts = sum(v.case["expect"]["attempts"] for v in vectors)
        failed = sum(v.case["expect"]["status"] == "NUMERIC" for v in vectors)
        print(f"Checked {len(vectors)} recovery cases, {attempts} attempts, {failed} numerical stops.")
        return 0
    except (ArithmeticError, LookupError, OSError, TypeError, ValueError, RecursionError,
            csv.Error, subprocess.SubprocessError) as error:
        print("Recovery study failed.", str(error) if type(error) is ValueError else type(error).__name__,
              file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
