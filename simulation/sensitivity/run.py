# SPDX-License-Identifier: GPL-3.0-or-later
"""Compare station 0 loss across climb profiles with the distributed SIL runner."""
import argparse
from collections import deque
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
DISTRIBUTED = HERE.parent / "distributed"
sys.path.insert(0, str(DISTRIBUTED))
from execute import ABI
from profile13 import PERIOD, SCHEMA, load, require, unique
sys.path.pop(0)

# Predeclared regression endpoints from an exploratory sweep. Both columns
# count successful 5 ms intervals, including the first plane crossing.
# Never infer the expected number from the trace under test.
ENDPOINTS = (
    # onset, baseline, feedforward
    (399, 580, 586),
    (400, 581, 588),
    (401, 582, 589),
    (750, 1087, 1114),
    (1000, 1528, 1530),
    (1250, 1950, 1936),
    (1500, 2331, 2312),
    (1750, 2669, 2651),
    (2000, 2965, 2950),
    (2400, 3349, 3336),
    (2799, 3635, 3634),
    (2800, 3635, 3635),
    (2801, 3636, 3636),
)
PROFILES = ("baseline", "feedforward")
COUNTS = ("limits", "allocation_limited", "thrust_bound")
PLANE_M = -.75
DT = PERIOD / 1_000_000


def cases(full):
    require((SCHEMA, ABI, PERIOD) == ("opentriplex-distributed-1", 0xD3020000, 5000),
            "unsupported distributed scenario, worker ABI or period")
    result = {}
    for start, baseline, feedforward in ENDPOINTS:
        if not full and start not in (400, 1000):
            continue
        pair = []
        for profile, attempts in zip(PROFILES, (baseline, feedforward)):
            scenario = dict(
                schema=SCHEMA, id=f"loss-{start:04d}-{profile}", frames=4000,
                gap_policy="strict", height_check=False, climb_feedforward=profile == "feedforward",
                events=[dict(kind="station-loss", stations=1, start=start, end=4000)],
                expect=dict(status="GROUND", attempts=attempts, checkpoints=[
                    dict(frame=start, check=dict(sent=7, applied=1023, limits=0)),
                    dict(frame=attempts-1, check=dict(height_m=[-.8, PLANE_M], down_mps=[0., 10.])),
                ]))
            raw = (json.dumps(scenario, indent=2, sort_keys=True) + "\n").encode("ascii")
            pair.append((load(raw), raw))
        result[start] = pair
    return result


def crossing(rows, attempts):
    """Interpolate the same segment for time and down speed, in NED sign convention."""
    rows = deque(rows, maxlen=2)
    require(len(rows) == 2 and [int(r["frame"]) for r in rows] == [attempts-2, attempts-1],
            "missing terminal segment")
    h0, h1 = (float(r["height_m"]) for r in rows)
    v0, v1 = (float(r["down_mps"]) for r in rows)
    require(all(map(math.isfinite, (h0, h1, v0, v1))) and h0 > PLANE_M >= h1,
            "invalid plane crossing")
    fraction = (h0 - PLANE_M) / (h0 - h1)
    # Input frame k produces the sample at (k+1)*DT. The earlier sample
    # above the plane therefore belongs to time (attempts-1)*DT.
    return (attempts-1 + fraction)*DT, v0 + fraction*(v1-v0)


def measure(folder, case, raw):
    receipt = json.loads((folder / "receipt.json").read_bytes(), object_pairs_hook=unique)
    summary = (folder / "summary.csv").read_bytes()
    require(receipt["schema"] == "opentriplex-distributed-receipt-1" and
            receipt["layer"] == "host-process-sil" and receipt["passed"] is True and
            receipt["id"] == case["id"] and
            receipt["scenario_sha256"] == hashlib.sha256(raw).hexdigest() and
            receipt["summary_sha256"] == hashlib.sha256(summary).hexdigest(),
            "unrecognized or inconsistent distributed evidence")
    obs, ref = receipt["observed"], receipt["motion_reference"]
    attempts = case["expect"]["attempts"]
    require(ref["schema"] == "opentriplex-motion-reference-1" and ref["id"] == case["id"] and
            obs["status"] == ref["status"] == case["expect"]["status"] == "GROUND" and
            obs["attempts"] == ref["attempts"] == ref["compared"] == attempts,
            "incomplete audit or motion comparison")
    time, down = crossing(csv.DictReader(io.StringIO(summary.decode("ascii"))), attempts)
    result = dict(attempts=attempts, crossing_s=time, down_mps=down)
    for key in COUNTS:
        count = obs["frames"][key]
        require(type(count) is int and 0 <= count <= attempts, "invalid event count")
        result[key + "_frames"] = count
    return result


def compare(pairs, folder):
    table = io.StringIO()
    for start, pair in pairs.items():
        a, b = (measure(folder / case["id"], case, raw) for case, raw in pair)
        change = b["down_mps"] - a["down_mps"]
        row = dict(onset_frame=start, onset_s=start*DT, delta_down_mps=change,
                   delta_crossing_s=b["crossing_s"] - a["crossing_s"])
        for key in a:
            for name, data in zip(PROFILES, (a, b)):
                row[f"{name}_{key}"] = data[key]
        if not table.tell():
            writer = csv.DictWriter(table, fieldnames=row, lineterminator="\n")
            writer.writeheader()
        writer.writerow(row)
        print(f"onset {start:4d}  down at plane {a['down_mps']:.6f} -> {b['down_mps']:.6f}"
              f"  delta {change:+.6f} m/s")
    return table.getvalue().encode("ascii")


def study(build, destination, full, replay):
    pairs = cases(full)
    destination = destination.resolve()
    require(not destination.is_relative_to(HERE.parents[1]), "keep evidence outside the repository")
    sources = destination / "cases"
    runs = destination / "runs"
    comparison = destination / "comparison.csv"
    if not replay:
        destination.mkdir(parents=True, exist_ok=False)
        sources.mkdir()
    names = {case["id"] for pair in pairs.values() for case, raw in pair}
    if replay:
        require({p.name for p in sources.iterdir()} == {name + ".json" for name in names} and
                {p.name for p in runs.iterdir()} == names, "wrong study selection or case set")
    # Keep the public runner responsible for timeouts, worker isolation,
    # trace and tool hashes, the independent audit and the numerical check.
    command = [sys.executable, "-B", DISTRIBUTED / "run.py", "--build", build,
               "--verify" if replay else "--out", runs]
    for pair in pairs.values():
        for case, raw in pair:
            path = sources / (case["id"] + ".json")
            if replay:
                require(path.read_bytes() == raw, "changed study input")
            else:
                with path.open("xb") as f:
                    f.write(raw)
            command.extend(("--case", path))
    result = subprocess.run(command, stdin=subprocess.DEVNULL)
    require(result.returncode == 0, "distributed regression or verification failed")
    report = compare(pairs, runs)
    if replay:
        require(comparison.read_bytes() == report, "comparison differs from verified samples")
    else:
        with comparison.open("xb") as f:
            f.write(report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", required=True, type=Path, help="CMake directory with triplex_node")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path, help="new study directory outside the repository")
    mode.add_argument("--verify", type=Path, help="audit and recompute a previous study")
    parser.add_argument("--full", action="store_true", help="compare all 13 onset frames")
    args = parser.parse_args()
    try:
        study(args.build, args.verify or args.out, args.full, bool(args.verify))
    except (OSError, ValueError, KeyError, TypeError, csv.Error, RecursionError) as error:
        print("Study failed:", str(error) if type(error) is ValueError else type(error).__name__,
              file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
