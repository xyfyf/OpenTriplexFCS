# SPDX-License-Identifier: GPL-3.0-or-later
"""Compare station 0 loss across climb profiles with the distributed SIL runner."""
import argparse
from collections import deque
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import stat
import subprocess
import sys

HERE = Path(__file__).resolve().parent
DISTRIBUTED = HERE.parent / "distributed"
sys.path[:0] = [str(DISTRIBUTED), str(HERE.parent)]
try:
    from execute import ABI
    from profile13 import PERIOD, SCHEMA, load, require, unique
    import records
finally:
    del sys.path[:2]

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
# Independently fixed by the earlier 3500 us exploratory sweep. Keep the
# unlatched table and scenario bytes unchanged for existing comparisons.
LATCH_US = 3500
LATCHED_ENDPOINTS = {
    399: (580, 586),
    400: (581, 587),
    401: (582, 588),
    750: (1086, 1113),
    1000: (1526, 1529),
    1250: (1948, 1934),
    1500: (2329, 2310),
    1750: (2667, 2649),
    2000: (2963, 2948),
    2400: (3347, 3335),
    2799: (3633, 3633),
    2800: (3634, 3634),
    2801: (3635, 3635),
}
PROFILES = ("baseline", "feedforward")
COUNTS = ("limits", "allocation_limited", "thrust_bound")
PLANE_M = -.75
DT = PERIOD / 1_000_000
REPORT_LIMIT = 131072


def cases(full, timing=False):
    require((SCHEMA, ABI, PERIOD) == ("opentriplex-distributed-1", 0xD3050000, 5000),
            "unsupported distributed scenario, worker ABI or period")
    result = {}
    for start, baseline, feedforward in ENDPOINTS:
        if not full and start not in (400, 1000):
            continue
        group = []
        designs = [(profile, count, False) for profile, count in
                   zip(PROFILES, (baseline, feedforward))]
        if timing:
            designs.extend((profile, count, True) for profile, count in
                           zip(PROFILES, LATCHED_ENDPOINTS[start], strict=True))
        for profile, attempts, latched in designs:
            scenario = dict(
                schema=SCHEMA, id=f"loss-{start:04d}-{profile}", frames=4000,
                gap_policy="strict", height_check=False, climb_feedforward=profile == "feedforward",
                events=[dict(kind="station-loss", stations=1, start=start, end=4000)],
                expect=dict(status="GROUND", attempts=attempts, checkpoints=[
                    dict(frame=start, check=dict(sent=7, applied=1023, limits=0)),
                    dict(frame=attempts-1, check=dict(height_m=[-.8, PLANE_M], down_mps=[0., 10.])),
                ]))
            if latched:
                scenario["id"] += f"-latch-{LATCH_US}"
                scenario["latch_us"] = LATCH_US
            raw = (json.dumps(scenario, indent=2, sort_keys=True) + "\n").encode("ascii")
            group.append((load(raw), raw))
        result[start] = group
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


def read_local(path, limit):
    """Read only the bounded regular file checked under its original path."""
    records.validate_case(path.parent, ())
    info = path.lstat()
    require(stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and
            not getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT,
            "unsafe study file")
    require(info.st_size <= limit, "oversized study file")
    with path.open("rb") as source:
        require(os.path.samestat(info, os.fstat(source.fileno())), "study file replaced")
        data = source.read(info.st_size + 1)
    require(len(data) == info.st_size, "study file size changed")
    return data


def measure(folder, case, raw, timing=False):
    receipt = json.loads(read_local(folder / "receipt.json", records.LIMITS["receipt.json"]),
                         object_pairs_hook=unique)
    summary = read_local(folder / "summary.csv", records.LIMITS["summary.csv"])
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
    rows = csv.DictReader(io.StringIO(summary.decode("ascii")))
    time, down = crossing(rows, attempts)
    result = dict(attempts=attempts, crossing_s=time, down_mps=down)
    for key in COUNTS + (("held",) if timing else ()):
        count = obs["frames"][key]
        require(type(count) is int and 0 <= count <= attempts, "invalid event count")
        result[key + "_frames"] = count
    if timing:
        longest = obs["max_hold_frames"]
        held = result["held_frames"]
        require(type(longest) is int and 0 <= longest <= held and bool(longest) == bool(held),
                "inconsistent full-frame hold count")
        result["max_hold_frames"] = longest
    return result


def timing_rows(start, group, folder):
    """Hold the profile fixed. A positive delta means larger with the latch."""
    for profile, old, new in zip(PROFILES, group[:2], group[2:], strict=True):
        a, b = (measure(folder / case["id"], case, raw, True) for case, raw in (old, new))
        row = dict(onset_frame=start, onset_s=start*DT, profile=profile, latch_us=LATCH_US)
        for key in a:
            row["legacy_" + key] = a[key]
            row["latched_" + key] = b[key]
            row["delta_" + key] = b[key] - a[key]
        print(f"onset {start:4d}  {profile:11s}  down {a['down_mps']:.6f} -> {b['down_mps']:.6f}"
              f"  delta {row['delta_down_mps']:+.6f} m/s"
              f"  held {a['held_frames']} -> {b['held_frames']} frames")
        yield row


def profile_rows(start, pair, folder):
    a, b = (measure(folder / case["id"], case, raw) for case, raw in pair)
    change = b["down_mps"] - a["down_mps"]
    row = dict(onset_frame=start, onset_s=start*DT, delta_down_mps=change,
               delta_crossing_s=b["crossing_s"] - a["crossing_s"])
    for key in a:
        for name, data in zip(PROFILES, (a, b)):
            row[f"{name}_{key}"] = data[key]
    print(f"onset {start:4d}  down at plane {a['down_mps']:.6f} -> {b['down_mps']:.6f}"
          f"  delta {change:+.6f} m/s")
    yield row


def compare(pairs, folder, timing=False):
    table = io.StringIO()
    rows = timing_rows if timing else profile_rows
    for start, group in pairs.items():
        for row in rows(start, group, folder):
            if not table.tell():
                writer = csv.DictWriter(table, fieldnames=row, lineterminator="\n")
                writer.writeheader()
            writer.writerow(row)
    return table.getvalue().encode("ascii")


def exact_selection(folder, names):
    records.validate_case(folder, ())
    missing = set(names)
    with os.scandir(folder) as entries:
        for entry in entries:
            require(entry.name in missing, "wrong study selection or case set")
            missing.remove(entry.name)
    require(not missing, "wrong study selection or case set")


def check_inputs(sources, inputs):
    exact_selection(sources, (name + ".json" for name in inputs))
    for name, raw in inputs.items():
        require(read_local(sources / (name + ".json"), records.LIMITS["scenario.json"]) == raw,
                "changed study input")


def check_runs(runs, inputs):
    exact_selection(runs, inputs)
    snapshot = records.validate_run(runs, inputs)
    require(all((runs / name / file).lstat().st_nlink == 1
                for name in inputs for file in records.FILES), "linked study evidence")
    return snapshot


def study(build, destination, full, replay, timing=False):
    pairs = cases(full, timing)
    inputs = {case["id"]: raw for group in pairs.values() for case, raw in group}
    # Inspect the original path before resolve() can hide a directory link.
    target = destination.absolute()
    for parent in (target, *target.parents):
        try:
            parent.lstat()
        except FileNotFoundError:
            continue
        records.validate_case(parent, ())
        break
    require(not destination.resolve().is_relative_to(HERE.parents[1]),
            "keep evidence outside the repository")
    sources = destination / "cases"
    runs = destination / "runs"
    comparison = destination / "comparison.csv"
    if replay:
        check_inputs(sources, inputs)
        expected = read_local(comparison, REPORT_LIMIT)
        before = check_runs(runs, inputs)
    else:
        destination.mkdir(parents=True, exist_ok=False)
        sources.mkdir()
        for name, raw in inputs.items():
            with (sources / (name + ".json")).open("xb") as f:
                f.write(raw)
    # Keep the public runner responsible for timeouts, worker isolation,
    # trace and tool hashes, the independent audit and the numerical check.
    command = [sys.executable, "-B", DISTRIBUTED / "run.py", "--build", build,
               "--verify" if replay else "--out", runs]
    for name in inputs:
        command.extend(("--case", sources / (name + ".json")))
    result = subprocess.run(command, stdin=subprocess.DEVNULL)
    require(result.returncode == 0, "distributed regression or verification failed")
    after = check_runs(runs, inputs)
    require(not replay or before == after, "evidence changed during verification")
    report = compare(pairs, runs, timing)
    check_inputs(sources, inputs)
    require(check_runs(runs, inputs) == after, "evidence changed during comparison")
    if replay:
        require(expected == report == read_local(comparison, REPORT_LIMIT),
                "comparison differs from verified samples")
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
    parser.add_argument("--timing", action="store_true",
                        help="compare omitted latch with 3500 us for each climb profile")
    args = parser.parse_args()
    try:
        study(args.build, args.verify or args.out, args.full, bool(args.verify), args.timing)
    except (OSError, ValueError, KeyError, TypeError, csv.Error, RecursionError) as error:
        print("Study failed:", str(error) if type(error) is ValueError else type(error).__name__,
              file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
