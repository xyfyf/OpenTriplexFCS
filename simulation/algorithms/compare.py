# SPDX-License-Identifier: GPL-3.0-or-later
"""Build and compare four deterministic SIL configurations. Standard library only."""
from __future__ import annotations

import argparse
import csv
import io
import math
import os
from pathlib import Path
from statistics import fmean
import subprocess

ROOT = Path(__file__).resolve().parents[2]
PROFILES = ("15-P", "22-PID", "24-P", "24-PID")
NAV = ("straight", "turn", "gnss_gap", "no_range", "hard_iron", "spikes")
MOMENTS = {"roll": 480, "pitch": 620, "yaw": 174, "yaw_limit": 1500}
CASES = tuple(f"{axis}_{sign}" for axis in MOMENTS for sign in ("pos", "neg"))
SCALES = (1., .75, .875, 1.125, 1.25)
TICKS = 4400
DT = .005


def require(condition, message):
    if not condition:
        raise ValueError(message)


def run(build, target, *args):
    exe = build / (target + (".exe" if os.name == "nt" else ""))
    return subprocess.check_output([exe, *map(str, args)], text=True, encoding="ascii", timeout=120)


def configure(build, profile, zig):
    dim, loop = profile.split("-")
    args = ["cmake", "-S", ROOT, "-B", build, "-G", "Ninja", "-DCMAKE_BUILD_TYPE=Release",
            "-DOPENTRIPLEX_NAV=" + dim, "-DOPENTRIPLEX_RATE_PID=" + ("ON" if loop == "PID" else "OFF")]
    if zig:
        args.append("-DOPENTRIPLEX_ZIG:FILEPATH=" + str(zig.resolve(strict=True)))
    # Some Zig versions interpret CMake's standard-library probe "-o -"
    # as a filename. Keep that transient file away from the source tree.
    build.mkdir(parents=True, exist_ok=False)
    subprocess.run(args, check=True, cwd=build)
    subprocess.run(["cmake", "--build", build, "--parallel", "4", "--target",
                    "triplex_tilt", "triplex_nav", "triplex_control"], check=True)


def write(path, rows):
    with path.open("x", newline="", encoding="ascii") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def parse(text, count):
    reader = csv.DictReader(io.StringIO(text))
    rows = list(reader)
    require(len(rows) == count and reader.fieldnames and len(set(reader.fieldnames)) == len(reader.fieldnames),
            "missing rows or duplicate columns")
    for r in rows:
        require(None not in r and None not in r.values(), "malformed row")
        for k, v in r.items():
            if v and k not in {"scenario", "input_id", "controller"}:
                require(math.isfinite(float(v)), f"invalid {k}")
    return rows


def navigation(builds, seeds):
    all_rows, summary = [], []
    for seed in seeds:
        previous = {}
        for profile in ("15-P", "22-PID", "24-PID"):
            rows = parse(run(builds[profile], "triplex_nav", "--seed", seed), len(NAV))
            require(tuple(r["scenario"] for r in rows) == NAV, "navigation scenario order")
            dim = profile.split("-")[0]
            for r in rows:
                name, tag = r["scenario"], r["input_id"]
                require(len(tag) == 8 and int(tag, 16) >= 0 and previous.setdefault(name, tag) == tag,
                        f"different stimuli {name} seed {seed}")
                require(r["states"] == dim and r["frames"] == r["covariance_checks"] == "4800"
                        and float(r["min_ldlt_pivot"]) > 0, f"invalid covariance {profile}")
                require(bool(r["terrain_rmse_m"]) == (dim != "15")
                        and bool(r["wind_e_rmse_mps"]) == (dim == "24"), "layout mismatch")
                if name == "gnss_gap":
                    require(r["gnss_resume_ms"] == "0", "GNSS failed to resume on first good fix")
                all_rows.append({"seed": seed, **r})
    for name, metric in (("turn", "position_rmse_m"), ("gnss_gap", "position_10_14s_rmse_m"),
                         ("gnss_gap", "position_14_16s_rmse_m"), ("hard_iron", "attitude_rmse_deg"),
                         ("straight", "wind_e_rmse_mps"), ("turn", "wind_e_rmse_mps")):
        values = {n: [float(r[metric]) for r in all_rows
                      if r["states"] == n and r["scenario"] == name and r[metric]]
                  for n in ("15", "22", "24")}
        common = values["15"] and values["24"]
        wins = sum(a < b for a, b in zip(values["24"], values["15"])) if common else ""
        summary.append({"scenario": name, "metric": metric, "seeds": len(seeds),
                        **{f"mean_{k}": fmean(v) if v else "" for k, v in values.items()},
                        "smaller_24_than_15": wins})
    return all_rows, summary


def check_trace(rows, score):
    """Reconstruct the disturbance and independently reduce the 200 Hz trace."""
    name, loop = score["scenario"], score["controller"]
    axis, sign = name.rsplit("_", 1)
    end = 640 if axis == "yaw_limit" else 2400
    moment = MOMENTS[axis] * (1 if sign == "pos" else -1)
    slew = 40 if axis.startswith("yaw") else 650
    cap = 720 if axis.startswith("yaw") else 10000
    require(len(rows) == TICKS and int(score["disturbed_frames"]) == end - 400, name)
    angles, changes, lag, deficit = [], [], [], []
    old, active, blocked, selected, switches = None, 0, 0, None, 0
    for k, row in enumerate(rows):
        require(int(row["frame"]) == k and abs(float(row["time_s"]) - DT * (k+1)) < 1.e-8, "time")
        require(float(row["disturbance_nm"]) == (moment if 400 <= k < end else 0), "stimulus")
        require(row["votes"] == "7" and row["lane"] in ("0", "1", "2"), "unexpected authority")
        switches += int(selected is not None and row["lane"] != selected)
        selected = row["lane"]
        y, a, m = map(float, (row["demand_nm"], row["allocated_nm"], row["plant_nm"]))
        require(abs(y) <= cap, "wrench magnitude")
        active += int(abs(y) == cap)
        if old is not None:
            changes.append(abs(old - y))
        old = y
        lag.append(abs(a - m))
        deficit.append(abs(y - a))
        angles.append(abs(float(row["angle_deg"])))
        if loop == "PID":
            require(row["i_blocked"] in ("0", "1"), "missing feedback")
            blocked += int(row["i_blocked"])
            require(abs(float(row["i_rad_s2"])) <= (.04 if slew == 40 else .18), "integral bound")
        else:
            require(all(not row[k] for k in ("p_rad_s2", "i_rad_s2", "d_rad_s2", "ff_rad_s2",
                                             "shortfall_rad_s2", "i_blocked")), "P emitted PID fields")
    require(max(changes) <= slew + 2.e-5 and int(score["clipped"]) == active
            and int(score["i_blocked"]) == blocked and int(score["switches"]) == switches, "output audit")
    metrics = {"loaded_iae_deg_s": sum(angles[400:end]) * DT,
               "recovery_iae_deg_s": sum(angles[end:]) * DT,
               "rms_20_22_deg": math.sqrt(fmean(a*a for a in angles[-400:])),
               "peak_deg": max(angles), "max_moment_step_nm": max(changes),
               "allocation_deficit_nm": max(deficit), "model_lag_nm": max(lag)}
    for key, value in metrics.items():
        require(math.isclose(float(score[key]), value, abs_tol=2.e-5, rel_tol=1.e-6), f"{name} {key}")


def control(builds):
    scores, traces = [], {name: {} for name in CASES}
    for loop in ("P", "PID"):
        build = builds["24-" + loop]
        scores_for_loop = parse(run(build, "triplex_control", "--sweep"), len(CASES)*len(SCALES))
        require(tuple(s["scenario"] for s in scores_for_loop) == CASES * len(SCALES), "incomplete sweep")
        for k, score in enumerate(scores_for_loop):
            name = score["scenario"]
            require(score["states"] == "24" and score["controller"] == loop and
                    int(score["frames"]) == TICKS and score["partial_votes"] == "0", "controller mismatch")
            axis, sign = name.rsplit("_", 1)
            expected = MOMENTS[axis] * SCALES[k // len(CASES)] * (1 if sign == "pos" else -1)
            require(float(score["moment_nm"]) == expected, "wrong disturbance")
            if k >= len(CASES):
                continue
            rows = parse(run(build, "triplex_control", "--trace", name), TICKS)
            check_trace(rows, score)
            traces[name][loop] = rows
        scores.extend(scores_for_loop)
    return scores, traces


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="new directory outside the checkout")
    parser.add_argument("--seeds", type=int, default=4, help="navigation sweep 1..N (1 to 256)")
    parser.add_argument("--zig", type=Path, help="optional Zig executable for CMake")
    parser.add_argument("--reuse", type=Path, help="trusted parent of 15-P, 22-PID, 24-P and 24-PID builds")
    parser.add_argument("--csv-only", action="store_true", help="skip rendering, still audit every sample")
    args = parser.parse_args()
    out = args.out.resolve()
    require(not out.is_relative_to(ROOT) and not out.exists(), "output must be new and outside the checkout")
    require(1 <= args.seeds <= 256 and not (args.zig and args.reuse), "invalid seed count or build options")
    out.mkdir(parents=True)
    builds = {p: ((args.reuse or (out / "build")) / p).resolve() for p in PROFILES}
    for profile, build in builds.items():
        if not args.reuse:
            configure(build, profile, args.zig)
        require(run(build, "triplex_tilt", "--profile").strip() == profile, "incorrect build " + profile)
    nav, summary = navigation(builds, range(1, args.seeds + 1))
    scores, traces = control(builds)
    write(out / "navigation.csv", nav)
    write(out / "summary.csv", summary)
    write(out / "control.csv", scores)
    if not args.csv_only:
        from report import render
        (out / "control.html").write_text(render(traces), encoding="utf8", newline="\n")
    print(f"Verified {len(nav)} navigation runs, {len(scores)} moment cases and "
          f"{len(traces)*2*TICKS} independently audited controller frames.")
    for s in summary:
        print(s["scenario"], s["metric"], *(s[f"mean_{n}"] for n in (15, 22, 24)))


if __name__ == "__main__":
    main()
