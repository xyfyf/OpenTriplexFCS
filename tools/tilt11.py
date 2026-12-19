"""Verify fixed regression cases. Optionally retain an exploratory envelope sweep.
Python standard library only. Run outside any connected vehicle environment.
"""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import csv
import io
import itertools
import math
from pathlib import Path
import subprocess

FRAMES = 27600
PHASES = "hover climb level outbound cruise inbound stabilize descent final".split()
RESULTS = {"TRACK", "MISS", "FORWARD", "FIXED", "LATENT", "ABORT", "STOP", "RETAIN"}
TRACES = {"nominal", "pitot-high", "creep", "late-creep", "jam0", "jam-base",
          "loss0", "return0", "gust", "height-pair", "loss-pair", "load-error",
          "feed-alt", "masked-voltage", "masked-alt", "silent-zone", "silent-alt",
          "turn-left", "turn-right", "crosswind", "no-crab", "turn-abort",
          "shear", "shear-hold", "shear-bias", "adc-raw", "adc-blend", "retain0", "late-loss", "tight-descent", "rating-low", "rating-actual", "rating-high"}


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def regression():
    cases = {}
    def add(identifier, args, outcome, code="OK"):
        cases[identifier] = (args, outcome, code)
    for name in ("nominal", "pitot-one", "height-pair", "gust", "spi", "command",
                 "surface2", "surface3"):
        add(name, name, "TRACK")
    for name in ("pitot-high", "freeze", "stale", "combined", "creep", "load-error"):
        add(name, name, "ABORT")
    for name, code in {"blocked": "AIRDATA", "height-all": "VERTICAL", "tracker": "VERTICAL",
                       "command-pair": "CONTROL", "power": "POWER", "loss-pair": "EFFECTOR"}.items():
        add(name, name, "STOP", code)
    for i in range(6):
        add(f"jam{i}", f"jam{i}", "FIXED")
        add(f"loss{i}", f"loss{i}", "FORWARD")
        add(f"return{i}", f"loss{i} --force-return", "STOP", "LIMIT|QUORUM")
    for i in range(2):
        add(f"surface{i}", f"surface{i}", "LATENT")
    add("jam-base", "jam0 --hold-schedule", "STOP", "EFFECTOR")
    add("jam-delayed", "jam1 --onset 90", "FIXED")
    add("jam-latent", "jam1 --onset 120", "LATENT")
    add("loss-hover", "loss0 --onset 5", "STOP", "NO_EXIT")
    add("late-creep", "creep --onset 55", "ABORT")
    add("late-pressure", "pitot-high --onset 49", "ABORT")
    add("weak-wing", "nominal --lift 0.7", "ABORT")
    add("partial", "nominal --speed 50", "MISS")
    add("feed-base", "feed0 --onset 5", "STOP", "NO_EXIT")
    add("feed-alt", "feed0 --onset 5 --alternate-feeds", "TRACK")
    add("zone-pair", "zone-pair", "STOP", "NO_EXIT")
    add("zone-pair-alt", "zone-pair --alternate-feeds", "STOP", "NO_EXIT")
    add("masked-voltage", "masked-voltage", "FORWARD")
    add("masked-alt", "masked-voltage --alternate-feeds", "TRACK")
    add("silent-zone", "silent-zone", "STOP", "NO_EXIT")
    add("silent-alt", "silent-zone --alternate-feeds", "TRACK")
    add("turn-right", "nominal --turn 30", "TRACK")
    add("turn-left", "nominal --turn -30", "TRACK")
    add("crosswind", "nominal --turn -25 --wind-e 4", "TRACK")
    add("no-crab", "nominal --turn -25 --wind-e 4 --fixed-heading", "MISS")
    add("turn-jam", "jam0 --turn -24", "FIXED")
    add("turn-abort", "creep --turn 24 --onset 55", "ABORT")
    add("turn-supply", "masked-voltage --turn 24 --alternate-feeds", "TRACK")
    adc = "nominal --turn 30 --mass 2100 --rho 1.1 --wind-e 8 --wind-n 4"
    add("adc-raw", adc+" --raw-pitot", "STOP", "QUORUM")
    add("adc-blend", adc, "TRACK")
    changing = "creep --shear 8 --turn 30 --onset 55"
    add("shear", changing, "ABORT")
    add("shear-hold", changing+" --hold-wind", "ABORT")
    add("shear-bias", changing+" --side-bias .5", "ABORT")
    add("shear-small", changing+" --side-bias .1", "ABORT")
    add("wind-follow", "creep --turn 30 --wind-e 8 --follow-wind", "ABORT")
    add("wind-hold", "creep --turn 30 --wind-e 8", "ABORT")
    for i in range(6):
        add(f"retain{i}", f"loss{i} --mass 2100 --onset 5", "RETAIN")
    add("late-loss", "loss0 --mass 2100 --onset 5 --delayed-loss", "STOP", "CONTROL")
    add("continue-climb", "loss0 --mass 2100 --onset 5 --force-return", "STOP", "LIMIT")
    add("tight-descent", "loss0 --mass 2100 --onset 122", "STOP", "LIMIT")
    add("lighter-descent", "loss0 --mass 1950 --onset 122", "RETAIN")
    feed = "feed1 --alternate-feeds --cg-x .12 --onset 5"
    add("rating-below", feed+" --winding .35 --assumed-winding .35", "STOP", "NO_EXIT")
    add("rating-low", feed+" --winding .377 --assumed-winding .377", "STOP", "LIMIT")
    add("rating-actual", feed+" --winding .4 --assumed-winding .4", "TRACK")
    add("rating-high", feed+" --winding .4 --assumed-winding .5", "STOP", "EFFECTOR")
    for substeps in (1, 4, 8):
        add(f"rk{substeps}", f"nominal --substeps {substeps}", "TRACK")
    return cases


def suite(full):
    for key, (args, result, status) in regression().items():
        yield key, "regression", args, result, status
    if not full:
        return
    # Factor grids are sensitivities. No statistical or dispatch credit.
    for n, (mass, rho, v, cg) in enumerate(itertools.product(
            (2100, 2400, 2650), (.9, 1.05, 1.225), (50, 58, 62, 70, 75),
            ((0, 0), (-.12, 0), (.12, 0), (0, -.1), (0, .1)))):
        if mass == 2400 and rho == 1.225 and v in (50, 62) and cg == (0, 0):
            continue  # identical to partial and nominal regression
        args = f"nominal --mass {mass} --rho {rho} --speed {v} --cg-x {cg[0]} --cg-y {cg[1]}"
        yield f"trim-{n:03d}", "geometry", args, "", ""
    for n, (north, east, vertical, lift, drag) in enumerate(itertools.product(
            (-6, 0, 6), (-4, 0, 4), (-1, 0, 1), (.85, 1., 1.15), (.85, 1.15))):
        args = (f"nominal --wind-n {north} --wind-e {east} --wind-d {vertical} "
                f"--lift {lift} --drag {drag}")
        yield f"wind-{n:03d}", "wind", args, "", ""
    for n, (mass, cg, tau) in enumerate(itertools.product(
            (-120, 0, 120), (-.05, 0, .05), (.12, .25, .45, .8))):
        args = f"nominal --mass-error {mass} --cg-error {cg} --tilt-tau {tau}"
        yield f"model-{n:03d}", "uncertainty", args, "", ""
    for kind, count in (("loss", 6), ("jam", 6), ("surface", 4)):
        for i, t in itertools.product(range(count), (5, 24, 35, 46, 50, 58, 68, 73, 87, 113)):
            if kind == 'loss' and i == 0 and t == 5:
                continue  # already exercised as loss-hover
            case = f"{kind}{i}"
            yield f"{case}-{t}", kind, f"{case} --onset {t}", "", ""
    for layout, zone, t, (j, cg) in itertools.product(
            ("base", "alt"), range(4), (5, 38, 60),
            enumerate(((0, 0), (.12, 0), (-.12, 0), (0, .1), (0, -.1)))):
        if (zone, t, j) == (0, 5, 0):
            continue  # fixed feed-base / feed-alt
        args = f"feed{zone} --onset {t} --cg-x {cg[0]} --cg-y {cg[1]}"
        if layout == "alt":
            args += " --alternate-feeds"
        yield f"bus-{layout}-{zone}-{t}-{j}", f"bus-{layout}", args, "", ""
    for n, (north, mass, rho, case) in enumerate((
            (0, 2400, 1.225, "nominal"), (4, 2100, 1.1, "nominal"), (-4, 2600, 1.225, "nominal"),
            (0, 2400, 1.225, "gust"), (0, 2400, 1.225, "jam3"), (0, 2400, 1.225, "creep"))):
        for wind, angle in itertools.product((-8, -5, -2, 2, 5, 8), (-30, -25, -12, 12, 25, 30)):
            if (n, wind, angle) in ((1, 8, 30), (5, 8, 30)):
                continue  # adc-blend, wind-hold
            args = (f"{case} --turn {angle} --wind-e {wind} --wind-n {north} "
                    f"--mass {mass} --rho {rho}")
            yield f"turn-{n}-{wind}-{angle}", "turn", args, "", ""
    for n, (when, wind, angle, bias) in enumerate(itertools.product(
            (33, 47, 55, 64), (-8, 8), (-30, 0, 30), (0., .1, .5, -.5))):
        if (when, wind, angle) == (55, 8, 30) and bias >= 0.:
            continue  # shear, shear-small, shear-bias
        args = f"creep --turn {angle} --onset {when} --shear {wind} --side-bias {bias}"
        yield f"shear-{n:02d}", "shear", args, "", ""
    for n, (mass, i, t) in enumerate(itertools.product(
            (1800, 1950, 2100, 2250), range(6), (5, 8, 16, 20, 24, 38, 65, 110, 122, 128))):
        if (mass, t) == (2100, 5) or (mass in (1950, 2100) and i == 0 and t == 122):
            continue
        yield f"loss-mass-{n:03d}", "mass-loss", f"loss{i} --mass {mass} --onset {t}", "", ""
    for n, (tau, case, t) in enumerate(itertools.product(
            (.02, .03, .08, .12, .25), ("nominal", "loss0", "loss2", "feed3"), (5, 38, 60))):
        if case == "nominal" and t != 5:
            continue
        args = f"{case} --onset {t} --thrust-tau {tau}"
        yield f"lag-{n:02d}", "lag", args, "", ""
    for n, ((actual, assumed), zone, t, (j, cg)) in enumerate(itertools.product(
            ((.35, .35), (.377, .377), (.4, .4), (.4, .5),
             (.45, .4), (.45, .45), (.45, .5), (.5, .4)),
            range(4), (5, 38, 60), enumerate(((0, 0), (.12, 0), (-.12, 0), (0, .1), (0, -.1))))):
        if n < 240 and (zone, t, j) == (1, 5, 1):
            continue  # fixed rating cases
        args = (f"feed{zone} --alternate-feeds --cg-x {cg[0]} --cg-y {cg[1]} "
                f"--onset {t} --winding {actual} --assumed-winding {assumed}")
        yield f"rating-{n:03d}", "winding", args, "", ""
    for kind in ("creep", "pitot-high", "combined", "load-error", "freeze"):
        for t in (20, 25, 30, 33, 40, 44, 47, 49, 51, 53, 55, 56, 58, 60, 65, 70, 80, 90):
            if (kind, t) in (("creep", 55), ("pitot-high", 49)):
                continue
            yield f"{kind}-{t}", "air-data", f"{kind} --onset {t}", "", ""


def verify_trace(key, text, meta, stride):
    rows = list(csv.DictReader(io.StringIO(text)))
    frames = int(meta["frames"])
    idx = list(range(0, frames, stride))
    if frames == FRAMES and idx[-1] != frames-1:
        idx.append(frames-1)
    require(len(rows) == len(idx), (key, len(rows), len(idx)))
    prev = None
    phases = []
    for k, row in zip(idx, rows):
        require(None not in row and len(row) == 70, (key, len(row)))
        vals = {name: float(v) for name, v in row.items() if name != "phase"}
        require(all(map(math.isfinite, vals.values())), key)
        require(vals["frame"] == k and abs(vals["time_s"]-.005*(k+1)) < 1e-7, (key, k))
        require(vals["votes"] in (3, 5, 6, 7) and 0 < vals["iterations"] <= 64, (key, k))
        require(0 <= vals["zone_kw"] <= 1000 and 0 <= vals["energy_kwh"] <= 65, (key, k))
        c = math.radians(vals["course_deg"])
        cross = ((vals["east_m"]-vals["path_e_m"])*math.cos(c)
                 -(vals["north_m"]-vals["path_n_m"])*math.sin(c))
        require(abs(cross-vals["cross_m"]) < 2.e-5 and abs(cross) <= 35.00001, (key, k, "track"))
        require(abs(vals["yaw_deg"]) <= 40.11 and abs(vals["course_deg"]) <= 30.00001, (key, k))
        require(0 <= vals["withheld_mps"] <= .5 and vals["withheld_N"] >= 0., (key, k))
        if row["phase"] != "retain":
            require(vals["withheld_N"] == 0., (key, k))
        if prev and row["phase"] in {"fixed", "forward", "abort", "retain"}:
            if prev["degraded"]:
                require(vals["course_deg"] == prev["course_deg"], (key, k, "frozen tangent"))
        vals["degraded"] = row["phase"] in {"fixed", "forward", "abort", "retain"}
        zone = [vals[f"z{i}_kw"] for i in range(4)]
        bus = [vals[f"bus{i}_kw"] for i in range(4)]
        require(min(zone+bus) >= 0 and max(zone) == vals["zone_kw"], (key, k, "power"))
        if prev:
            require(vals["bus_kwh"] >= prev["bus_kwh"], (key, k, "energy"))
        if key in {"feed-alt", "masked-alt", "masked-voltage", "silent-zone", "silent-alt"}:
            lost = (1000 if key == "feed-alt" else 7600)
            detected = k >= int(meta["fault"])
            require((bus[0] == 0.) == (k >= lost), (key, k, "connection"))
            require((zone[0] == 0.) == detected and int(vals["supply_lost"]) == int(detected),
                    (key, k, "detection"))
            if key == "feed-alt" and k == 1000:
                require(3500. < vals["t0"] < prev["t0"], (key, k, "residual thrust"))
        if not phases or phases[-1] != row["phase"]:
            phases.append(row["phase"])
        for j in range(6):
            a = vals[f"a{j}"]
            require(0 <= a <= 90.00001 and 0 <= vals[f"t{j}"] <= 7000., (key, k))
            if prev:
                dt = vals["time_s"]-prev["time_s"]
                require(abs(a-prev[f"a{j}"]) <= math.degrees(.45)*dt+2e-6, (key, k, j))
        for field in ("la", "ra", "lv", "rv"):
            require(abs(vals[field]) <= .6, (key, k, field))
        if prev:
            require(vals["energy_kwh"] >= prev["energy_kwh"], (key, k))
            if prev["air_flags"] and row["phase"] == "abort":
                require(vals["tilt_ref_deg"] <= prev["tilt_ref_deg"]+1e-6, (key, k, "unloading"))
        prev = vals
    if frames == FRAMES:
        require(abs(prev["bus_kwh"]-float(meta["bus_kwh"])) < 1.e-6 and
                abs(prev["energy_kwh"]-float(meta["kwh"])) < 1.e-6, key)
    if key == "nominal":
        require(phases == PHASES and all(int(r["votes"]) == 7 for r in rows), key)
        require(all(float(r["support"]) > .94 and float(r["tilt_deg"]) > 89.5
                    for r in rows if r["phase"] == "cruise"), "wing support")
        require(max(float(r["tilt_deg"]) for r in rows if r["phase"] == "final") < 1., "reconversion")
    if key == "jam0":
        angles = [float(row["a0"]) for row in rows if int(row["frame"]) >= 9600]
        require(max(angles) == min(angles) and angles[0] > 50 and phases[-1] == "fixed", key)
    if key == "loss0":
        require(phases[-1] == "forward" and float(rows[-1]["t0"]) == 0, key)
    if key == "height-pair":
        require(all(int(r["shared_down"]) == 7 for r in rows if int(r["frame"]) >= 7600), key)
    if key == "pitot-high":
        require(phases[-1] == "abort" and all(int(r["dp_disagree"]) == 7 for r in rows
                if int(r["frame"]) >= 7600), key)


def trial(binary, directory, case, profile="15-P"):
    key, group, args, result, status = case
    stride = 10
    want = key in TRACES
    cmd = [str(binary), *args.split(), *(["--stride", str(stride)] if want else ["--summary"])]
    run = subprocess.run(cmd, capture_output=True, timeout=60, text=True)
    require(run.stderr.startswith("TILT "), (key, run.stderr))
    m = dict(word.split("=") for word in run.stderr.split()[1:])
    require(m["case"] == args.split()[0] and m["outcome"] in RESULTS, (key, m))
    require(all(math.isfinite(float(v)) for k, v in m.items()
                if k not in ("case", "code", "outcome")), (key, m))
    n = int(m["frames"])
    if m["outcome"] == "STOP":
        require(0 <= n < FRAMES and run.returncode == 3 and m["code"] != "OK", (key, m))
        require(0 <= int(m["coast"]) <= 400, (key, m))
    else:
        require(n == FRAMES and run.returncode == 0 and m["code"] == "OK", (key, m))
        require(int(m["coast"]) == 0 and float(m["kwh"]) <= 65., (key, m))
    if result:
        require(result == m["outcome"] and m["code"] in status.split("|"), (key, m))
    if group == "regression":
        if result == "TRACK":
            require(float(m["max_h_error"]) < .3 and float(m["max_tilt"]) > 89.5, (key, m))
            if key == "adc-blend":
                # With a tailwind the nacelles do not stay fully forward.
                require(86. < float(m["cruise_min"]) < 87., (key, m))
            else:
                require(float(m["cruise_min"]) > 89.5, (key, m))
        if result == "ABORT":
            require(0 < int(m["abort"]) < FRAMES and abs(float(m["final_v"])) < .05 and
                    abs(float(m["final_h"])-12.) < .1 and float(m["max_h_error"]) < .8, (key, m))
        if result == "FORWARD":
            require((key == "masked-voltage" or int(m["fault"]) == 7603)
                    and float(m["hover_need"]) > 7700.
                    and abs(float(m["final_v"])-31.) < .1, (key, m))
        if key in {"feed-base", "feed-alt"}:
            require((int(m["fault"]), int(m["supply"])) == (1000, 1), m)
        if key in {"zone-pair", "zone-pair-alt"}:
            require((n, int(m["supply"])) == (7600, 3), m)
        if key in {"silent-zone", "silent-alt", "masked-voltage", "masked-alt"}:
            delay = int(m["fault"])-7600
            require(int(m["supply"]) == 1 and float(m["zone_error"]) > 290., m)
            require(11700 < delay < 11900 if key.startswith("silent") else delay == 8, m)
        if result == "RETAIN":
            require(int(m["fault"]) == (24403 if key == "lighter-descent" else 1003)
                    and abs(float(m["final_h"])-float(m["hold_h"])) < .01
                    and abs(float(m["final_v"])) < .01 and float(m["withheld_mps"]) < .1, m)
        if key == "late-loss":
            require(int(m["fault"]) == 1029 and n == 1029, m)
        if key == "rating-low":
            require(6980. < float(m["hover_need"]) < 7000. and int(m["limited"]) >= 40, m)
        if key == "rating-high":
            require(n < 1030 and int(m["supply"]) == 2, m)
        if key == "tight-descent":
            require(.48 < float(m["withheld_mps"]) <= .5, m)
        if key in {"turn-left", "turn-right"}:
            side = 1. if key == "turn-right" else -1.
            require(1007. < side*float(m["east"]) < 1009. and side*float(m["course"]) == 30.
                    and float(m["max_cross"]) < .2, m)
        if key == "crosswind":
            require(float(m["max_cross"]) < .2, m)
        if key == "no-crab":
            require(20. < float(m["max_cross"]) < 24., m)
        if key == "adc-raw":
            # Raw pressure is the deliberate negative control. Pin the
            # first lost quorum and rejected votes separately for each loop.
            expected = (4543, 7) if profile.endswith("-PID") else (
                (4544, 8) if profile == "15-P" else (4552, 12))
            require((n, int(m["rejected"])) == expected and int(m["alert"]) == 4536, m)
        if key == "adc-blend":
            require(int(m["rejected"]) == 0 and float(m["max_cross"]) < .2, m)
        if key == "shear-bias":
            require(11040 <= int(m["side_rejected"]) <= 11070 and int(m["air_flags"]) & 16, m)
        elif key.startswith("shear"):
            require(int(m["side_rejected"]) == -1, m)
        if key in {"shear", "shear-small"}:
            require(float(m["max_cross"]) < .6, m)
        if key in {"shear-hold", "shear-bias"}:
            require(2. < float(m["max_cross"]) < 3., m)
        if key == "wind-hold":
            require(float(m["yaw_error"]) < 2., m)
        if key == "wind-follow":
            yaw = float(m["yaw_error"])
            if profile.endswith("-PID"):
                require(8. < yaw < 8.8 and int(m["abort"]) == 8294, m)
            else:
                require(yaw > 9., m)
        if key == "jam-delayed":
            require(22400 <= int(m["fault"]) < 22800 and abs(float(m["final_v"])) < .1, m)
        elif result == "FIXED":
            require(int(m["fault"]) == 9608 and 50. < float(m["final_v"]) < 52. and
                    float(m["max_h_error"]) < .3, (key, m))
        if result == "LATENT":
            require(int(m["fault"]) == -1, (key, m))
        if result == "STOP":
            if key == "loss-hover":
                require(220 < int(m["coast"]) < 260, (key, "open-loop validity ended early"))
            else:
                require(int(m["coast"]) == 400, (key, m))
        if key in {"power", "height-all", "tracker", "command-pair", "blocked"}:
            require(n == 7600, (key, m))
        if key == "nominal":
            require(int(m["alert"]) == -1 and int(m["limited"]) == 0, m)
        if key in {"pitot-high", "combined", "load-error", "stale"}:
            require(int(m["abort"]) == 7600 and float(m["max_tilt"]) < 20., m)
        if key == "spi":
            require(int(m["rejected"]) == 20, m)
        if key == "loss-pair":
            require(float(m["coast_dh"]) > 5., "two-loss hold consequence disappeared")
    if want:
        verify_trace(key, run.stdout, m, stride)
        if directory:
            (directory/(key+".csv")).write_text(run.stdout, encoding="ascii", newline="\n")
    else:
        require(not run.stdout, (key, "unexpected output"))
    return {"id": key, "group": group, "arguments": args, **m}


def run(binary, out=None, full=False, jobs=2):
    if out:
        out.mkdir(parents=True, exist_ok=False)
    binary = binary.resolve(strict=True)
    profile = subprocess.check_output([binary, "--profile"], text=True, timeout=10).strip()
    require(profile in {f"{n}-{loop}" for n in (15, 22, 24) for loop in ("P", "PID")}, profile)
    print("Tilt profile", profile)
    tests = list(suite(full))
    require(len(tests) == len({t[0] for t in tests}) == len({t[2] for t in tests}), "duplicate ID")
    with ThreadPoolExecutor(max_workers=jobs) as workers:
        results = list(workers.map(lambda case: trial(binary, out, case, profile), tests))
    nominal = results[0]
    for item in results:
        if item["id"].startswith("rk"):
            for key in ("north", "final_v", "final_h", "max_h_error"):
                require(abs(float(item[key])-float(nominal[key])) < .02, (item, key))
    invalid = ([], ["jam6"], ["surface4"], ["feed4"],
                 ["feed0", "--winding", ".19"], ["feed0", "--assumed-winding", ".71"],
                 ["loss0", "--thrust-tau", ".01"], ["nominal", "--delayed-loss"],
                 ["nominal", "--turn", "31"], ["nominal", "--shear", "-9"],
                 ["nominal", "--hold-wind", "--follow-wind"], ["nominal", "--side-bias", "inf"],
                 ["feed1", "--alternate-feeds", "--alternate-feeds"], ["nominal", "--stride", "0"],
                 ["nominal", "--mass", "nan"], ["nominal", "--speed", "76"],
                 ["jam1", "--onset", "138"], ["nominal", "--force-return"],
                 ["loss0", "--hold-schedule"], ["nominal", "--wind-n", "5", "--wind-n", "7"])
    for args in invalid:
        err = subprocess.run([binary, *args], capture_output=True, timeout=10)
        require(err.returncode == 2 and not err.stdout, args)
    if out:
        with (out/"summary.csv").open("w", newline="", encoding="ascii") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(results[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(results)
    for group in dict.fromkeys(r["group"] for r in results):
        print(group, dict(Counter(r["outcome"] for r in results if r["group"] == group)))
    print(f"Verified {len(regression())} regression cases, {len(TRACES)} trace audits, "
          f"{len(invalid)} invalid calls and {len(results)-len(regression())} exploratory trials.")
    print("SIL outcomes", dict(Counter(r["outcome"] for r in results)))
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--out", type=Path, help="New directory for traces and summaries")
    parser.add_argument("--full", action="store_true")
    parser.add_argument("--jobs", type=int, choices=range(1, 9), default=2)
    opts = parser.parse_args()
    run(opts.binary, opts.out, opts.full, opts.jobs)
