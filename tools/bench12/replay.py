# SPDX-License-Identifier: GPL-3.0-or-later
"""Join trace diagnostics to the verified binary frames. Standard library only."""
import argparse
import csv
import hashlib
import io
import json
import math
import os
from pathlib import Path
import struct
import subprocess
from concurrent.futures import ThreadPoolExecutor

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
DOC = ROOT / "docs/v012"
DATA = DOC / "data"
STATE = struct.Struct(">8I45d")
HEADER = """frame time_s commit stage flight phase offer_mask permit_a permit_b path_a path_b vote_mask
selected ready_ends no_pair_ends split_ends accepted lost rejected crc old_frame epoch time conflict_mask
fast_fault window_fault stale_grant replayed_grant echo_fault uncommanded offline pressure_ok air_flags
height_m speed_mps tilt_deg energy_kwh end0 end1 end2 end3 end4 end5 end6 end7 end8 end9
nav_mask imu_ok baro_ok mag_ok gnss_ok dp_ok imu_io baro_io mag_io gnss_io dp_io baro_age_us mag_age_us
gnss_age_us nav_height_m nav_roll_deg nav_pitch_deg nav_yaw_deg force_N roll_Nm pitch_Nm yaw_Nm""".split()
PHASE = ("hover climb level outbound cruise inbound stabilize descent final abort forward fixed retain").split()
GROUPS = [("thrust", 6), ("tilt", 6), ("surface", 4)]
COMMAND = [f"{kind}_{name}_{n}" for kind in ("actual", "target") for name, count in GROUPS for n in range(count)]
TEXT = {"stage", "flight", "phase"}
REAL = set("time_s height_m speed_mps tilt_deg energy_kwh nav_height_m nav_roll_deg nav_pitch_deg "
           "nav_yaw_deg force_N roll_Nm pitch_Nm yaw_Nm".split())
BEGIN, END = '<script id="records" type="application/json">', '</script>'


def need(value, reason):
    if not value:
        raise ValueError(reason)


def table(path):
    with path.open(encoding="ascii", newline="") as file:
        return list(csv.DictReader(file))


def check_reference():
    cases = table(DATA / "missions.csv")
    by_name = {r["case"]: r for r in cases}
    need(len(cases) == len(by_name) == 42, "case population")
    need(sum(int(r["committed"]) for r in cases) == 778894, "frames")
    need(sum(r["stage"] != "OK" for r in cases) == 15, "stops")
    need(sum(r["phase"] == "abort" and r["stage"] == "OK" for r in cases) == 2, "aborts")
    for key in ("alternate", "path-a", "path-b", "crc-a", "replay-a", "duplicate", "reverse", "slip"):
        need(by_name[key]["state_sha256"] == by_name["nominal"]["state_sha256"], ("unexpected effect", key))
    for key in ("height", "i2c-common", "branch-baro", "branch-mag", "loss0"):
        need(by_name[key]["stage"] == "FLIGHT", key)
    need((by_name["split"]["split_ends"], by_name["gap"]["no_pair_ends"]) == ("512", "16"), "end masks")
    partitions = table(DATA / "partitions.csv")
    need(len(partitions) == 84 and {(r["family"], r["case"]) for r in partitions} ==
         {(i, name) for name in by_name for i in ("653", "178")}, "family coverage")
    for r in partitions:
        base = by_name[r["case"]]
        stop = int(base["stage"] != "OK")
        count = int(base["committed"])
        need(all(r[x] == base[x] for x in ("state_sha256", "state_bytes", "committed")) and
             int(r["state_bytes"]) == count * STATE.size and int(r["clock_checks"]) == 5*count + 2*stop and
             r["last_stage"] == base["stage"] and r["last_flight"] == base["flight"] and
             int(r["discarded"]) == int(r["hm"]) == stop and r["epoch"] == "1" and
             r["prepared"] == r["diagnostics"] == r["committed"], ("partition", r))
    inj = table(DATA / "injections.csv")
    need(len(inj) == 20, "fault cases")
    for a, b in zip(inj[:10], inj[10:], strict=True):
        need(a.pop("family") == "653" and b.pop("family") == "178" and a == b, "injection disagreement")
    return cases


def parse(value, key):
    if not value:
        return None
    if key in TEXT:
        return value
    result = float(value) if key in REAL else int(value)
    need(math.isfinite(result), (key, value))
    return result


def read_case(build, states, case, stride):
    exe = build / ("triplex_bench.exe" if os.name == "nt" else "triplex_bench")
    name = case["case"]
    code = 0 if case["stage"] == "OK" else 3

    def run(*args):
        p = subprocess.run([exe, name, *args], capture_output=True, timeout=180)
        need(p.returncode == code, (name, p.returncode, p.stderr[:300]))
        return p.stdout

    stream = (states / (name + ".bin")).read_bytes() if states else run("--states")
    need(hashlib.sha256(stream).hexdigest() == case["state_sha256"] and
         len(stream) == int(case["state_bytes"]), (name, "use OPENTRIPLEX_REPLAY_MATH=ON"))
    csv_rows = csv.DictReader(io.StringIO(run("--details", "--stride", str(stride)).decode("ascii")))
    need(csv_rows.fieldnames == HEADER, "unknown trace schema")
    output = []
    for row in csv_rows:
        need(None not in row and None not in row.values(), "bad columns")
        tick = [parse(row[k], k) for k in HEADER]
        k = tick[0]
        if tick[2]:
            data = STATE.unpack_from(stream, k * STATE.size)
            need((k, tick[5], tick[11], tick[12], tick[32]) == (data[0], PHASE[data[1]], *data[2:5]),
                 ("state header", name, k))
            for key, observed in (("height_m", -data[10]), ("speed_mps", data[11]),
                                  ("tilt_deg", math.degrees(sum(data[27:33])/6.))):
                need(abs(float(row[key])-observed) < 6e-8, (name, k, key, observed, row[key]))
            for start in (21, 37):
                tick.extend(round(x, 2) for x in data[start:start+6])
                tick.extend(round(math.degrees(x), 3) for x in data[start+6:start+16])
        else:
            tick.extend([None] * len(COMMAND))
        output.append(tick)
    validate(case, output)
    return output


def validate(case, samples):
    name = case["case"]
    commits = int(case["committed"])
    last = int(case["last_attempt"])
    need(samples[0][0] == 0 and samples[-1][0] == last and any(row[0] == int(case["onset"]) for row in samples),
         ("sample range", name))
    need(any(row[0] == 3 and row[49] == 7 for row in samples), (name, "missing first barometer read"))
    need(samples[-1][3:6] == [case[k] for k in ("stage", "flight", "phase")], (name, samples[-1][:6]))
    prior = -1
    for s in samples:
        d = dict(zip(HEADER + COMMAND, s, strict=True))
        k = d["frame"]
        commit = d["commit"]
        need(prior < k <= last and commit == int(k < commits), ("order", name, k))
        need(abs(d["time_s"] - (k+commit)*.005) < 1e-9, ("virtual time", name, k))
        need(all(not isinstance(x, float) or math.isfinite(x) for x in s), (name, k, "nonfinite"))
        if commit:
            need(None not in s and d["ready_ends"] == 1023 and d["stage"] == "OK" and d["flight"] == "OK",
                 ("partial", name, k))
            need(d["vote_mask"] in (3, 5, 6, 7) and d["vote_mask"] & (1 << d["selected"]) and
                 all(d[f"end{i}"] == d["vote_mask"] for i in range(10)), ("ballot", name, k))
            need(not (d["offline"] & d["nav_mask"]) and not (d["offer_mask"] & ~d["nav_mask"]),
                 ("navigation", name, k))
            for sensor in ("imu", "baro", "mag", "gnss", "dp"):
                ok, fail = d[sensor+"_ok"], d[sensor+"_io"]
                need(0 <= ok < 8 and 0 <= fail < 8 and not (ok & fail), ("sensor", sensor, name, k))
            need(abs(sum(d[f"actual_tilt_{i}"] for i in range(6))/6 - d["tilt_deg"]) < .00051,
                 ("tilt", name, k))
        else:
            need(k == last and d["stage"] != "OK" and not d["vote_mask"] and d["selected"] == 3 and
                 all(x is None for x in s[47:]), ("stale data on refused frame", name, k))
        prior = k
    if name == "spi":
        votes = {s[0]: s[11] for s in samples}
        need((votes[199], votes[200], votes[219], votes[220]) == (7, 5, 5, 7), "SPI re-entry")


def payload(data):
    return json.dumps(data, ensure_ascii=False, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--build", type=Path, help="Re-run a strict build")
    p.add_argument("--states", type=Path, help="Optional output of campaign.py --states")
    p.add_argument("--jobs", type=int, choices=range(1, 9), default=2)
    p.add_argument("--write", action="store_true", help="Regenerate checked-in page from live binaries")
    p.add_argument("--page", type=Path, default=DOC / "Replay.html", help="Path to write or check")
    options = p.parse_args()
    if not options.build and (options.write or options.states):
        p.error("--write and --states require --build")
    cases = check_reference()
    if options.build:
        with ThreadPoolExecutor(max_workers=options.jobs) as pool:
            rows = dict(zip((c["case"] for c in cases),
                        pool.map(lambda c: read_case(options.build.resolve(), options.states, c, 400), cases),
                        strict=True))
    else:
        raw = options.page.read_text("utf8").split(BEGIN, 1)[1].split(END, 1)[0]
        rows = json.loads(raw)["frames"]
        need(list(rows) == [r["case"] for r in cases], "mission ordering")
        for case in cases:
            validate(case, rows[case["case"]])
    labels = json.loads((HERE / "cases.json").read_text("utf8"))
    need(set(labels) == set(rows) and all(len(v) == 2 and all(v) for v in labels.values()), "case descriptions")
    data = dict(keys=HEADER + COMMAND, cases=cases, labels=labels, frames=rows)
    template = (HERE / "page.html").read_text("utf8")
    need(template.count("{{RECORDS}}") == 1, "ambiguous template")
    output = template.replace("{{RECORDS}}", BEGIN + payload(data) + END).encode("utf8")
    if options.write:
        options.page.write_bytes(output)
    need(options.page.read_bytes() == output, "Replay differs")
    print("Flight traces", len(rows), "samples", sum(map(len, rows.values())), "bytes", len(output))


if __name__ == "__main__":
    main()
