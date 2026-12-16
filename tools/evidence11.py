"""Extract compact study data or independently check the v0.11 snapshot."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil

import authority11
import common_power11
import outages11
import pad11
import restarts11
import tilt11
import windows11

ROOT = Path(__file__).resolve().parents[1]
SNAPSHOT = ROOT/"docs/v011/data"
FILES = {
    "pad.csv": "pad/summary.csv", "layout.csv": "host/layout.csv",
    "tilt.csv": "tilt/summary.csv", "height.csv": "height/summary.csv",
    "outages.csv": "sources/outages.csv", "cuts.csv": "sources/cuts.csv",
    "power.csv": "power.csv", "authority.csv": "authority.csv",
    "restarts.csv": "restarts.csv", "paired.csv": "paired.csv",
    "windows.csv": "windows.csv", "partitions.csv": "host/partitions.csv", "elapsed.csv": "host/elapsed.csv",
}
TALLY = dict(TRACK=885, ABORT=340, STOP=265, FIXED=98, FORWARD=124, LATENT=33, MISS=97, RETAIN=97)
FIELDS = ("frame phase north_m east_m height_m track_mps tilt_deg support z0_kw bus0_kw "
          "cross_m zone_kw votes height_ref_m speed_ref_mps tilt_ref_deg "
          "pitot_mps air_ref_mps air_flags supply_lost").split()
COMMON = "frame down_m reference_m shared_down_mask".split()
PAD = "frame down_m reference_m pad_m target_down_m conflict".split()


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def read(path):
    with path.open("r", newline="", encoding="utf-8-sig") as stream:
        rows = list(csv.DictReader(stream))
    require(all(None not in r and None not in r.values() for r in rows), path)
    return rows


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def normalized(rows):
    return [{k: str(v) for k, v in row.items()} for row in rows]


def stream_data(raw, dest):
    # Keep 0.5 s in ordinary flight plus the 50 ms samples surrounding
    # discrete changes. The CSV summaries always use all accepted frames.
    flight, height = {}, {}
    for row in read(dest/"tilt.csv"):
        key = row["id"]
        if key not in tilt11.TRACES:
            continue
        trace = raw/"tilt"/(key+".csv")
        tilt11.verify_trace(key, trace.read_text(encoding="ascii"), row, 10)
        series = read(trace)
        values = []
        events = [int(row[x]) for x in ("abort", "alert", "fault", "frames")]
        # Downsample at fixed display intervals. Include samples adjacent
        # to supply transitions even if the voltage indication was masked.
        events += [7600, 1000] if key.startswith(("silent", "masked", "feed", "rating")) else []
        events += [int(s["frame"]) for i, s in enumerate(series)
                   if i and s["supply_lost"] != series[i-1]["supply_lost"]]
        for i, sample in enumerate(series):
            k = int(sample["frame"])
            if (k % 100 == 0 or i+1 == len(series) or sample["phase"] != series[i-1]["phase"]
                    or any(t >= 0 and abs(k-t) <= 50 for t in events)):
                data = [k, sample["phase"]]
                for name in FIELDS[2:]:
                    number = float(sample[name])
                    data.append(int(number) if number.is_integer() else round(number, 5))
                values.append(data)
        flight[key] = values
    for row in read(dest/"height.csv"):
        key = row["id"]
        trace = raw/"height"/(key+".csv")
        if not trace.exists():
            continue
        series = read(trace)
        height[key] = [[int(r["frame"]), float(r["down_m"]), float(r["reference_m"]),
                        int(r["shared_down_mask"])] for i, r in enumerate(series)
                       if i % 10 == 0 or i == len(series)-1]
    pad = {}
    for key in sorted(pad11.TRACES):
        series = read(raw/"pad"/(key+".csv"))
        pad[key] = [[int(r["frame"]), *(round(float(r[x]), 6) for x in PAD[1:-1]), int(r["conflict"])]
                    for i, r in enumerate(series) if i % 10 == 0 or i == len(series)-1]
    results = {"fields": FIELDS, "common_fields": COMMON, "pad_fields": PAD,
               "flight": flight, "height": height, "pad": pad}
    (dest/"series.json").write_text(json.dumps(results, separators=(",", ":"), allow_nan=False)+"\n",
                                    encoding="ascii", newline="\n")


def extract(raw, dest):
    dest.mkdir(parents=True, exist_ok=False)
    for name, source in FILES.items():
        shutil.copyfile(raw/source, dest/name)
    stream_data(raw, dest)
    files = sorted([*FILES, "series.json"])
    (dest/"SHA256SUMS").write_text("".join(digest(dest/f)+"  "+f+"\n" for f in files),
                                   encoding="ascii", newline="\n")


def verify_flight(rows):
    require(Counter(row["outcome"] for row in rows) == TALLY, "SIL outcomes")
    require(len(rows) == len({r["id"] for r in rows}) == 1939, "trial IDs")
    for r, case in zip(rows, tilt11.suite(True), strict=True):
        key, group, args, result, code = case
        require((r["id"], r["group"], r["arguments"]) == (key, group, args), key)
        if result:
            require((result == r["outcome"] and r["code"] in code.split("|")), key)
        require(all(math.isfinite(float(v)) for k, v in r.items()
                    if k not in ("id", "group", "arguments", "case", "code", "outcome")), key)
        if r["outcome"] == "STOP":
            require(int(r["frames"]) < 27600 and 0 <= int(r["coast"]) <= 400
                    and r["code"] != "OK", key)
        else:
            require(int(r["frames"]) == 27600 and int(r["coast"]) == 0 and r["code"] == "OK", key)
    require(sum(r["outcome"] == "STOP" and int(r["coast"]) < 400 for r in rows) == 29, "coast")
    require(sum(r["code"] == "NO_EXIT" for r in rows) == 130, "no exit")
    winding = {}
    for r in rows:
        args = r["arguments"].split()
        if "--winding" in args:
            a = float(args[args.index("--winding")+1])
            b = float(args[args.index("--assumed-winding")+1])
            winding.setdefault((a, b), Counter())[r["outcome"]] += 1
    require(len(winding) == 8 and all(sum(c.values()) == 60 for c in winding.values()), "winding grid")
    require(winding[.4, .5] == {"STOP": 40, "TRACK": 20} and winding[.4, .4] == {"TRACK": 60},
            "derating comparison")
    return winding


def verify_host(host, elapsed):
    req = {"vxworks653": 92, "integrity178": 93}
    require(Counter(r["family"] for r in host) == req, "host case count")
    first = {}
    for family, count in req.items():
        cases = {r["case"]: r for r in host if r["family"] == family}
        require(len(cases) == count and sum(int(r["committed"]) for r in cases.values()) == 333279, family)
        require(cases["tilt_late"]["committed"] == "9800" and
                cases["tilt_supply_late"]["discarded"] == "1", "late rollback")
        require(cases["tilt_supply"]["signature"] == cases["tilt_checked"]["signature"]
                and cases["tilt_checked"]["checked"] == "138000", "dual-clock nominal")
        require(cases["tilt_checked_pre"]["discarded"] == "1"
                and cases["tilt_checked_pre"]["committed"] == "7608"
                and cases["tilt_checked_pre"]["after_commit"] == "0"
                and cases["tilt_checked_post"]["after_commit"] == "1"
                and cases["tilt_checked_post"]["committed"] == "7609"
                and cases["tilt_checked_post"]["discarded"] == "0", "dual-clock disposition")
        for key, row in cases.items():
            if key not in ("last_prepare", "inexact"):
                equivalent = {k: v for k, v in row.items() if k not in ("family", "fixture")}
                if key == "overflow_ticks":
                    expected = ("10", "0") if family == "vxworks653" else ("8", "1")
                    require((equivalent.pop("status"), equivalent.pop("cause")) == expected, key)
                require(first.setdefault(key, equivalent) == equivalent, key)
    require(len(first) == 91, "receipt equivalence")
    require(len(elapsed) > 0, "need host measurements")
    ids = set()
    repeats = max(int(r["repeat"]) for r in elapsed)
    require(1 <= repeats <= 10, "elapsed repeats")
    full = {(r["family"], r["case"]) for r in host if int(r["committed"]) == 27600}
    require(len(full) == 20, "timed scenario set")
    for r in elapsed:
        identity = (r["family"], r["case"], r["repeat"])
        require(identity not in ids and r["family"] in req and int(r["frames"]) == 27600, identity)
        require(0 <= int(r["median_ns"]) <= int(r["p99_ns"]) <= int(r["peak_ns"]), identity)
        require(0 <= int(r["peak_frame"]) < 27600 and 0 <= int(r["at_least_3500us"]) <= 27600
                and (int(r["peak_ns"]) >= 3500000) == (int(r["at_least_3500us"]) > 0), identity)
        ids.add(identity)
    require(ids == {(fam, key, str(i+1)) for fam, key in full for i in range(repeats)},
            "elapsed cases missing or repeated")


def verify(dest):
    files = sorted([*FILES, "series.json"])
    require((dest/"SHA256SUMS").read_text(encoding="ascii").splitlines() ==
            [digest(dest/f)+"  "+f for f in files], "study file integrity")
    flights = read(dest/"tilt.csv")
    verify_flight(flights)
    heights = read(dest/"height.csv")
    require(len(heights) == len(set(r["id"] for r in heights)) == 125, "height scenarios")
    cases = {r["id"]: r for r in heights}
    require(sum(r["reason"] != "0" for r in heights) == 8, "CCF stops")
    require(float(cases["guarded_datum"]["peak_up"]) > 1. and
            float(cases["guarded_step"]["peak_up"]) < .003 and
            float(cases["legacy_step"]["peak_up"]) > 1., "retain common reference failure")
    cuts = outages11.check(read(dest/"outages.csv"))
    require(normalized(cuts) == read(dest/"cuts.csv"), "minimal cut enumeration")
    require(normalized(common_power11.screen()) == read(dest/"power.csv"), "exact power certificates")
    require(normalized(authority11.sizing()) == read(dest/"authority.csv"), "rating thresholds")
    pad_rows = read(dest/"pad.csv")
    pad11.audit(pad_rows)
    pad = {r["id"]: r for r in pad_rows}
    require(abs(float(pad["baseline_datum"]["peak_m"])-float(cases["guarded_datum"]["peak_up"])) < 1e-7
            and float(pad["locked_coupled"]["peak_m"]) > 1., "reference consistency")
    layout = read(dest/"layout.csv")
    require(len(layout) == 2 and {l["family"] for l in layout} == {"vxworks653", "integrity178"},
            "profile layout")
    for l in layout:
        require(int(l["stack_units"])*int(l["stack_unit_bytes"]) == 65536 and
                int(l["tilt_storage"]) >= 2*int(l["tilt_image"]) and
                int(l["hover_storage"]) >= 2*int(l["hover_image"]), "host storage")
    restarts11.audit(read(dest/"restarts.csv"))
    windows11.audit(read(dest/"windows.csv"))
    host = read(dest/"partitions.csv")
    verify_host(host, read(dest/"elapsed.csv"))
    paired = read(dest/"paired.csv")
    required = {r["case"]: r["committed"] for r in host if r["case"].startswith("tilt")}
    require(len(paired) == 19 and {r["case"]: r["committed"] for r in paired} == required,
            "missing or incorrect committed prefixes")
    require(sum(map(int, required.values())) == 332429 and len({r["direct_args"] for r in paired}) == 12,
            "paired test coverage")
    for r in paired:
        d = r["direct_prefix_sha256"]
        require(len(d) == 64 and all(s in "0123456789abcdef" for s in d)
                and d == r["vxworks653_sha256"] == r["integrity178_sha256"]
                and r["bytes_per_frame"] == "392"
                and int(r["committed"]) <= int(r["direct_frames"]) <= 27600, r["case"])
    data = json.loads((dest/"series.json").read_text(encoding="ascii"))
    require(data["fields"] == FIELDS and data["common_fields"] == COMMON and
            set(data["flight"]) == tilt11.TRACES and len(data["height"]) == 17, "series keys")
    require(data["pad_fields"] == PAD and set(data["pad"]) == pad11.TRACES, "pad traces")
    for group, columns, records in (("height", COMMON, heights), ("flight", FIELDS, flights),
                                    ("pad", PAD, pad_rows)):
        lookup = {r["id"]: int(r["frames"]) for r in records}
        for key, series in data[group].items():
            last = -1
            for row in series:
                require(len(row) == len(columns) and last < row[0] < lookup[key], (group, key, row[0]))
                last = row[0]
            require(series[0][0] == 0 and last >= lookup[key]-10, (key, "coverage"))
    print("PASS v0.11 host records, offline traces, exact sizing bounds and adverse outcomes")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--extract", type=Path, help="Fresh raw tree generated by study11.py")
    p.add_argument("--data", type=Path, default=SNAPSHOT)
    a = p.parse_args()
    if a.extract:
        extract(a.extract, a.data)
    verify(a.data)
