# SPDX-License-Identifier: GPL-3.0-or-later
"""Numeric projection of the verified cutoff and station-loss experiments."""
import csv
import hashlib
import io
import json
import math
import re

if __package__:
    from . import build
else:
    import build


CUTOFF = ("latch-edge", "latch-miss", "latch-recover", "latch-reboot", "latch-common")
LOSS = ("loss-during-climb", "loss-latched", "loss-feedforward", "loss-latched-feedforward")
CASES = CUTOFF + LOSS
LENGTHS = (225,) * len(CUTOFF) + (1528, 1526, 1530, 1529)
require = build.require


def force(x):
    require(type(x) in (float, int) and math.isfinite(x) and 0. <= x <= 7000.)
    return x


def sample(item, row, display, k, station):
    """Match fields across the trace and the validated single-run display."""
    require(type(item["frame"]) is int and item["frame"] == k == int(row["frame"]))
    command = item["command"]
    plant = item["plant"]
    require(len(command) == 16 and len(plant) == 39 and plant[0] == k + 1)
    end = item["end"][station]
    seen, eligible, votes, selected, rejected, stale, late, reboot, blocked, holds = end[:10]
    require(len(end) == 15 and all(type(x) is int for x in end[:13]))
    require(0 <= late <= rejected <= 24 and 0 <= reboot <= 7 and stale == 0)
    require(0 <= max(seen, eligible, votes, blocked) <= 7 and min(seen, eligible, votes, blocked) >= 0)
    require(0 <= selected <= 3 and 0 <= holds <= k + 1)
    packed = seen | eligible << 3 | votes << 6 | selected << 9 | blocked << 11 | holds << 14
    require(packed == display[10 + station] and force(end[13]) == force(command[station]))
    actual = force(plant[19 + station])
    require(-plant[5] == display[0] and plant[8] == display[1])
    if station == 4:
        pending = item["pending"]
        require(type(pending) is int and 0 <= pending == int(row["pending"]) <= 180)
        require(reboot == int(row["new_boot4"]) and late == int(row["late"]))
        rejoined = int(row["revalidated"])
        require(rejoined in (0, 16) and (not rejoined or votes == 7))
        return [seen, eligible, votes, holds, pending, late, reboot, int(bool(rejoined)),
                display[31], command[station], actual]
    return [display[0], display[1], command[station], actual, int(bool(display[6])),
            int(bool(display[20])), int(bool(display[21]))]


def project(folder, name, data):
    """Only called after the lab has verified the run and canonical scenario."""
    i = CASES.index(name)
    title, outcome, rows = data
    require(title == build.PUBLIC.index(name) and len(rows) == LENGTHS[i])
    require(outcome == int(name in LOSS))
    before = build.records.validate_case(folder)
    raw = build.read(folder, "scenario.json", 131072)
    require(build.public_title(name, raw) == title)
    summary = build.read(folder, "summary.csv", 32 * 1024 * 1024)
    receipt = json.loads(build.read(folder, "receipt.json", 131072), object_pairs_hook=build.unique)
    require(receipt["summary_sha256"] == hashlib.sha256(summary).hexdigest() and
            receipt["scenario_sha256"] == hashlib.sha256(raw).hexdigest())
    reader = csv.DictReader(io.StringIO(summary.decode("ascii"), newline=""), strict=True)
    trace = hashlib.sha256()
    series = []
    with (folder / "trace.jsonl").open("rb") as stream:
        for k, row in enumerate(rows):
            line = stream.readline(32769)
            require(0 < len(line) <= 32768 and len(row) == 33)
            trace.update(line)
            item = json.loads(line, object_pairs_hook=build.unique)
            series.append(sample(item, next(reader, {}), row, k, 4 if name in CUTOFF else 0))
        require(not stream.read(1) and next(reader, None) is None)
    require(receipt["trace_sha256"] == trace.hexdigest() and before == build.records.validate_case(folder))
    return series


def render(records):
    require(set(records) == set(CASES))
    for name, size in zip(CASES, LENGTHS, strict=True):
        rows = records[name]
        require(len(rows) == size and all(len(row) == (11 if name in CUTOFF else 7) for row in rows))
        require(all(type(value) in (int, float) and math.isfinite(value) for row in rows for value in row))
        if name in LOSS:
            require(rows[-2][0] > -.75 >= rows[-1][0])
    payload = json.dumps([records[key] for key in CASES], separators=(",", ":"), allow_nan=False)
    require(re.fullmatch(r"[0-9e+.,\[\]-]+", payload))
    template = (build.HERE / "timing.html.in").read_text(encoding="utf-8")
    css = (build.HERE / "timing.css").read_text(encoding="utf-8")
    js = (build.HERE / "timing.js").read_text(encoding="utf-8")
    js = js.replace("/*NAMES*/[]", json.dumps(CASES)).replace("/*SERIES*/[]", payload)
    return (template.replace("@CSSHASH@", build.digest(css)).replace("@JSHASH@", build.digest(js))
            .replace("@CSS@", css).replace("@JS@", js))
