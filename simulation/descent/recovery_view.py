# SPDX-License-Identifier: GPL-3.0-or-later
"""Project the audited recovery study into one offline, bilingual comparison."""

import csv
import hashlib
import io
import json
import math
import re
import sys

from conditions import DISTRIBUTED, HERE, require
import metrics
import recovery_cases as cases
import recovery_metrics as report

sys.path[:0] = [str(DISTRIBUTED), str(HERE.parent)]
try:
    from ballot import edges
    from study_files import outside, read_local
    from view import digest, number, project_row as descent_row
finally:
    del sys.path[:2]


LEAD = 120
PAIR = ("split-sources-rate", "paired-sources-rate")
CHANGE = 936
NAMES = frozenset(name for name, (group, _) in cases.catalog().items() if group.name in cases.QUICK)
PLOTS = ("down_mps", "crossing_s", "peak_rate_error_mps")
COUNTS = ("attempts", "steps", *cases.FIRST, *cases.COUNTS, *report.TIMES, "rate_ready_lane_frames",
          "rate_used_frames", "rate_selected_frames", "post_clear_frames", "derated_steps",
          "max_hold_frames", "source_switch_frames")
SAFE = re.compile(r'[\[\]{}":,a-zA-Z0-9_.+-]+')


def selection(vectors):
    expected = cases.select(full=len(vectors) > len(NAMES))
    require(list(vectors) == expected, "view requires the standard or full recovery study")


def destination(path, root, build, vectors):
    selection(vectors)
    outside(path.parent)
    require(path.suffix.lower() == ".html" and path.parent.is_dir() and
            not any(path.resolve().is_relative_to(d.resolve()) for d in (root, build)),
            "choose a new HTML file outside the evidence, build and source trees")
    try:
        path.lstat()
    except FileNotFoundError:
        return
    raise ValueError("view destination exists")


def integer(n, high):
    require(type(n) is int and 0 <= n <= high, "invalid display field")
    return n


def backup(values, active, source):
    """Return a disposition and the available speed, never a replacement for a missing reading."""
    if values is None:
        return [0, None]
    require(type(values) is list and len(values) == 9, "incomplete rate sample")
    for x, high in zip(values, (1, 40, 1600, 1, 1, 1, 1)):
        integer(x, high)
    anchored, clean, age, ready, used, refused, recovered, integral, output = values
    require(ready == int(age >= 3) and used == int(ready and active in (1, 8) and source == 2)
            and (not age or anchored and clean == 40) and bool(age)+refused+recovered <= 1
            and type(integral) is type(output) is float and math.isfinite(integral) and math.isfinite(output)
            and (age or output == 0.) and (anchored or integral == 0.), "bad rate disposition")
    if refused or recovered:
        return [6 if refused else 7, None]
    if ready:
        return [5 if used else 4, round(output, 5)]
    return [3 if age else 2 if anchored else 1, None]


def project_row(item, row, k, enabled, pair=False):
    """Keep actuator requests on a numerical stop, but omit all uncommitted motion."""
    base = descent_row(item, row, k, True)
    statuses = item["status"]
    rates = item.get("rate_backup")
    require(len(statuses) == len(item["coast"]) == len(item["height_source"]) == 3
            and len(item["command"]) == 16
            and (type(rates) is list and len(rates) == 3 if enabled else "rate_backup" not in item)
            and 0 <= int(row["reboot"]) <= 7, "bad recovery lane count")
    sent = sum((status == 0) << i for i, status in enumerate(statuses))
    require(int(row["sent"]) == sent, "publication mismatch")
    lanes = []
    for i, code in enumerate(statuses):
        integer(code, 5)
        active, source = base[4+i], integer(item["height_source"][i], 2)
        require(code != 4 and type(active) is int and (code == 0) == (active != -1) and
                (not enabled or rates[i] is not None), "inconsistent publication")
        coast = item["coast"][i]
        age = integer(coast[1], 100) if integer(coast[0], 1) else None
        disposition = backup(rates[i] if enabled else None, active, source)
        lanes.append([code, active, source, age, *disposition])
    winners = []
    for j, end in enumerate(item["end"][:6]):
        votes, winner = integer(end[2], 7), integer(end[3], 3)
        require((not votes and winner == 3) or
                (winner < 3 and votes & sent == votes and votes & (1 << winner)),
                "invalid propulsion source")
        winners.append(winner)
    # For the reviewed pair only, compute the unmasked compatibility graph
    # locally. The transmitted bytes and their digests never enter the page.
    graph = blocked = None
    if pair and 917 <= k < CHANGE+20:
        offers = {i: metrics.decode(item["wire"][i], i, 1, k) for i in range(3)}
        pairs = edges(offers)
        graph = sum(1 << j for j, p in enumerate(((0, 1), (0, 2), (1, 2))) if p in pairs)
        blocked = integer(item["end"][0][8], 7)
        require(all(end[8] == blocked for end in item["end"]), "different block masks")
    force = [None if v is None else round(v, 2) for v in base[20:]]
    return [*base[:2], base[7], int(row["reboot"]), *force, *winners, *lanes, graph, blocked]


def project(folder, v, start, prefixes):
    before = metrics.records.validate_case(folder)
    receipt = json.loads(read_local(folder / "receipt.json", 1048576), object_pairs_hook=metrics.unique)
    summary = read_local(folder / "summary.csv", 32*1024*1024)
    require(receipt["schema"] == "opentriplex-distributed-receipt-1" and receipt["id"] == v.name
            and receipt["passed"] is True and receipt["layer"] == "host-process-sil"
            and read_local(folder / "scenario.json", 131072) == v.source
            and hashlib.sha256(v.source).hexdigest() == receipt["scenario_sha256"]
            and hashlib.sha256(summary).hexdigest() == receipt["summary_sha256"]
            and (folder / "trace.jsonl").lstat().st_nlink == 1, "view input mismatch")
    rows = csv.DictReader(io.StringIO(summary.decode("ascii"), newline=""), strict=True)
    series, checksum = [], hashlib.sha256()
    pair = v.name in PAIR
    prefix = hashlib.sha256()
    with (folder / "trace.jsonl").open("rb") as stream:
        for k in range(v.case["expect"]["attempts"]):
            raw = metrics._line(stream)
            checksum.update(raw)
            row = next(rows, {})
            require(int(row["frame"]) == k, "shifted recovery summary")
            if k >= start or pair:
                item = json.loads(raw, object_pairs_hook=metrics.unique)
                if pair and k <= CHANGE:
                    require(item["frame"] == k and len(item["wire"]) == 3, "shifted source comparison")
                    if k < CHANGE:
                        prefix.update(json.dumps(item["wire"], separators=(",", ":")).encode("ascii"))
                    else:
                        prefixes[v.name] = prefix.digest(), item["wire"]
                if k >= start:
                    series.append(project_row(item, row, k, v.case["rate_backup"], pair))
        require(not stream.read(1) and next(rows, None) is None and series
                and receipt["trace_sha256"] == checksum.hexdigest()
                and before == metrics.records.validate_case(folder), "changed recovery view input")
    return series


def matrix_row(v, row):
    require(len(row) == len(report.FIELDS), "wrong recovery report width")
    expected = report.Collector(v.case).preamble(v)
    require(row[:len(expected)] == ["" if x is None else str(x) for x in expected],
            "unrecognized recovery matrix row")
    data = dict(zip(report.FIELDS, row, strict=True))
    counts = {key: int(data[key]) if data[key] else None for key in COUNTS}
    require(all(counts[key] == value for key, value in v.expected.items()) and
            counts["attempts"] == v.case["expect"]["attempts"] and
            counts["steps"] == counts["attempts"] - int(data["terminal"] == "NUMERIC")
            and all(counts[key] is None or 0 <= counts[key] < counts["attempts"]
                    for key in (*report.TIMES, *cases.FIRST))
            and 0 <= counts["rate_selected_frames"] <= counts["rate_used_frames"] <= counts["attempts"]
            and counts["rate_used_lane_frames"] <= counts["rate_ready_lane_frames"] <= 3*counts["attempts"],
            "inconsistent recovery metrics")
    values = {key: number(float(data[key])) if data[key] else None for key in PLOTS}
    require(all((data["terminal"] == "GROUND") == (values[key] is not None)
                for key in ("down_mps", "crossing_s")), "invalid crossing")
    fault = dict(zip(report.INPUTS, expected, strict=True))
    return {**fault, **counts, **values}


def payload(result, vectors, runs):
    selection(vectors)
    require(len(result) <= 1024*1024, "oversized recovery report")
    rows = csv.reader(io.StringIO(result.decode("ascii"), newline=""), strict=True)
    require(tuple(next(rows, ())) == report.FIELDS, "bad recovery report header")
    matrix = [matrix_row(v, row) for v, row in zip(vectors, rows, strict=True)]
    frames, prefixes = {}, {}
    for v, row in zip(vectors, matrix, strict=True):
        if v.quick:
            # Include the biased launch in the common-return case. Other
            # plots start 600 ms before the propulsion disturbance.
            start = 0 if v.name.startswith("recover-rates-") else max(0, row["onset_frame"] - LEAD)
            row["start"] = start
            frames[v.name] = project(runs / v.name, v, start, prefixes)
    require(frames.keys() == NAMES, "missing standard recovery series")
    (a, left), (b, right) = (prefixes[name] for name in PAIR)
    require(a == b and [i for i in range(3) if left[i] != right[i]] == [1], "changed sender comparison")
    body = json.dumps([matrix, frames], ensure_ascii=True, allow_nan=False, separators=(",", ":"))
    require(SAFE.fullmatch(body), "unexpected recovery page content")
    return body


def render(body):
    require(SAFE.fullmatch(body), "unsafe recovery page data")
    # A restricted alphabet alone still admits JavaScript expressions.
    data = json.loads(body, object_pairs_hook=metrics.unique, parse_constant=number)
    require(type(data) is list and len(data) == 2 and type(data[0]) is list and type(data[1]) is dict,
            "bad recovery page structure")
    del data
    template = (HERE / "recovery.html.in").read_text(encoding="utf-8")
    css = (HERE / "recovery.css").read_text(encoding="utf-8")
    script = (HERE / "recovery.js").read_text(encoding="utf-8")
    require(script.count("/*RECOVERY*/[]") == 1, "invalid recovery template")
    script = script.replace("/*RECOVERY*/[]", body)
    return (template.replace("@CSSHASH@", digest(css)).replace("@JSHASH@", digest(script))
            .replace("@CSS@", css).replace("@JS@", script)).encode("utf-8")
