# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline comparison for the reviewed study. No paths, packets or receipt text in the page."""
import base64
import csv
import hashlib
import io
import json
import math
import re

from conditions import HERE, FAMILIES, require
import metrics
from study_files import outside, read_local

# The two views intentionally have different resolutions. The matrix covers
# the entire selection. Only the 29 standard experiments expose a scrubber.
LEAD = 100
TERMINALS = ("GROUND", "HORIZON", "NUMERIC")
PAIRS = (
    ("base-1000", "endpoint-1000"),
    ("base-1000", "isolate-1000"),
    ("direct-1000", "local-1000"),
    ("local-400", "endpoint-400"),
    ("local-1000", "endpoint-1000"),
    ("local-short-3", "confirm-3"),
    ("confirm-3", "confirm-6"),
    ("pulse-1-5", "pulse-1-6"),
    ("endpoint-reset", "post-restart-1"),
    ("imu-1003-strict", "imu-1003-one-frame"),
    ("encoder-sample-s0-c6-a50", "encoder-window-s0-c6-a50"),
    ("lag-windowed-s0-a50-t200", "lag-integrated-s0-a50-t200"),
    ("endpoint-lost", "coast-lost"),
    ("precoast-93", "precoast-94"),
    ("joint-target-s0-a50-t200", "joint-control-s0-a50-t200"),
    ("endpoint-1000", "station-3"),
    ("endpoint-1000", "station-conversion"),
    ("endpoint-1000", "latch-endpoint-s0-k1000-f0"),
)
NAMES = frozenset(name for pair in PAIRS for name in pair)
NUMBERS = ("attempts", "steps", "crossing_s", "down_mps", "horizontal_mps", "peak_abs_roll_rad",
           "peak_abs_yaw_rad", "limits_frames", "held_frames", "off_vector_frames",
           "allocation_limited_frames", "peak_request_step_n", "peak_actual_healthy_step_n",
           "clipped_station_frames", "switch_over_800_n_station_frames",
           *(f"lane{i}_confirm_frame" for i in range(3)),
           *(f"lane{i}_wrong_station_frames" for i in range(3)))


def destination(path, root, build, vectors):
    require({v.name for v in vectors if v.quick} == NAMES, "view requires the 29 standard cases")
    outside(path.parent)
    require(path.suffix.lower() == ".html" and path.parent.is_dir() and
            not any(path.resolve().is_relative_to(d.resolve()) for d in (root, build)),
            "choose a new HTML file outside the evidence, build and source trees")
    try:
        path.lstat()
    except FileNotFoundError:
        return
    raise ValueError("view destination exists")


def number(value):
    require(type(value) in (int, float) and math.isfinite(value), "bad numeric sample")
    return round(value, 7)


def project_row(item, row, k, enabled):
    p = item["plant"]
    ends = item["end"]
    require(item["frame"] == int(row["frame"]) == k and len(ends) == 10 and
            len(p) == 39 and p[0] == k + (p[1] != 3) and int(row["limits"]) == p[2],
            "unaligned frame")
    # Never plot the last committed state a second time on a failed step.
    motion = [None]*4 if p[1] == 3 else [-p[5], p[8], p[36], p[38]]
    diag = item.get("descent", [None]*3)
    active = [(d[2] if d is not None else -1) if enabled else -2 for d in diag]
    require(len(active) == 3 and all(i in (-2, -1, 0, 1, 8) for i in active), "unexpected station")
    holds, mixed = int(row["held"]), int(row["off_vector"])
    chosen = [end[3] for end in ends[:6]]
    require(holds == sum((not e[2]) << j for j, e in enumerate(ends)) and mixed in (0, 1)
            and all(i in range(4) for i in chosen), "unexpected endpoint")
    # For display, pack active use of the optional height constraint into
    # two masks. The younger anchor shown is lane 0's own, never a vote.
    coast = item.get("coast", [[0, 0, 0]]*3)
    local = item.get("coast_control", [None]*3)
    age = coast[0][1] if coast[0][0] else None
    bounded = sum(int(c is not None) << i for i, c in enumerate(local))
    substituted = sum(c[2] << i for i, c in enumerate(coast))
    sample = [*motion, *active, holds, mixed, p[2], int(row["allocation_limited"]),
              age, bounded, substituted, *chosen, *item["command"][:6],
              *(p[19:25] if p[1] != 3 else [None]*6)]
    require(len(sample) == 32, "unexpected display width")
    return [None if x is None else number(x) for x in sample]


def project(folder, v, onset):
    before = metrics.records.validate_case(folder)
    receipt = json.loads(read_local(folder / "receipt.json", 1048576), object_pairs_hook=metrics.unique)
    summary = read_local(folder / "summary.csv", 32*1024*1024)
    require(hashlib.sha256(summary).hexdigest() == receipt["summary_sha256"] and
            hashlib.sha256(v.source).hexdigest() == receipt["scenario_sha256"], "view input mismatch")
    rows = csv.DictReader(io.StringIO(summary.decode("ascii"), newline=""), strict=True)
    series, digest = [], hashlib.sha256()
    with (folder / "trace.jsonl").open("rb") as stream:
        for k in range(v.case["expect"]["attempts"]):
            raw = stream.readline(32769)
            require(0 < len(raw) <= 32768 and raw.endswith(b"\n"), "invalid trace row")
            digest.update(raw)
            row = next(rows, {})
            if k >= onset-LEAD:
                item = json.loads(raw, object_pairs_hook=metrics.unique)
                series.append(project_row(item, row, k, "descent" in v.case))
        require(not stream.read(1) and next(rows, None) is None and onset >= LEAD and
                receipt["trace_sha256"] == digest.hexdigest() and
                before == metrics.records.validate_case(folder), "changed view input")
    return series


def payload(result, vectors, runs):
    rows = csv.DictReader(io.StringIO(result.decode("ascii"), newline=""), strict=True)
    cases, frames = [], {}
    for v, row in zip(vectors, rows, strict=True):
        status = v.case["expect"]["status"]
        require(status in TERMINALS and row["terminal"] == status and row["id"] == v.name and
                row["family"] == v.family and v.family in FAMILIES and
                re.fullmatch(r"[a-z0-9][a-z0-9-]{0,47}", v.name), "unrecognized matrix row")
        onset = int(row["onset_frame"]) if row["onset_frame"] else None
        values = [number(float(row[key])) if row[key] else None for key in NUMBERS]
        require(values[0] == v.case["expect"]["attempts"] and
                all((status == "GROUND") == (x is not None) for x in values[2:5]), "invalid outcome")
        cases.append([v.name, v.family, status, onset, int(row["stations"]), *values])
        if v.quick:
            require(v.name in NAMES and onset is not None, "unknown plot selection")
            frames[v.name] = project(runs / v.name, v, onset)
    require(frames.keys() == NAMES, "missing plot selection")
    body = json.dumps([LEAD, PAIRS, cases, frames], ensure_ascii=True, allow_nan=False, separators=(",", ":"))
    require(re.fullmatch(r'[\[\]{}":,a-zA-Z0-9.+-]+', body), "unexpected page content")
    return body


def digest(text):
    return base64.b64encode(hashlib.sha256(text.encode("utf-8")).digest()).decode("ascii")


def render(body):
    require(re.fullmatch(r'[\[\]{}":,a-zA-Z0-9.+-]+', body), "unsafe display payload")
    template = (HERE / "review.html.in").read_text(encoding="utf-8")
    css = (HERE / "review.css").read_text(encoding="utf-8")
    script = (HERE / "review.js").read_text(encoding="utf-8")
    require(script.count("/*STUDY*/[]") == 1, "invalid script template")
    script = script.replace("/*STUDY*/[]", body)
    return (template.replace("@CSSHASH@", digest(css)).replace("@JSHASH@", digest(script))
            .replace("@CSS@", css).replace("@JS@", script)).encode("utf-8")
