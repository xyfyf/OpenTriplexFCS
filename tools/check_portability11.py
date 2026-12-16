"""Cross-check archived compiler comparisons, retaining divergent votes and numeric deltas."""
# SPDX-License-Identifier: GPL-3.0-or-later
from collections import Counter
from decimal import Decimal
import math
from pathlib import Path

from evidence11 import SNAPSHOT, read, require, digest
from portability11 import CATEGORIES, FIELDS
from paired11 import self_check
import stalls11
import launch11

BASE = SNAPSHOT.parent/"portability"
FILES = ("delays.csv", "launch.csv", "paired_fields.csv", "paired_gcc.csv", "repeat.csv", "replay.csv",
         "selection.csv", "summary_diff.csv", "system.csv")


def review_fields():
    first, other = (read(SNAPSHOT/"paired.csv"), read(BASE/"paired_gcc.csv"))
    sizes = {row["case"]: int(row["committed"]) for row in first}
    for a, b in zip(first, other, strict=True):
        for k in a:
            if not k.endswith("sha256"):
                require(a[k] == b[k], (a["case"], k))
        require(b["vxworks653_sha256"] == b["integrity178_sha256"] == b["direct_prefix_sha256"]
                and b["direct_prefix_sha256"] != a["direct_prefix_sha256"], b["case"])
    rows = read(BASE/"paired_fields.csv")
    seen = set()
    for r in rows:
        key = r["case"], r["field"]
        n, changed = int(r["frames"]), int(r["changed"])
        first, peak = int(r["first"]), int(r["peak_frame"])
        value = float(r["max_abs"])
        require(key not in seen and n == sizes[r["case"]] and r["field"] in FIELDS, key)
        seen.add(key)
        require(0 <= changed <= n and math.isfinite(value) and value >= 0., key)
        require(0 <= int(r["sign_only"]) <= changed, key)
        require((0 <= first < n if changed else first == -1) and
                (0 <= peak < n if value > 0 else peak == -1), key)
        if r["field"] in FIELDS[:8]:
            require(not changed, key)
    require(len(seen) == 19*53 and sum(int(r["changed"]) for r in rows) == 7080556,
            "paired field count")


def review_sweep():
    trials = read(SNAPSHOT/"tilt.csv")
    native = read(BASE/"system.csv")
    replay = read(BASE/"replay.csv")
    require(len(trials) == len(native) == len(replay) == 1939, "matrix size")
    for case, x, y in zip(trials, native, replay, strict=True):
        key = case["id"]
        for row in (x, y):
            require((row["id"], row["group"]) == (key, case["group"]), key)
            n = int(row["frames"])
            require(0 <= n <= 27600, key)
            for field in ("frames", "code", "outcome"):
                require(row[field] == row["other_"+field] == case[field], (key, field))
            for field in FIELDS[:8]:
                changed = int(row["d_"+field])
                require(0 <= changed <= n, key)
                if row is y or field != "selected":
                    require(changed == 0, (key, field))
            require(0 <= int(row["binary64_changes"]) <= 45*n, key)
            for name in CATEGORIES:
                peak = float(row[name])
                frame = int(row["frame_"+name])
                require(math.isfinite(peak) and peak >= 0. and
                        (0 <= frame < n if peak else frame == -1), (key, name))
                if row is y:
                    require(peak == 0., (key, "replay difference"))
        require(y["binary64_changes"] == "0" and y["first_discrete"] == "-1", key)
    require(sum(int(row["frames"]) for row in replay) == 49224461, "accepted frames")
    require(sum(int(row["binary64_changes"]) for row in native) == 1132417419, "native field count")
    changes = read(BASE/"summary_diff.csv")
    index = {r["id"]: r for r in trials}
    require(len(set((r["id"], r["column"]) for r in changes)) == len(changes) == 35 and
            len({r["id"] for r in changes}) == 18, "summary difference count")
    require(Counter(r["column"] for r in changes) ==
            dict(bus_kwh=2, east=9, final_h=16, final_v=5, kwh=1, north=2), "summary difference fields")
    for diff in changes:
        x = Decimal(diff["base"])
        y = Decimal(diff["other"])
        require(diff["table"] == "tilt.csv" and index[diff["id"]][diff["column"]] == diff["base"] and
                x.is_finite() and y.is_finite() and x != y and abs(x-y) == Decimal(diff["abs_difference"]),
                ("summary difference", diff["id"]))
    problems = {r["id"]: (int(r["d_selected"]), int(r["first_discrete"]))
                for r in native if int(r["first_discrete"]) >= 0 or int(r["d_selected"])}
    require(problems == {"loss2-35": (8, 27455), "lag-55": (17, 27212)}, problems)
    events = read(BASE/"selection.csv")
    require(Counter(r["id"] for r in events) == {k: v[0] for k, v in problems.items()}, "events")
    for name, (count, first) in problems.items():
        frames = [int(r["frame"]) for r in events if r["id"] == name]
        require(len(set(frames)) == count and min(frames) == first and max(frames) < 27600, name)
    for r in events:
        for name in FIELDS[1:8]:
            require((r["a_"+name] == r["b_"+name]) == (name != "selected"), r["id"])
        require(r["a_votes"] == "7" and r["a_phase"] == "10" and r["a_failed"] == "4", r["id"])
        require({r["a_selected"], r["b_selected"]} <= {"0", "1", "2"}, "invalid lane")
        require(all(math.isfinite(float(r[k])) and float(r[k]) >= 0 for k in
                    ("request_N", "request_rad", "displacement_m")), "invalid selection delta")
    for row in native:
        if row["id"] in problems:
            subset = [r for r in events if r["id"] == row["id"]]
            peak = max(subset, key=lambda r: float(r["request_N"]))
            require(format(float(peak["request_N"]), ".10g") == row["requested_N"]
                    and peak["frame"] == row["frame_requested_N"], row["id"])
    print("PASS 49,224,461 accepted frames per comparison, 25 native selection differences,",
          "no replay differences in the retained builds.")


if __name__ == "__main__":
    self_check()
    require((BASE/"SHA256SUMS").read_text(encoding="ascii").splitlines() ==
            [digest(BASE/f)+"  "+f for f in FILES], "portability data hashes")
    review_fields()
    review_sweep()
    stalls11.audit(read(BASE/"delays.csv"))
    launch11.audit(read(BASE/"launch.csv"))
