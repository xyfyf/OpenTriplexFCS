# SPDX-License-Identifier: GPL-3.0-or-later
"""Project fixed, time-aligned lab cases into a local comparison."""
import json
import math
import re

if __package__:
    from . import build
else:
    import build


CASES = ("gradual-inertial", "gradual-dual", "primary-guarded", "primary-inertial",
         "reference-drift", "reference-inertial", "abrupt-then-gap-inertial",
         "clean-inertial", "slow-inertial", "shared-inertial", "primary-drift", "reference-guarded",
         "stepped-reference", "successive-faults")
FRAMES = {name: (3000 if name in ("stepped-reference", "successive-faults") else 1000)
          for name in CASES}
# Command source masks, vertical monitoring and errors only. No candidate strings.
PROJECTION = (0, 9, 24, 25, 26, 27, 28, 29, 30, 31, 32)


def project(name, data):
    index, outcome, rows = data
    build.require(name in CASES and index == build.PUBLIC.index(name)
                  and outcome == build.TERMINALS.index("HORIZON") and len(rows) == FRAMES[name])
    result = []
    for row in rows:
        build.require(len(row) == 33 and 1 <= row[9] <= 7)
        points = [row[key] for key in PROJECTION]
        build.require(all(type(x) in (int, float) and math.isfinite(x) for x in points))
        result.append(points)
    return result


def render(records):
    build.require(set(records) == set(CASES))
    series = [records[key] for key in CASES]
    build.require(all(len(records[key]) == FRAMES[key] for key in CASES))
    payload = json.dumps(series, separators=(",", ":"), allow_nan=False)
    build.require(re.fullmatch(r"[0-9e+.,\[\]-]+", payload))
    template = (build.HERE / "contrast.html.in").read_text(encoding="utf-8")
    css = (build.HERE / "contrast.css").read_text(encoding="utf-8")
    js = (build.HERE / "contrast.js").read_text(encoding="utf-8")
    # Both file names and localized labels are constants in this repository.
    js = js.replace("/*NAMES*/[]", json.dumps(CASES)).replace("/*SERIES*/[]", payload)
    return (template.replace("@CSSHASH@", build.digest(css)).replace("@JSHASH@", build.digest(js))
            .replace("@CSS@", css).replace("@JS@", js))
