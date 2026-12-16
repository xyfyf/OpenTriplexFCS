# SPDX-License-Identifier: GPL-3.0-or-later
"""Independent checks for the current rectilinear Sense prototype.

Supports this board's unrotated through-hole footprints, front segments
and two rear return zones. Reject new geometry outside that subset until
reviewed. KiCad DRC remains necessary for clearance and polygon connectivity.
"""
from collections import defaultdict
from decimal import Decimal
import json
import re


def check(condition, why):
    if not condition:
        raise ValueError(why)


def parse(text):
    """Read nested KiCad lists, accepting quoted labels with spaces."""
    stack = [[]]
    for token in re.findall(r'"(?:\\.|[^"\\])*"|[()]|[^\s()"]+|"', text):
        if token == "(":
            item = []
            stack[-1].append(item)
            stack.append(item)
        elif token == ")":
            check(len(stack) > 1 and stack.pop(), "unbalanced KiCad list")
        elif token.startswith('"'):
            stack[-1].append(json.loads(token))
        else:
            stack[-1].append(token)
    check(len(stack) == 1 and len(stack[0]) == 1, "expected one board")
    root = stack[0][0]
    check(root[0] == "kicad_pcb", "board root")
    return root


def many(item, key):
    return [field for field in item[1:] if isinstance(field, list) and field[0] == key]


def one(item, key):
    result = many(item, key)
    check(len(result) == 1, (key, len(result)))
    return result[0][1:]


def number(value):
    d = Decimal(value) * 1_000_000
    check(d.is_finite() and d == int(d), "expected whole nanometres")
    return int(d)


def xy(pair):
    check(len(pair) == 2, ("rotation or bad coordinate", pair))
    return tuple(map(number, pair))


def outside(net, x, radius=0):
    # Board origin at x=55 mm. No copper of either domain in this open strip.
    valid = x - radius >= 164_220_000 if net.startswith("W_") else x + radius <= 156_600_000
    check(valid, ("domain separation", net, x, radius))


def check_shapes(item, prefix):
    for child in item[1:]:
        if isinstance(child, list) and child[0].startswith(prefix):
            layer = one(child, "layer")[0]
            check(layer in {"F.CrtYd", "F.SilkS", "F.Fab", "Edge.Cuts"}, ("drawing layer", layer))


def board_check(board, parts, pins):
    expected = {(ref, n): data for (sheet, ref, n), data in pins.items() if sheet == "Sense"}
    names = {n[1]: n[2].removeprefix("/") for n in many(board, "net")}
    check(len(names) == len(many(board, "net")) and names.pop("0") == "", "net IDs")
    check(set(names.values()) == {v[0] for v in expected.values()} and len(names) == 17, "net map")
    check(not any(many(board, k) for k in ("via", "arc", "group", "generated")), "new copper type")
    check_shapes(board, "gr_")
    actual, sites = {}, defaultdict(set)
    footprints = many(board, "footprint")
    refs = set()
    for fp in footprints:
        check(one(fp, "layer") == ["F.Cu"] and not many(fp, "zone"), "footprint layer")
        check_shapes(fp, "fp_")
        x, y = xy(one(fp, "at"))
        prop = {f[1]: f[2] for f in many(fp, "property")}
        ref = prop["Reference"]
        check(ref not in refs and parts.get(("Sense", ref)) == prop["Value"], ("part", ref))
        refs.add(ref)
        for pad in many(fp, "pad"):
            n = int(pad[1])
            key = ref, n
            shape = "rect" if n == 1 and not ref.startswith("TP") else "circle"
            check(pad[2:4] == ["thru_hole", shape] and one(pad, "layers") == ["*.Cu", "*.Mask"],
                  ("land pattern", key))
            dx, dy = xy(one(pad, "at"))
            size, height = xy(one(pad, "size"))
            drill = number(one(pad, "drill")[0])
            targets = (1_500_000, 800_000) if ref.startswith("R") else (1_750_000, 1_000_000)
            check((size, drill) == targets and height == size, ("size", key))
            code, label = one(pad, "net")
            net = names[code]
            check(label == "/" + net and key not in actual, ("pad net", key))
            actual[key] = net, one(pad, "pinfunction")[0], one(pad, "pintype")[0]
            outside(net, x + dx, size // 2)
            sites[net].add((x + dx, y + dy))
    check(actual == expected, ("pin mismatch", list(expected.items() ^ actual.items())[:4]))
    check(len(refs) == 36, "footprint count")

    planes = set()
    for zone in many(board, "zone"):
        net = names[one(zone, "net")[0]]
        check(net not in planes and net in {"W_GND", "SENS_GND"} and one(zone, "net_name") == ["/" + net],
              ("return", net))
        check(one(zone, "layer") == ["B.Cu"] and one(zone, "fill")[0] == "yes", "return layer")
        for kind in ("polygon", "filled_polygon"):
            shapes = many(zone, kind)
            check(len(shapes) == 1, ("one continuous return required", net, kind))
            points = [p for p in one(shapes[0], "pts") if p[0] == "xy"]
            check(len(points) >= 4, (net, kind))
            for p in points:
                outside(net, xy(p[1:])[0])
        planes.add(net)
    check(planes == {"W_GND", "SENS_GND"}, "two return zones required")

    # Segment endpoints and pad centres form a graph. A new mid-segment tap
    # must be split at the tap so that an open stub is detectable here.
    graph = defaultdict(lambda: defaultdict(set))
    tracks = many(board, "segment")
    for seg in tracks:
        net = names[one(seg, "net")[0]]
        a, b = xy(one(seg, "start")), xy(one(seg, "end"))
        width = number(one(seg, "width")[0])
        check(one(seg, "layer") == ["F.Cu"] and a != b, ("segment", net))
        check(width >= (650_000 if net == "SENS_3V3" else 320_000), ("narrow track", net))
        for pt, other in ((a, b), (b, a)):
            outside(net, pt[0], (width + 1) // 2)
            graph[net][pt].add(other)
    for net, pads in sites.items():
        if net == "SENS_GND":
            check(not graph[net], "sensor return on rear zone only")
            continue
        todo = [next(iter(pads))]
        reached = set()
        while todo:
            pt = todo.pop()
            if pt not in reached:
                reached.add(pt)
                todo.extend(graph[net].get(pt, ()))
        check(reached == pads | set(graph[net]), ("open route", net))
        check(all(len(adj) > 1 or point in pads for point, adj in graph[net].items()), ("stub", net))
    return len(refs), len(actual), len(tracks), len(planes)


def check_severities(report, live=False):
    """Only a fresh --severity-all invocation can vouch for older JSON."""
    if "included_severities" not in report:
        check(live and report.get("kicad_version") == "9.0.2", "unverified KiCad severity filter")
        return
    levels = report["included_severities"]
    check(isinstance(levels, list) and "warning" in levels and "error" in levels, "KiCad severity filter")


def check_drc(report, live=False):
    check(report["source"] == "Sense.kicad_pcb", "wrong board")
    check_severities(report, live)
    for key in ("violations", "unconnected_items", "schematic_parity"):
        check(report.get(key) == [], (key, report.get(key)))
