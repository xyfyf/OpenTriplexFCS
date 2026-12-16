# SPDX-License-Identifier: GPL-3.0-or-later
"""Original through-hole land patterns for the passive Sense review PCB.

Pad 1 is square on headers and passives. Probes use a single round pad.
Header numbers are custom adapter positions. No production
MPNs, tolerances, 3D parts or supplier footprint libraries are assumed.
"""
from boards import SENSE

LIBRARY = "OT12Bench"


def layout(p):
    ref = p.ref
    if ref.startswith("TP"):
        return "Probe_1", [(0, 0)]
    if ref.startswith("J"):
        n = len(p.pins)
        if ref in ("J8", "J9"):
            return f"Header_{n}_X", [(i*2.54, 0) for i in range(n)]
        return f"Header_{n}_Y", [(0, i*2.54) for i in range(n)]
    if ref.startswith("C"):
        d = -1 if ref in ("C4", "C5", "C6") else 1
        return "Radial_5.08_" + ("N" if d < 0 else "S"), [(0, 0), (0, d*5.08)]
    directions = {"R1": "E", "R2": "E", "R3": "E", "R7": "W", "R9": "S", "R10": "S"}
    d = directions.get(ref, "N")
    dx, dy = dict(E=(1, 0), W=(-1, 0), N=(0, -1), S=(0, 1))[d]
    return "Axial_7.62_" + d, [(0, 0), (dx*7.62, dy*7.62)]


def footprint_name(board, p):
    return LIBRARY + ":" + layout(p)[0] if board.name == "Sense" else ""


def outline(part):
    ref = part.ref
    name, pads = layout(part)
    axial = name.startswith("Axial")
    dia = 1.5 if axial else 1.75
    hole = .8 if axial else 1.
    x = [p[0] for p in pads]
    y = [p[1] for p in pads]
    xmin, xmax, ymin, ymax = min(x), max(x), min(y), max(y)
    def rect(left, top, right, bot, layer, width):
        return (f'(fp_rect (start {left:.3f} {top:.3f}) (end {right:.3f} {bot:.3f}) '
                f'(stroke (width {width}) (type default)) (fill none) (layer "{layer}"))')
    margin = 1.20 if axial else 1.45
    if ref.startswith("TP"):
        margin = 1.22
    rows = [rect(xmin-margin, ymin-margin, xmax+margin, ymax+margin, "F.CrtYd", .05)]
    if axial:
        cx, cy = (xmin + xmax)/2, (ymin + ymax)/2
        a, b = (1.85, .9) if cx else (.9, 1.85)
        rows.append(rect(cx-a, cy-b, cx+a, cy+b, "F.SilkS", .15))
        rows.append(rect(cx-a, cy-b, cx+a, cy+b, "F.Fab", .1))
    elif ref.startswith("TP"):
        rows.append('(fp_circle (center 0 0) (end 1.10 0) (stroke (width 0.12) (type default)) '
                    '(fill none) (layer "F.SilkS"))')
    else:
        rows.append(rect(xmin-1.2, ymin-1.2, xmax+1.2, ymax+1.2, "F.SilkS", .13))
        rows.append(rect(xmin-1.25, ymin-1.25, xmax+1.25, ymax+1.25, "F.Fab", .10))
    return rows, pads, dia, hole


def lands(part, nets=None):
    rows, pads, dia, hole = outline(part)
    for i, ((x, y), pin) in enumerate(zip(pads, part.pins, strict=True), 1):
        form = "rect" if i == 1 and len(pads) > 1 else "circle"
        role = "" if nets is None else (
            f' (net {nets[pin.net]} "/{pin.net}") (pinfunction "{pin.name}") (pintype "{pin.kind}")')
        rows.append(f'(pad "{i}" thru_hole {form} (at {x:.3f} {y:.3f}) '
                    f'(size {dia} {dia}) (drill {hole}) (layers "*.Cu" "*.Mask"){role})')
    return rows


def files():
    result = {"fp-lib-table": (
        '(fp_lib_table\n  (version 7)\n  (lib (name "OT12Bench")(type "KiCad")'
        '(uri "${KIPRJMOD}/OT12Bench.pretty")(options "")(descr "Passive prototype only"))\n)\n')}
    for _, parts in SENSE.columns:
        for part in parts:
            name = layout(part)[0]
            entries = [
                f'(footprint "{name}" (version 20240108) (generator "opentriplex")',
                '(layer "F.Cu") (attr through_hole)',
                '(fp_text reference "REF**" (at 0 -2.6) (layer "F.SilkS") '
                '(effects (font (size 0.85 0.85) (thickness 0.14))))',
                f'(fp_text value "{name}" (at 0 2.6) (layer "F.Fab") hide '
                '(effects (font (size 0.85 0.85) (thickness 0.14))))',
                *lands(part), ")", "",
            ]
            path = f"OT12Bench.pretty/{name}.kicad_mod"
            raw = "\n".join(entries)
            if path in result and result[path] != raw:
                raise ValueError(("diverging land pattern", name))
            result[path] = raw
    return result
