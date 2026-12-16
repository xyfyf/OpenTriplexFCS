# SPDX-License-Identifier: GPL-3.0-or-later
"""Generate self-contained, editable KiCad 8 sheets and a local library.

All coordinates in the layout are in 50 mil grid steps. No CAD software or
component libraries are needed for byte comparison. Use review.py for native
KiCad export, ERC and a separate connection check.
"""
import argparse
import csv
import io
import json
import re
from pathlib import Path
from uuid import NAMESPACE_URL, uuid5

from boards import BOARDS
from footprints import files as land_patterns, footprint_name

DEST = Path(__file__).resolve().parents[1] / "kicad"
STROKE = "(stroke (width 0.254) (type default))"
WIRE = "(stroke (width 0) (type default))"
LIB = "OT12"
FORMAT = "20231120"


def uid(key):
    return str(uuid5(NAMESPACE_URL, "OpenTriplexFCS/bench/12/" + key))


def xy(x, y):
    return f"{1.27*x:.3f} {1.27*y:.3f}"


def effect(size=1.27, justify="", hide=False):
    align = f" (justify {justify})" if justify else ""
    hidden = " (hide yes)" if hide else ""
    return f"(effects (font (size {size} {size})){align}{hidden})"


def prop(key, value, x, y, hide=False):
    style = effect(1.524 if key == "Reference" else 1.27, hide=hide)
    return f'(property "{key}" "{value}" (at {xy(x, y)} 0) {style})'


def line(*points):
    pts = " ".join(f"(xy {xy(a, b)})" for a, b in points)
    return f"(polyline (pts {pts}) {STROKE} (fill (type none)))"


def rect(x, y, x1, y1, fill="background"):
    return f"(rectangle (start {xy(x, y)}) (end {xy(x1, y1)}) {STROKE} (fill (type {fill})))"


def circle(x, y, radius):
    return f"(circle (center {xy(x,y)}) (radius {radius}) {STROKE} (fill (type none)))"


def geometry(part):
    compact = {
        "R": [rect(-3, 1, 3, -1)],
        "F": [rect(-3, 1, 3, -1), line((-3, 0), (3, 0))],
        "C": [line((-1, 2), (-1, -2)), line((1, 2), (1, -2)),
              line((-3, 0), (-1, 0)), line((3, 0), (1, 0))],
        "D": [line((-1.5, 2), (-1.5, -2)), line((1.5, 2), (-1.5, 0), (1.5, -2), (1.5, 2)),
              line((-3, 0), (-1.5, 0)), line((3, 0), (1.5, 0))],
        "L": [line((-3, 0), (-2, 1.5), (-1, 0), (0, 1.5), (1, 0), (2, 1.5), (3, 0))],
        "test": [circle(0, 0, 1.27), line((-3, 0), (-1, 0))],
        "flag": [line((-3, 0), (0, 0), (0, 2), (2, 1.4), (0, 0.8))],
    }
    if part.shape in compact:
        return 3, 2, 4, compact[part.shape], [(1 if p.side == "R" else -1, 0) for p in part.pins]
    sides = [[i for i, p in enumerate(part.pins) if p.side == side] for side in ("L", "R")]
    rows = max(map(len, sides))
    pos = [None] * len(part.pins)
    for sign, members in zip((-1, 1), sides):
        for row, index in enumerate(members):
            pos[index] = sign, (len(members) - 1) - row * 2
    half = 15 if part.shape == "header" else 11
    h = rows + 1
    art = [rect(-half, h, half, -h)]
    if part.shape == "isolator":
        art.extend([line((-1, h), (-1, -h)), line((1, h), (1, -h))])
    if part.value.startswith("SN74LVC1G08"):
        art.append(line((-1, 1.5), (0, 1.5), (1.1, 1.1), (1.5, 0), (1.1, -1.1),
                        (0, -1.5), (-1, -1.5), (-1, 1.5)))
    return half, h, 4, art, pos


def symbol(board, p):
    name = f"{board.name}_{p.ref.lstrip('#')}"
    half, h, length, art, pos = geometry(p)
    flag = p.shape == "flag"
    compact = half == 3
    show = "no" if flag else "yes"
    ref = re.sub("[0-9]+$", "", p.ref)
    text = [f'(symbol "{name}"', '(power)' if flag else "",
            "(pin_numbers hide) (pin_names (offset 0.762) hide)" if compact else "(pin_names (offset 0.762))",
            f'(in_bom {show}) (on_board {show})',
            prop("Reference", ref, 0, h + 2, flag), prop("Value", p.value, 0, -h - 2),
            prop("Footprint", footprint_name(board, p), 0, 0, True),
            f'(symbol "{name}_0_1" {" ".join(art)})', f'(symbol "{name}_1_1"']
    for i, (pin, (side, y)) in enumerate(zip(p.pins, pos), 1):
        at = xy(side * (half + length), y)
        angle = 0 if side < 0 else 180
        text.append(f'(pin {pin.kind} line (at {at} {angle}) (length {length * 1.27:.3f}) '
                    f'(name "{pin.name}" {effect(1.016)}) (number "{i}" {effect(1.016)}))')
    text.append("))")
    return name, "\n".join(filter(None, text))


def place(board, p, x, y, name):
    half, h, length, _, pos = geometry(p)
    flag = p.shape == "flag"
    mark = "no" if flag else "yes"
    ident = f"{board.name}/{p.ref}"
    lines = []
    pins = []
    for i, (pin, (side, y0)) in enumerate(zip(p.pins, pos), 1):
        key = f"{ident}/{i}"
        pins.append(f'(pin "{i}" (uuid {uid(key)}))')
        p0 = xy(x + side * (half + length), y - y0)
        p1 = xy(x + side * (half + length + 6), y - y0)
        angle, align = (180, "right bottom") if side < 0 else (0, "left bottom")
        lines.extend([f'(wire (pts (xy {p0}) (xy {p1})) {WIRE} (uuid {uid(key+"/wire")}))',
                      f'(label "{pin.net}" (at {p1} {angle}) {effect(1.27,align)} (uuid {uid(key+"/label")}))'])
    lines.extend([f'(symbol (lib_id "{LIB}:{name}") (at {xy(x,y)} 0) (unit 1) '
                  f'(in_bom {mark}) (on_board {mark}) (dnp no) (uuid {uid(ident)})',
                  prop("Reference", p.ref, x, y - h - 2, flag),
                  prop("Value", p.value, x, y + h + 2),
                  prop("Footprint", footprint_name(board, p), x, y, True), *pins,
                  f'(instances (project "{board.name}" (path "/{uid(board.name)}" '
                  f'(reference "{p.ref}") (unit 1)))))'])
    return lines


def caption(board, text, x, y, size):
    return (f'(text "{text}" (exclude_from_sim no) (at {xy(x,y)} 0) '
            f'{effect(size,"left")} (uuid {uid(board.name+"/"+str(x)+"/"+str(y))}))')


def rule(board, x0, y0, x1, y1):
    key = f"{board.name}/divider/{x0}/{y0}"
    return (f'(polyline (pts (xy {xy(x0,y0)}) (xy {xy(x1,y1)})) '
            f'{STROKE} (fill (type none)) (uuid {uid(key)}))')


def table(rows):
    stream = io.StringIO(newline="")
    csv.writer(stream, lineterminator="\n").writerows(rows)
    return stream.getvalue()

def design():
    files, symbols = land_patterns(), {}
    bom = [["board", "ref", "value", "pins", "note"]]
    pinout = [["board", "ref", "pin", "signal", "net", "type"]]
    for board in BOARDS:
        title = "OpenTriplexFCS  /  " + board.name
        lib = []
        drawing = [caption(board, title + "    " + board.title, 17, 15, 3.5),
                   caption(board, board.description, 17, 22, 1.75),
                   rule(board, 17, 27, 450, 27)]
        for j, (heading, parts) in enumerate(board.columns):
            x = 68 + 110 * j
            if j:
                drawing.append(rule(board, x - 55, 31, x - 55, 277))
            drawing.append(caption(board, heading, x - 50, 34, 2.1))
            sizes = [2 * geometry(p)[1] + 7 for p in parts]
            total = sum(sizes)
            assert total <= 236, (board.name, heading, total)
            extra = min(236 - total, len(parts) * 9)
            top = 40
            for i, (part, height) in enumerate(zip(parts, sizes)):
                next_top = top + height + (extra * (i+1)) // len(parts) - (extra * i) // len(parts)
                y = (top + next_top) // 2
                top = next_top
                name, definition = symbol(board, part)
                assert name not in symbols, name
                symbols[name] = definition
                lib.append(definition.replace(f'(symbol "{name}"', f'(symbol "{LIB}:{name}"', 1))
                drawing.extend(place(board, part, x, y, name))
                if part.shape != "flag":
                    bom.append([board.name, part.ref, part.value, len(part.pins), part.remark])
                    pinout.extend([board.name, part.ref, k, pin.name, pin.net, pin.kind]
                                  for k, pin in enumerate(part.pins, 1))
        drawing.append(rule(board, 17, 281, 450, 281))
        for row, note in enumerate(board.notes):
            drawing.append(caption(board, note, 17, 288 + row * 6, 1.7))
        drawing.append(caption(board, "LAB RESEARCH ONLY    /    NO FLIGHT, FABRICATION OR ASSEMBLY RELEASE", 17, 310, 1.92))
        header = [f'(kicad_sch (version {FORMAT}) (generator "opentriplex")',
                  f'(uuid {uid(board.name)}) (paper "A2")',
                  f'(title_block (title "{title}") (rev "0.12") (comment 1 "BENCH STUDY ONLY"))',
                  '(lib_symbols', *lib, ')']
        project = board.name + ".kicad_pro"
        settings = {"meta": {"filename": project, "version": 1}}
        if board.name == "Sense":
            settings["board"] = {"design_settings": {"rules": {
                "min_clearance": 0.25, "min_copper_edge_clearance": 0.5,
                "min_hole_clearance": 0.25, "min_track_width": 0.25,
                "min_hole_to_hole": 0.4, "min_through_hole_diameter": 0.5}}}
            settings["net_settings"] = {"classes": [
                {"name": "Default", "clearance": 0.25, "track_width": 0.30,
                 "via_diameter": 0.9, "via_drill": 0.5}], "meta": {"version": 3}}
        files[project] = json.dumps(settings, indent=2) + "\n"
        files[board.name + ".kicad_sch"] = "\n".join(
            [*header, *drawing, '(sheet_instances (path "/" (page "1")))', ')', ''])
    files["bom.csv"] = table(bom)
    files["pins.csv"] = table(pinout)
    files[LIB + ".kicad_sym"] = "\n".join(
        [f'(kicad_symbol_lib (version {FORMAT}) (generator "opentriplex")', *symbols.values(), ')', ''])
    files["sym-lib-table"] = (
        '(sym_lib_table\n  (version 7)\n'
        f'  (lib (name "{LIB}")(type "KiCad")(uri "$'+'{KIPRJMOD}/'+LIB+'.kicad_sym")'
        '(options "")(descr "OpenTriplexFCS bench study"))\n)\n')
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true", help="replace the generated design files")
    args = parser.parse_args()
    for name, data in design().items():
        file = DEST / name
        if args.write:
            file.parent.mkdir(parents=True, exist_ok=True)
            file.write_bytes(data.encode("utf-8"))
        if file.read_bytes() != data.encode("utf-8"):
            raise SystemExit(f"Design drift: {file.name}")
        print("verified", name, len(data))


if __name__ == "__main__":
    main()
