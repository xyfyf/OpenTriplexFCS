"""Static layout checks against project-controlled offsets. No target binary is executed."""
# SPDX-License-Identifier: GPL-3.0-or-later
import contracts11 as c


# These names are the local interface used in apex11.c. Supplier headers stay private.
STRUCTS = {
    "PROCESS_ATTRIBUTE_TYPE": ("PERIOD", "TIME_CAPACITY", "ENTRY_POINT", "STACK_SIZE",
                               "BASE_PRIORITY", "DEADLINE", "NAME"),
    "PARTITION_STATUS_TYPE": ("PERIOD", "DURATION", "OPERATING_MODE"),
    "SAMPLING_PORT_STATUS_TYPE": ("REFRESH_PERIOD", "MAX_MESSAGE_SIZE", "PORT_DIRECTION"),
}


def blank():
    return {name: dict(size=None, alignment=None, members={key: [None, None] for key in keys})
            for name, keys in STRUCTS.items()}


def validate(layout, sdk):
    c.exact(layout, STRUCTS, "APEX record names")
    for name, names in STRUCTS.items():
        record = layout[name]
        c.exact(record, ("size", "alignment", "members"), name)
        size = c.integer(record["size"], name+" size", 1, 65536)
        align = c.integer(record["alignment"], name+" alignment", 1, 256)
        c.require(not (align & (align-1)) and size % align == 0, name+" alignment")
        members = record["members"]
        c.exact(members, names, name+" members")
        ranges = []
        for key in names:
            pair = members[key]
            c.require(isinstance(pair, list) and len(pair) == 2, key+" offset, size")
            offset = c.integer(pair[0], key+" offset", 0, size-1)
            width = c.integer(pair[1], key+" width", 1, size-offset)
            if key in {"PERIOD", "TIME_CAPACITY", "DURATION", "REFRESH_PERIOD"}:
                c.require(width == 8, key+" signed time representation")
            elif key == "NAME":
                c.require(width == sdk["name_bytes"], "process name size")
            elif key == "MAX_MESSAGE_SIZE":
                c.require(width == sdk["message_size_bytes"], "port length type")
            ranges.append((offset, offset+width))
        ranges.sort()
        c.require(all(a[1] <= b[0] for a, b in zip(ranges, ranges[1:])), name+" overlapping members")
    return layout


def synthetic(family):
    """Example expectations for 64-bit host fixtures only. Never used to fill a project."""
    c.require(family in ("vxworks653", "integrity178"), "unknown fixture")
    first = family == "vxworks653"
    return {
        "PROCESS_ATTRIBUTE_TYPE": {
            "size": 72 if first else 64, "alignment": 8,
            "members": (dict(PERIOD=[0, 8], TIME_CAPACITY=[8, 8], ENTRY_POINT=[16, 8],
                             STACK_SIZE=[24, 4], DEADLINE=[28, 4], BASE_PRIORITY=[32, 4], NAME=[36, 32])
                        if first else
                        dict(NAME=[0, 24], BASE_PRIORITY=[24, 2], PERIOD=[32, 8], TIME_CAPACITY=[40, 8],
                             ENTRY_POINT=[48, 8], STACK_SIZE=[56, 4], DEADLINE=[60, 4]))},
        "PARTITION_STATUS_TYPE": dict(size=24, alignment=8,
                                      members=dict(PERIOD=[0, 8], DURATION=[8, 8], OPERATING_MODE=[16, 4])),
        "SAMPLING_PORT_STATUS_TYPE": dict(size=16, alignment=8,
                                          members=dict(REFRESH_PERIOD=[0, 8], MAX_MESSAGE_SIZE=[8, 4],
                                                       PORT_DIRECTION=[12, 4]))}


def unit(layout):
    """Emit only constant project symbols and decimal integers. No paths or vendor text."""
    lines = ['/* P11 generated static layout comparison. No service implementation. */',
             '#include <stddef.h>', '#include "link11.h"', '#include "binding11.h"']

    def check(expression, value, label):
        c.integer(value, label, 0, 65536)
        lines.append(f'_Static_assert(({expression}) == {value}, "P11_ABI_{label}");')

    for name, keys in STRUCTS.items():
        row = layout[name]
        check(f"sizeof({name})", row["size"], name+"_SIZE")
        check(f"_Alignof({name})", row["alignment"], name+"_ALIGN")
        for key in keys:
            position, width = row["members"][key]
            check(f"offsetof({name},{key})", position, name+"_"+key+"_OFFSET")
            check(f"sizeof((({name} *)0)->{key})", width, name+"_"+key+"_WIDTH")
    return "\n".join(lines)+"\n"
