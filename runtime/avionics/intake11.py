"""Prepare disabled private review templates. This module never invokes a compiler."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import json
from pathlib import Path
import contracts11 as c
import abi11

SERVICES = ("GET_PARTITION_STATUS CREATE_SAMPLING_PORT GET_SAMPLING_PORT_STATUS CREATE_PROCESS "
            "START SET_PARTITION_MODE GET_TIME READ_SAMPLING_MESSAGE WRITE_SAMPLING_MESSAGE "
            "PERIODIC_WAIT RAISE_APPLICATION_ERROR STOP_SELF").split()
IDENTITY = ("target", "sdk_version", "bsp_version", "board", "processor", "toolchain_version", "review_id")
WIDTHS = ("process_id_bytes", "port_id_bytes", "name_bytes", "message_size_bytes")
KEYS = ("sdk_record", "bsp_record")
FAMILIES = ("vxworks653", "integrity178")
ROOT = Path(__file__).resolve().parents[2]


def form(cfg, kind):
    """Return a blank local attestation. No values here assert supplier support."""
    shared = {key: cfg[key] for key in IDENTITY}
    body = ({"layout": abi11.blank(), "apex_revision": "TBD", "services": dict.fromkeys(SERVICES, "TBD"),
             **dict.fromkeys(WIDTHS, None), "tick_ns": None, "stack_unit_bytes": None}
            if kind == "sdk_record" else
            {"cpu": "TBD", "startup": "TBD", "scheduler": "TBD", "cache_dma": "TBD",
             "time_source": "TBD", "warm_epoch": "TBD", "hm": "TBD", "isolation": "TBD"})
    return dict(format="P11-I1", kind=kind, **shared, body=body)


def check(records, cfg, report):
    c.exact(records, KEYS, "supplier record set")
    for kind, row in records.items():
        model = form(cfg, kind)
        c.exact(row, model, kind)
        c.require(all(row[key] == model[key] for key in model if key != "body"),
                  "supplier record mismatch "+kind)
        body = row["body"]
        c.exact(body, model["body"], kind+" review fields")
        if kind == "sdk_record":
            c.require(c.label(body["apex_revision"]), "controlled APEX revision")
            c.exact(body["services"], SERVICES, "service review set")
            c.require(all(c.label(ref) for ref in body["services"].values()), "APEX mapping references")
            for key in ("tick_ns", "stack_unit_bytes"):
                c.integer(body[key], key, report[key], report[key])
            for key in WIDTHS:
                lower, upper = (15, 256) if key == "name_bytes" else (1, 8)
                report[key] = c.integer(body[key], key, lower, upper)
            report["layout"] = abi11.validate(body["layout"], body)
        else:
            c.require(all(c.label(ref) for ref in body.values()), "BSP review references")
    return report


def save(path, data):
    with path.open("x", encoding="utf8", newline="\n") as f:
        json.dump(data, f, indent=2)
        f.write("\n")


def templates(dest):
    dest = dest.resolve()
    if dest.is_relative_to(ROOT):
        raise ValueError("Select a new private review folder outside the checkout.")
    dest.mkdir(parents=True, exist_ok=False)
    for family in FAMILIES:
        root = dest/family
        root.mkdir()
        files = {"compiler": "TBD", "mapping": "p11_project.h"}
        for kind in (*KEYS, *sorted(c.KEYS)):
            files[kind] = kind+".json"
        cfg = dict.fromkeys(IDENTITY, "TBD")
        cfg.update(format="P11-1", target=family, flags=[],
                   inputs={k: {"path": v, "sha256": "TBD"} for k, v in files.items()})
        save(root/"p11-private.json", cfg)
        for kind in KEYS:
            save(root/files[kind], form(cfg, kind))
        for kind in sorted(c.KEYS):
            # No synthetic resource values are copied into private templates.
            body = dict.fromkeys(c.synthetic(family)[kind]["body"], None)
            save(root/files[kind], dict(format="P11-C1", kind=kind, target=family,
                                        board="TBD", review_id="TBD", body=body))
        header = (
            "/* Disabled review placeholder. Keep outside the public tree. */\n"
            "#error P11_REPLACE_WITH_CONTROLLED_PROJECT_BINDING\n"
            "/* Map supplier declarations, units, reserved IDs and signatures.\n"
            " * Review binding11.h and review11.cpp before enabling local compilation. */\n"
            "#define P11_MAPPING_REVIEWED 0\n"
            f"#define P11_FAMILY_ID {653 if family == 'vxworks653' else 178}\n")
        (root/files["mapping"]).write_text(header, encoding="ascii", newline="\n")
    print("Wrote two disabled review templates. No supplier data, objects or verification.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True, help="New directory outside the source tree")
    templates(p.parse_args().out)
