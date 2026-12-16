"""Mutation tests of the local review contract. All records are host fixtures."""
# SPDX-License-Identifier: GPL-3.0-or-later
from copy import deepcopy
import contracts11 as c


def exercise(family):
    original = c.synthetic(family)
    cfg = dict(target=family, board="test", review_id="test")
    assert c.validate(original, cfg)["releases"] == 20
    tests = [
        ("module_schedule", "major_ns", 99999999),
        ("module_schedule", "phase_ns", 1_000_000),
        ("module_schedule", "period_ns", 4000000),
        ("module_schedule", "priority", True),
        ("module_schedule", "tick_ns", 333),
        ("module_schedule", "stack_units", -1),
        ("module_schedule", "stack_unit_bytes", 0),
        ("module_schedule", "stack_unit_bytes", 33),
        ("module_schedule", "stack_unit_bytes", 16),
        ("module_schedule", "windows.0.duration_ns", 3499000),
        ("module_schedule", "windows.1.start_ns", 3999000),
        ("module_schedule", "windows.2.start_ns", 5001000),
        ("module_schedule", "windows.4.partition", "other"),
        ("module_schedule", "windows.39.duration_ns", 1001000),
        ("module_schedule", "windows.38.start_ns", None),
        ("module_schedule", "ports.0.direction", "SOURCE"),
        ("module_schedule", "ports.1.name", "T11_SIL_IN"),
        ("module_schedule", "ports.1.refresh_ns", 1999999),
        ("module_schedule", "ports.1.size", 49),
        ("module_schedule", "arrival_ns", -1750000),
        ("module_schedule", "arrival_ns", -9999),
        ("module_schedule", "clock_error_ns", 100001),
        ("module_schedule", "clock_error_ns", 10001),
        ("module_schedule", "clock_error_ns", -1),
        ("memory_map", "state_bytes", 262145),
        ("memory_map", "peak_stack_bytes", 65537),
        ("memory_map", "regions.3.bytes", 65535),
        ("memory_map", "regions.2.address", 1048576),
        ("memory_map", "regions.1.address", 0xffffffff),
        ("memory_map", "regions.1.name", "stack"),
        ("memory_map", "regions.0.access", "RW"),
        ("memory_map", "regions.2.access", "RWX"),
        ("memory_map", "regions.3.dma_write", True),
        ("memory_map", "address_bits", 16),
        ("hm_table", "events.deadline", "IGNORE"),
        ("hm_table", "events.memory", None),
        ("hm_table", "events.initialization", "REUSE_EPOCH"),
        ("hm_table", "application_code", -1),
    ]
    for kind, path, value in tests:
        bad = deepcopy(original)
        node = bad[kind]["body"]
        parts = path.split(".")
        for field in parts[:-1]:
            node = node[int(field) if field.isdigit() else field]
        if value is None:
            del node[parts[-1]]
        else:
            node[parts[-1]] = value
        try:
            c.validate(bad, cfg)
        except ValueError:
            continue
        raise AssertionError((family, kind, path))
    for key in ("target", "review_id", "kind", "board", "format"):
        bad = deepcopy(original)
        bad["memory_map"][key] = "mismatch"
        try:
            c.validate(bad, cfg)
        except ValueError:
            continue
        raise AssertionError((family, key))
    schedule = original["module_schedule"]["body"]
    schedule["arrival_ns"] = -1740000
    schedule["windows"][0]["duration_ns"] = c.FINISH
    c.validate(original, cfg)
    print(f"PASS {family} normalized record sets accepted=2 rejected={len(tests)+5}")


if __name__ == "__main__":
    for candidate in ("vxworks653", "integrity178"):
        exercise(candidate)
