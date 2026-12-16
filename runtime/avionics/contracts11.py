"""Offline, vendor-neutral review mirror for the P11 simulation partition.
The JSON records describe a proposed integration, never generated OS tables.
"""
# SPDX-License-Identifier: GPL-3.0-or-later
import json
from pathlib import Path

PERIOD = 5_000_000
START = 250_000
PREPARE = 3_200_000
FINISH = 3_500_000
REFRESH = 2_000_000
CLOCK_MARGIN = 10_000
PORTS = (("T11_SIL_IN", "DESTINATION"), ("T11_SIL_REVIEW", "SOURCE"))
EVENTS = {"application", "deadline", "memory", "stack", "hardware", "initialization"}
SECTIONS = {"code": "RX", "constants": "R", "state": "RW", "stack": "RW"}
KEYS = {"module_schedule", "memory_map", "hm_table"}


def require(ok, why):
    if not ok:
        raise ValueError(why)


def integer(value, name, lo, hi):
    require(type(value) is int and lo <= value <= hi, name)
    return value


def exact(obj, keys, name):
    require(isinstance(obj, dict) and set(obj) == set(keys), name)


def label(value):
    return (isinstance(value, str) and value == value.strip() and 0 < len(value) <= 128 and
            value.upper() not in ("TBD", "UNKNOWN", "REPLACE") and value.isprintable())


def read(path):
    def unique(items):
        obj = dict(items)
        require(len(obj) == len(items), "duplicate JSON key")
        return obj
    def invalid(text):
        raise ValueError("non-finite JSON literal "+text)
    return json.loads(Path(path).read_text(encoding="utf-8-sig"),
                      object_pairs_hook=unique, parse_constant=invalid)


def timeline(data):
    names = ("major_ns", "period_ns", "phase_ns", "tick_ns", "windows", "ports",
             "priority", "stack_units", "stack_unit_bytes", "clock_error_ns", "arrival_ns")
    exact(data, names, "module schedule fields")
    tick = integer(data["tick_ns"], "tick_ns", 1, 1000)
    require(all(n % tick == 0 for n in (START, PREPARE, FINISH, REFRESH, PERIOD)),
            "APEX tick cannot express all limits")
    integer(data["period_ns"], "period_ns", PERIOD, PERIOD)
    major = integer(data["major_ns"], "major_ns", PERIOD, 1_000_000_000)
    phase = integer(data["phase_ns"], "phase_ns", 0, PERIOD-1)
    require(major % PERIOD == phase % tick == 0, "major frame or release phase")
    integer(data["priority"], "priority", 1, 65535)
    integer(data["stack_units"], "stack_units", 1, 2**31-1)
    integer(data["stack_unit_bytes"], "stack_unit_bytes", 1, 32)
    windows = data["windows"]
    require(isinstance(windows, list) and 0 < len(windows) <= 4096, "window count")
    intervals = []
    for w in windows:
        exact(w, ("partition", "start_ns", "duration_ns"), "window fields")
        require(label(w["partition"]), "partition name")
        a = integer(w["start_ns"], "window start", 0, major-1)
        length = integer(w["duration_ns"], "window duration", 1, major)
        require(a+length <= major and a % tick == length % tick == 0, "window bounds or alignment")
        intervals.append((a, a+length, w["partition"]))
    intervals.sort()
    require(all(left[1] <= right[0] for left, right in zip(intervals, intervals[1:])),
            "overlap on the selected CPU")
    slots = [(a, b) for a, b, part in intervals if part == "T11_SIL"]
    require(len(slots) == major//PERIOD, "one SIL window per release")
    for i, (a, b) in enumerate(slots):
        due = phase+i*PERIOD
        require(a <= due and b >= due+FINISH, "uncovered release or final check")
    # Worst-case age of a sample when the receiver starts to read it.
    # Read completion is still checked against the actual timestamp at run time.
    arrival = integer(data["arrival_ns"], "arrival_ns", -REFRESH, 0)
    skew = integer(data["clock_error_ns"], "clock_error_ns", 0, CLOCK_MARGIN)
    require(arrival+skew <= 0 and START-arrival+skew <= REFRESH, "arrival/clock budget")
    require(isinstance(data["ports"], list) and len(data["ports"]) == 2, "port count")
    for row, (name, direction) in zip(data["ports"], PORTS):
        exact(row, ("name", "direction", "size", "refresh_ns"), "port fields")
        require((row["name"], row["direction"]) == (name, direction), "sampling port identity")
        integer(row["size"], "message size", 48, 48)
        integer(row["refresh_ns"], "refresh_ns", REFRESH, REFRESH)
    return len(slots)


def memory(data, schedule):
    exact(data, ("address_bits", "regions", "state_bytes", "peak_stack_bytes"), "memory map fields")
    bits = integer(data["address_bits"], "address_bits", 16, 64)
    size = integer(data["state_bytes"], "state_bytes", 1, 2**31-1)
    peak = integer(data["peak_stack_bytes"], "peak_stack_bytes", 1, 2**31-1)
    allocated = schedule["stack_units"]*schedule["stack_unit_bytes"]
    require(peak <= allocated, "declared stack use exceeds allocation")
    require(isinstance(data["regions"], list) and 4 <= len(data["regions"]) <= 256, "region count")
    intervals, seen = [], set()
    for r in data["regions"]:
        exact(r, ("name", "address", "bytes", "access", "dma_write"), "region fields")
        name = r["name"]
        require(label(name) and name not in seen, "region name")
        seen.add(name)
        a = integer(r["address"], "address", 0, 2**bits-1)
        length = integer(r["bytes"], "region length", 1, 2**bits)
        require(a+length <= 2**bits, "address wrap")
        require(r["access"] in ("R", "RW", "RX", "NONE") and
                type(r["dma_write"]) is bool, "permissions")
        if name in SECTIONS:
            require(r["access"] == SECTIONS[name] and not r["dma_write"], "SIL section permissions")
        if name == "stack":
            require(length >= allocated, "stack region smaller than allocation")
        if name == "state":
            require(length >= size, "state region smaller than declared usage")
        intervals.append((a, a+length))
    require(SECTIONS.keys() <= seen, "missing SIL memory section")
    intervals.sort()
    require(all(x[1] <= y[0] for x, y in zip(intervals, intervals[1:])), "region overlap")


def health(data):
    exact(data, ("application_code", "events"), "HM table fields")
    integer(data["application_code"], "application_code", 0, 2**31-1)
    exact(data["events"], EVENTS, "missing or unknown HM event")
    for name, action in data["events"].items():
        require(action in ("END_TRIAL", "ISOLATE", "NEW_EPOCH"), "unhandled HM event "+name)


def validate(records, cfg):
    exact(records, KEYS, "normalized record set")
    tables = {}
    for key, document in records.items():
        exact(document, ("format", "kind", "target", "board", "review_id", "body"), key)
        require(document["format"] == "P11-C1" and document["kind"] == key, "contract type")
        require(all(label(document[k]) and document[k] == cfg[k] for k in
                    ("target", "board", "review_id")), "contract identity "+key)
        tables[key] = document["body"]
    schedule = tables["module_schedule"]
    releases = timeline(schedule)
    memory(tables["memory_map"], schedule)
    health(tables["hm_table"])
    return {"releases": releases, "tick_ns": schedule["tick_ns"], "priority": schedule["priority"],
            "major_ns": schedule["major_ns"], "phase_ns": schedule["phase_ns"],
            "clock_error_ns": schedule["clock_error_ns"],
            "stack_unit_bytes": schedule["stack_unit_bytes"],
            "stack_units": schedule["stack_units"], "state_bytes": tables["memory_map"]["state_bytes"],
            "hm_code": tables["hm_table"]["application_code"]}


def synthetic(family):
    """Two deliberately artificial schedule/stack conventions for host tests."""
    require(family in ("vxworks653", "integrity178"), "family")
    first = family == "vxworks653"
    tick, units, width, priority = (1, 65536, 1, 21) if first else (1000, 32768, 2, 37)
    windows = []
    for i in range(20):
        windows += [dict(partition="T11_SIL", start_ns=i*PERIOD, duration_ns=4000000),
                    dict(partition="TEST_IO", start_ns=i*PERIOD+4000000, duration_ns=1000000)]
    ports = [dict(name=name, direction=direction, size=48, refresh_ns=REFRESH)
             for name, direction in PORTS]
    sections = [dict(name=key, address=0x100000+i*0x40000, bytes=0x40000,
                     access=access, dma_write=False) for i, (key, access) in enumerate(SECTIONS.items())]
    data = {
        "module_schedule": dict(period_ns=PERIOD, major_ns=20*PERIOD, tick_ns=tick, phase_ns=0,
                                priority=priority, stack_units=units, stack_unit_bytes=width,
                                windows=windows, ports=ports, clock_error_ns=10000, arrival_ns=-100000),
        "memory_map": dict(address_bits=32, state_bytes=131072, peak_stack_bytes=60000, regions=sections),
        "hm_table": dict(application_code=11, events={k: "END_TRIAL" for k in sorted(EVENTS)})}
    return {key: dict(format="P11-C1", kind=key, target=family, board="test", review_id="test", body=row)
            for key, row in data.items()}


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--examples", type=Path, help="Write two sets of host-only sample JSON records")
    options = parser.parse_args()
    for family in ("vxworks653", "integrity178"):
        records = synthetic(family)
        print(family, "HOST_ONLY", validate(records, dict(target=family, board="test", review_id="test")))
        if options.examples:
            directory = options.examples/family
            directory.mkdir(parents=True, exist_ok=False)
            for kind, record in records.items():
                (directory/(kind+".json")).write_text(json.dumps(record, indent=2)+"\n", encoding="ascii")
