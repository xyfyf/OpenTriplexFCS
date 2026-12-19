"""Verify the v0.11 evidence cross-reference. No requirement gets closed here."""
# SPDX-License-Identifier: GPL-3.0-or-later
import csv
from collections import Counter
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT / "docs/v011"
FIELDS = ("id parent_ids hil_ids source symbol test dataset predicate expected_count kind "
          "objective_en objective_zh gap_en gap_zh status").split()
KINDS = {"HOST", "SIL", "ADVERSE", "ANALYSIS", "PROJECTION", "UNTESTED"}
TABLES = {"layout", "tilt", "height", "outages", "cuts", "power", "authority", "pad",
          "restarts", "windows", "partitions", "elapsed", "paired"}


SECONDARY = {"delays", "selection", "replay", "repeat", "launch"}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        headers = reader.fieldnames
        require(headers and len(headers) == len(set(headers)), f"missing or duplicate columns {path}")
        records = list(reader)
    require(records and all(None not in r and None not in r.values() for r in records), path)
    return records


def ids(path, field, value):
    records = read(path)
    names = {row["id"] for row in records}
    require(len(names) == len(records) and all(row[field] == value for row in records), path)
    return names


def local(name):
    path = (ROOT / name).resolve()
    require(path.is_relative_to(ROOT) and path.is_file() and path.suffix in (".py", ".cpp")
            and path.relative_to(ROOT).as_posix() == name, name)
    return path.read_text(encoding="utf8")


def audit(records):
    parents = ids(ROOT/"runtime/trace.csv", "status", "OPEN")
    tests = ids(ROOT/"assurance/hil_cases.csv", "execution", "NOT_RUN")
    require(len(parents) == 53 and len(tests) == 13, "baseline changed")
    seen, linked, unique, cache = set(), set(), set(), {}
    counts = Counter()
    for index, row in enumerate(records, 1):
        key = f"X11-{index:02d}"
        require(list(row) == FIELDS and row["id"] == key and row["status"] == "OPEN", key)
        require(all(value and value.strip() == value for value in row.values()), key)
        for field, allowed, recorded in (("parent_ids", parents, seen), ("hil_ids", tests, linked)):
            names = row[field].split(" ")
            require(len(set(names)) == len(names) and set(names) <= allowed, (key, field))
            recorded.update(names)
        for label in ("objective", "gap"):
            require(re.search("[a-zA-Z]", row[label+"_en"]) and
                    re.search("[\u4e00-\u9fff]", row[label+"_zh"]), (key, label))
        require(row["objective_en"] not in unique, (key, "duplicate objective"))
        unique.add(row["objective_en"])
        kind, table = row["kind"], row["dataset"]
        require(kind in KINDS, (key, kind))
        counts[kind] += 1
        if kind == "UNTESTED":
            require(row["expected_count"] == "0" and all(row[k] == "-" for k in
                    ("source", "symbol", "test", "dataset", "predicate")), (key, "unsupported evidence"))
            continue
        src = local(row["source"])
        require(local(row["test"]).strip() and re.fullmatch(r"[a-zA-Z_]\w*", row["symbol"]), key)
        prefix = r"^def\s+" if row["source"].endswith(".py") else r"^(?:[\w*]+\s+)+\*?"
        require(re.search(prefix + row["symbol"] + r"\s*\(", src, re.M), (key, row["symbol"]))
        require(table in TABLES | SECONDARY, (key, table))
        if table not in cache:
            cache[table] = read(DOC/("portability" if table in SECONDARY else "data")/(table+".csv"))
        conditions = {}
        for pattern in row["predicate"].split("|"):
            k, sep, value = pattern.partition("=")
            require(sep and value and k in cache[table][0] and k not in conditions, (key, pattern))
            conditions[k] = value
        if table == "cuts":
            require(conditions.get("basis") == ("projection" if kind == "PROJECTION" else "injected"), key)
        else:
            require(kind != "PROJECTION", key)
        matches = sum(all(r[k] == v for k, v in conditions.items()) for r in cache[table])
        require(matches > 0 and str(matches) == row["expected_count"], (key, table, matches))
    require(seen == parents and linked == tests, (parents - seen, tests - linked))
    require(set(counts) == KINDS and len(records) == 50, counts)
    return counts


if __name__ == "__main__":
    print("PASS v0.11 open links", dict(audit(read(DOC/"trace.csv"))))
    print("All 53 parents remain OPEN. All 13 physical trials remain NOT_RUN.")
