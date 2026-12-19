# SPDX-License-Identifier: GPL-3.0-or-later
"""Validate the v0.12 entry points and the meaning of their displayed numbers."""
import csv
from collections import Counter
import re
from pathlib import Path
from xml.etree import ElementTree

from source_count import CPP_FILES, ROOT, category, counts, inventory, library_sources, python_counts

DOC = ROOT / "docs/v012"


def require(value, message):
    if not value:
        raise ValueError(message)


def links(path):
    text = path.read_text(encoding="utf8")
    refs = re.findall(r'(?:\]\(|href="|src=")([^\s)#"]+)', text)
    for ref in refs:
        if ref.startswith("https://"):
            continue
        dest = (path.parent / ref).resolve()
        require(dest.is_relative_to(ROOT) and dest.exists(), (path, ref))
        # Match the spelling of the actual entry even on a case-insensitive host.
        require(dest.name in {item.name for item in dest.parent.iterdir()}, ref)
    return Counter(ref.replace(".zh-CN", "") for ref in refs), re.findall(r"```(.*?)```", text, re.S)


def documents():
    for name in ("README", "hardware/README", "docs/Algorithms", "docs/Flight-Control", "docs/Transition",
                 "docs/v012/Guide", "docs/v012/Results",
                 "docs/v012/Assurance", "docs/references/Simulation-Ecosystem",
                 "simulation/README", "simulation/authority/README", "simulation/authority/Yaw",
                 "simulation/comparison/README", "simulation/continuation/README", "simulation/descent/README",
                 "simulation/descent/Recovery",
                 "simulation/distributed/README", "simulation/distributed/Height",
                 "simulation/feedback/README", "simulation/reference/README", "simulation/sensitivity/README",
                 "simulation/viewer/README",
                 "simulation/peripheral/README", "simulation/peripheral/IRQ", "assurance/simulation/README",
                 "simulation/peripheral/Loss", "simulation/peripheral/Rate", "assurance/simulation/Recovery",
                 "assurance/simulation/Descent", "tools/publication/README"):
        first, second = (links(ROOT / (name + suffix)) for suffix in (".md", ".zh-CN.md"))
        require(first[0] == second[0], (name, first[0]-second[0], second[0]-first[0]))
        # Translate only diagram labels and viewer language flags. The
        # graph edges, remaining arguments and block ordering must match.
        def canonical(block):
            if name == "simulation/distributed/README" and block.startswith("mermaid\n"):
                return re.sub(r'\["[^"\n]*"\]', '[""]', block)
            if name == "simulation/viewer/README":
                return re.sub(r' --lang (?:en|zh-CN)(?=\n)', '', block)
            return block
        require(list(map(canonical, first[1])) == list(map(canonical, second[1])),
                ("different commands", name))
    for svg in DOC.glob("*.svg"):
        art = ElementTree.parse(svg)
        require(art.find("{*}title") is not None and art.find("{*}desc") is not None, svg.name)
        require(art.find(".//{*}script") is None, svg.name)


def sizes():
    require(counts('/* hi\n*/ int x;\n// note\n"//";\n')["code"] == 2, "C lexical rules")
    require(counts("wire a=1'b1;\n// test\nwire b=1'b0;", True)["code"] == 2, "RTL lexical rules")
    require(python_counts('"Module"\n# comment\ndef f():\n    "help"\n    return 1\n')["code"] == 2,
            "Python lexical rules")
    groups = {k: Counter() for k in ("tests", "host", "core", "libraries", ".v", *CPP_FILES)}
    sources = library_sources(ROOT)
    for folder in ("engineering", "runtime", "hardware", "tools", "simulation", "bench"):
        require(not any((ROOT / folder).rglob("*.c")), ("unexpected C implementation", folder))
    paths = set()
    for path, info in inventory(ROOT, include_python=True):
        paths.add(path.as_posix())
        if path.suffix in groups:
            groups[path.suffix].update(info)
        if path in sources:
            groups["libraries"].update(info)
        if path.suffix in CPP_FILES:
            key = category(path)
            groups[key if key in ("tests", "host") else "core"].update(info)
    require(len(paths) == len({x.lower() for x in paths}), "ambiguous program paths")
    all_c = groups["tests"]+groups["host"]+groups["core"]
    for language in ("", ".zh-CN"):
        doc = (DOC / ("Guide" + language + ".md")).read_text(encoding="utf8")
        for number in (all_c["lines"], all_c["code"], groups["tests"]["code"], groups["host"]["code"],
                       groups["core"]["code"], groups[".cpp"]["files"], groups[".h"]["files"],
                       groups[".hpp"]["files"], groups[".cpp"]["code"], groups[".v"]["lines"],
                       groups["libraries"]["files"], groups["libraries"]["code"]):
            require(f"{number:,}" in doc, ("refresh guide size section", language, number))


def evidence():
    with (DOC / "data/missions.csv").open(encoding="ascii", newline="") as f:
        table = list(csv.DictReader(f))
    index = {row["case"]: row for row in table}
    require(len(index) == len(table) == 42, "bench population")
    require(sum(int(r["state_bytes"]) for r in table) == 305326448, "total bytes")
    require(Counter(r["phase"] for r in table if r["stage"] == "OK") == {"final": 25, "abort": 2},
            "terminal phases")
    for name, key, value in [("path-a", "lost", 18000), ("path-b", "lost", 18000),
                             ("spi", "reduced_frames", 20), ("i2c", "reduced_frames", 59),
                             ("gnss", "reduced_frames", 138), ("power", "reduced_frames", 27400),
                             ("i2c-common", "abort_frames", 96), ("split", "split_ends", 512)]:
        require(int(index[name][key]) == value, (name, key))
    require(index["airspeed"]["state_sha256"] == index["branch-air"]["state_sha256"], "abort traces")
    with (ROOT / "hardware/analysis/delivery.csv").open(encoding="ascii", newline="") as f:
        require(Counter(r["stage"] for r in csv.DictReader(f)) == {"NO_PAIR": 327, "OK": 148, "SPLIT": 5},
                "queue outcomes")


if __name__ == "__main__":
    documents()
    sizes()
    evidence()
    print("PASS paired guides, commands, article links, line counts and adverse-case totals")
