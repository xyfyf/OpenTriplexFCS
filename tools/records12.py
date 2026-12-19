# SPDX-License-Identifier: GPL-3.0-or-later
"""Validate the v0.12 entry points and the meaning of their displayed numbers."""
import argparse
import csv
from collections import Counter
import re
from pathlib import Path
from xml.etree import ElementTree

from check_api import link_inputs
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
            if name in ("simulation/distributed/README", "docs/Flight-Control") and block.startswith("mermaid\n"):
                graph = re.sub(r'\["[^"\n]+"\]', '[""]', block)
                return re.sub(r'-->\|"[^"|\n]+"\|', '-->|""|', graph)
            if name == "simulation/viewer/README":
                return re.sub(r' --lang (?:en|zh-CN)(?=\n)', '', block)
            return block
        require(list(map(canonical, first[1])) == list(map(canonical, second[1])),
                ("different commands", name))
    for svg in DOC.glob("*.svg"):
        art = ElementTree.parse(svg)
        require(art.find("{*}title") is not None and art.find("{*}desc") is not None, svg.name)
        require(art.find(".//{*}script") is None, svg.name)


SIZE_ROWS = {
    "algorithms": ("Flight software", "飞控算法"),
    "runtime": ("Runtime", "运行库"),
    "simulation": ("Simulation", "仿真"),
    "sensors": ("Sensors", "传感器"),
    "partition": ("Partition integration", "分区接入"),
    "bench": ("Bench", "台架"),
    "flight/platform": ("Earlier controller and platform", "早期控制及平台"),
    "host": ("Host programs and tools", "主机程序与工具"),
    "tests": ("Tests", "测试"),
}


def guide_sizes(doc, language, groups):
    """Replace only the displayed counts. Refuse to guess if the layout changed."""
    # Both translations use the same field order. Match standalone numbers
    # only, leaving digits inside commands such as python3 and records12 alone.
    summaries = {
        "tools/source_count.py --files": (
            groups[".cpp"]["files"], groups[".cpp"]["code"],
            groups["libraries"]["files"], groups["libraries"]["code"]),
        "../../tools/source_count.py)": (
            groups[".h"]["files"], groups[".hpp"]["files"], groups[".inc"]["files"],
            groups["cpp"]["lines"], groups["cpp"]["code"], groups["core"]["code"],
            groups[".v"]["files"], groups[".v"]["lines"]),
    }
    number = re.compile(r"\b[0-9]+(?:,[0-9]+)*\b")
    for anchor, values in summaries.items():
        lines = [line for line in doc.splitlines() if anchor in line]
        require(len(lines) == 1 and len(number.findall(lines[0])) == len(values),
                ("unexpected guide size fields", anchor))
        fields = iter(values)
        doc = doc.replace(lines[0], number.sub(lambda _: f"{next(fields):,}", lines[0]), 1)
    for key, names in SIZE_ROWS.items():
        row = rf"^(\| {re.escape(names[language])} \| )[0-9,]+(?= \|)"
        doc, matches = re.subn(row, lambda m: m[1] + f"{groups[key]['code']:,}", doc, flags=re.M)
        require(matches == 1, ("missing or duplicate guide size row", names[language]))
    # File counts are available without a compiler. The actual function
    # count is a link-check result and must never be inferred from source text.
    headers, implementations = link_inputs()
    labels = (("public headers", "份公开头文件"), ("C++ implementations", "份 C++ 实现"))
    for words, files in zip(labels, (headers, implementations)):
        field = rf"(?m)^([^\n]*tools/check_api\.py --cxx g\+\+[^\n]*?\b)[0-9]+(?= {re.escape(words[language])})"
        doc, matches = re.subn(field, lambda m: m[1] + str(len(files)), doc)
        require(matches == 1, ("missing or duplicate API inventory", words[language]))
    return doc


def sizes(update=False):
    require(counts('/* hi\n*/ int x;\n// note\n"//";\n')["code"] == 2, "C lexical rules")
    require(counts("wire a=1'b1;\n// test\nwire b=1'b0;", True)["code"] == 2, "RTL lexical rules")
    require(python_counts('"Module"\n# comment\ndef f():\n    "help"\n    return 1\n')["code"] == 2,
            "Python lexical rules")
    groups = {k: Counter() for k in (*SIZE_ROWS, "cpp", "core", "libraries", ".v", *CPP_FILES)}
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
            groups[key].update(info)
            groups["cpp"].update(info)
            if key not in ("tests", "host"):
                groups["core"].update(info)
    require(len(paths) == len({x.lower() for x in paths}), "ambiguous program paths")
    # Validate both layouts before writing either file. Work in bytes to
    # preserve the original line endings, including on Windows.
    changes = {}
    for language, name in enumerate(("Guide.md", "Guide.zh-CN.md")):
        path = DOC / name
        doc = path.read_bytes().decode("utf8")
        refreshed = guide_sizes(doc, language, groups)
        if refreshed != doc:
            changes[path] = refreshed
    if changes and not update:
        guides = ", ".join(path.name for path in changes)
        raise ValueError(f"Stale counts in {guides}. Run python3 -B tools/records12.py --update-sizes")
    for path, text in changes.items():
        path.write_bytes(text.encode("utf8"))
        print("Updated counts in", path.name)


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
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--update-sizes", action="store_true",
                        help="Refresh the source counts in both guides. By default, only check them.")
    args = parser.parse_args()
    documents()
    evidence()
    sizes(args.update_sizes)
    print("PASS paired guides, commands, article links, line counts and adverse-case totals")
