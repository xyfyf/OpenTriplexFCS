# SPDX-License-Identifier: GPL-3.0-or-later
"""Count physical lines and nonblank non-comment program lines. No Git required.

From the project root: python3 -B tools/source_count.py [--files] [--all]
Use a clean source tree. Tests, host tools and headers are deliberately
separate from the controller. This is a size inventory, not coverage.
--all adds Python (excluding docstrings from the code column) and a
combined C++, headers, included fragments, Verilog and Python total. Build files,
markup, generated reports, circuit drawings and data are out of scope.
"""
import argparse
import ast
import io
import re
import tokenize
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CPP_FILES = (".cpp", ".h", ".hpp", ".inc")
# Preserve quoted text when removing comments. Count directives, braces and
# mixed lines as code. This is a lexical count, not preprocessed statements.
TOKEN = re.compile(r'''("(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*')|//[^\n]*|/\*.*?\*/''', re.DOTALL)


VERILOG = re.compile(r'("(?:\\.|[^"\\])*")|//[^\n]*|/\*.*?\*/', re.DOTALL)


def counts(text, verilog=False):
    # The apostrophe in a Verilog literal such as 1'b0 is not a C quote.
    token = VERILOG if verilog else TOKEN
    stripped = token.sub(lambda match: match[0] if match[1] else "\n" * match[0].count("\n"), text)
    return Counter(files=1, lines=len(text.splitlines()), code=sum(bool(s.strip()) for s in stripped.splitlines()))


def python_counts(text):
    """Count rows occupied by Python tokens except comments and docstrings."""
    skipped = {tokenize.INDENT, tokenize.DEDENT, tokenize.COMMENT, tokenize.NL,
               tokenize.NEWLINE, tokenize.ENDMARKER, tokenize.ENCODING}
    docstrings = set()
    for node in ast.walk(ast.parse(text)):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            if ast.get_docstring(node, clean=False) is not None:
                value = node.body[0].value
                docstrings.update(range(value.lineno, value.end_lineno+1))
    occupied = set()
    for token in tokenize.generate_tokens(io.StringIO(text).readline):
        if token.type not in skipped:
            occupied.update(range(token.start[0], token.end[0]+1))
    lines = text.splitlines()
    return Counter(files=1, lines=len(lines), code=sum(bool(lines[n-1].strip()) for n in occupied-docstrings))


def category(path):
    s = path.as_posix()
    if s.startswith(("engineering/navigation/", "engineering/control/")):
        if path.name.startswith("test_"):
            return "tests"
        if path.name == "benchmark.cpp" or path.parent.name == "client":
            return "host"
        return "algorithms"
    if s.startswith("simulation/"):
        return "tests" if path.name.startswith("test_") else "simulation"
    if s.startswith(("runtime/tests/", "hardware/test/", "engineering/tests/")):
        return "tests"
    if s.startswith(("runtime/avionics/host/", "tools/", "bench/rtos/", "hardware/partition/host12.",
                     "hardware/analysis/wire12.", "hardware/sil/main12.")) or path.parent.as_posix() == "runtime":
        return "host"
    if s.startswith("runtime/avionics/"):
        return "partition"
    if s.startswith("hardware/"):
        return "bench"
    if s.startswith("engineering/sensors/"):
        return "sensors"
    if s.startswith("engineering/"):
        return "flight/platform"
    return "runtime"


def library_sources(root):
    """Use the actual CMake source lists, never a guess based on directory names."""
    file = root / "engineering/control/FlightSources.cmake"
    text = file.read_text(encoding="utf8")
    result = {}
    for name in ("flight", "computer"):
        block = re.search(r"^set\(" + name + r"_sources\n([^)]*)\)$", text, re.M)
        if not block:
            raise ValueError("missing CMake source list for " + name)
        paths = block[1].split()
        if not paths:
            raise ValueError("empty CMake source list for " + name)
        for entry in paths:
            path = Path(entry)
            if (path in result or path.suffix != ".cpp" or not (root / path).is_file()
                    or category(path) in {"tests", "host", "simulation"}):
                raise ValueError("unexpected standalone source " + entry)
            result[path] = name
    return result


def inventory(root, include_python=False):
    for folder in ("engineering", "runtime", "hardware", "tools", "simulation", "bench"):
        for path in sorted((root / folder).rglob("*")):
            if path.is_file() and path.suffix in (*CPP_FILES, ".v"):
                yield path.relative_to(root), counts(path.read_text(encoding="utf-8-sig"), path.suffix == ".v")
    if include_python:
        for folder in ("engineering", "runtime", "hardware", "tools", "bench", "assurance", "simulation", "."):
            for path in sorted((root / folder).glob("*.py" if folder == "." else "**/*.py")):
                yield path.relative_to(root), python_counts(path.read_text(encoding="utf-8-sig"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--files", action="store_true")
    parser.add_argument("--all", action="store_true")
    args = parser.parse_args()
    totals = {s: Counter() for s in (*CPP_FILES, ".v", "C++ with headers and inc",
                                     "flight library .cpp", "computer library .cpp",
                                     "standalone libraries .cpp")}
    sources = library_sources(ROOT)
    if args.all:
        totals.update({".py": Counter(), "all-programs": Counter()})
    by_area = {}
    print("scope,files,physical,code")
    for path, values in inventory(ROOT, args.all):
        totals[path.suffix].update(values)
        if args.all:
            totals["all-programs"].update(values)
        if path in sources:
            totals[sources[path] + " library .cpp"].update(values)
            totals["standalone libraries .cpp"].update(values)
        if path.suffix in CPP_FILES:
            totals["C++ with headers and inc"].update(values)
            by_area.setdefault(category(path), Counter()).update(values)
        if args.files:
            print(path.as_posix(), values["files"], values["lines"], values["code"], sep=",")
    for key, n in [*totals.items(), *sorted(by_area.items())]:
        print(key, n["files"], n["lines"], n["code"], sep=",")


if __name__ == "__main__":
    main()
