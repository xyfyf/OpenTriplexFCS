# SPDX-License-Identifier: GPL-3.0-or-later
"""Count physical lines and nonblank non-comment C lines. No Git required.

From the project root: python3 -B tools/source_count.py [--files] [--all]
Use a clean source tree. Tests, host tools and headers are deliberately
separate from the controller. This is a size inventory, not coverage.
--all adds Python (excluding docstrings from the code column) and a
combined C, headers, C fragments, Verilog and Python total. Build files,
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
    if s.startswith("simulation/"):
        return "tests" if path.name.startswith("test_") else "simulation"
    if s.startswith(("runtime/tests/", "hardware/test/", "engineering/tests/")):
        return "tests"
    if s.startswith(("runtime/avionics/host/", "tools/", "hardware/partition/host12.",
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


def inventory(root, include_python=False):
    for folder in ("engineering", "runtime", "hardware", "tools", "simulation"):
        for path in sorted((root / folder).rglob("*")):
            if path.is_file() and path.suffix in {".c", ".h", ".inc", ".v"}:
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
    totals = {s: Counter() for s in (".c", ".h", ".inc", ".v", "C+headers", "C+headers+inc")}
    if args.all:
        totals.update({".py": Counter(), "C+headers+inc+Verilog+Python": Counter()})
    by_area = {}
    print("scope,files,physical,code")
    for path, values in inventory(ROOT, args.all):
        totals[path.suffix].update(values)
        if args.all:
            totals["C+headers+inc+Verilog+Python"].update(values)
        if path.suffix in {".c", ".h"}:
            totals["C+headers"].update(values)
        if path.suffix in {".c", ".h", ".inc"}:
            totals["C+headers+inc"].update(values)
            by_area.setdefault(category(path), Counter()).update(values)
        if args.files:
            print(path.as_posix(), values["files"], values["lines"], values["code"], sep=",")
    for key, n in [*totals.items(), *sorted(by_area.items())]:
        print(key, n["files"], n["lines"], n["code"], sep=",")


if __name__ == "__main__":
    main()
