"""Check host C API completeness. Python standard library, Zig cc or GCC.

The compiler resolves active preprocessor branches. Only line markers from
project headers contribute declarations. The generated link probe takes
addresses and never calls into the application. No target or RTOS build.
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
BENCH = ("hardware/logic", "hardware/sil", "hardware/partition",
         "simulation/distributed", "simulation/continuation")
PUBLIC = ("engineering/flight", "engineering/sensors/include", "runtime/include", *BENCH)
IMPLEMENTATION = ("engineering/flight", "engineering/sensors", "runtime/src", *BENCH)
# These are standalone programs. Their main and synthetic APEX services
# are linked separately, once for each host ABI, by the CMake tests.
PROGRAMS = {"hardware/sil/main12.c", "hardware/partition/host12.c",
            "simulation/distributed/worker.c", "simulation/continuation/main12.c"}
MARKER = re.compile(r'^#\s*(?:line\s+)?\d+\s+"((?:\\.|[^"\\])*)"')
TOKEN = re.compile(r'"(?:\\.|[^"\\])*"|[A-Za-z_]\w*|[{}(),;*]')


def files(dirs: tuple[str, ...], pattern: str) -> list[Path]:
    result = []
    for name in dirs:
        paths = sorted((ROOT / name).rglob(pattern))
        if not paths:
            raise ValueError(f"no {pattern} files in {name}")
        result.extend(paths)
    return result


def project_text(output: str, headers: list[Path]) -> dict[Path, str]:
    # A basename match would also select unrelated platform headers.
    fragments = {h: [] for h in headers}
    current = None
    for line in output.splitlines():
        marker = MARKER.match(line)
        if marker:
            name = marker.group(1).replace("\\\\", "\\")
            current = None if name.startswith("<") else Path(name)
        elif current in fragments and not line.startswith("#"):
            fragments[current].append(line)
    return {h: "\n".join(lines) for h, lines in fragments.items()}


def declarations(text: str) -> list[str]:
    """File-scope function prototypes in the project's C11 header style.

    Ignore aggregate fields (including callback pointers), nested argument
    lists, attributes, assertions, typedefs and inline bodies. Report an
    unsupported declaration instead of silently ignoring an unknown style.
    """
    result, statement = [], []
    braces = parens = 0
    for token in TOKEN.findall(text):
        if token == "{":
            braces += 1
        elif token == "}":
            braces -= 1
            if braces == 0 and "inline" in statement:
                statement.clear()
        elif braces:
            continue
        elif token == "(":
            if not parens:
                statement.append(token)
            parens += 1
        elif token == ")":
            parens -= 1
        elif parens:
            continue
        elif token == ";":
            if statement and statement[0] not in ("typedef", "_Static_assert", "static_assert"):
                names = [statement[i-1] for i, t in enumerate(statement) if t == "(" and i
                         and statement[i-1] not in ("__attribute__", "__declspec")]
                if names and "inline" not in statement:
                    result.extend(names)
                elif not names and statement[0] not in ("enum", "struct", "union"):
                    raise ValueError("unsupported declaration: " + " ".join(statement))
            statement.clear()
        else:
            statement.append(token)
    if braces or parens or statement:
        raise ValueError("unbalanced or unsupported header syntax")
    return result


def check(compiler: list[str], tmp: Path) -> None:
    headers = files(PUBLIC, "*.h")
    sources = [p for p in files(IMPLEMENTATION, "*.c")
               if p.relative_to(ROOT).as_posix() not in PROGRAMS and not p.name.startswith("test_")]
    cmd = compiler + ["-std=c11", "-Wall", "-Wextra", "-Werror", "-O0",
                      "-ffp-contract=off", "-I", str(ROOT)]
    for folder in (*PUBLIC, "runtime/avionics", "runtime/src"):
        cmd += ["-I", str(ROOT / folder)]
    probe = tmp / "link_api.c"
    includes = "".join(f'#include "{h.relative_to(ROOT).as_posix()}"\n' for h in headers)
    probe.write_text(includes, encoding="utf-8")
    preprocessed = subprocess.check_output(cmd + ["-E", str(probe)], cwd=tmp)
    text = project_text(preprocessed.decode("utf-8", "replace"), headers)
    symbols: set[str] = set()
    for header, source in text.items():
        label = header.relative_to(ROOT).as_posix()
        try:
            names = declarations(source)
        except ValueError as exc:
            raise ValueError(f"{label}: {exc}") from exc
        print(f"{label} ({len(names)}):", ", ".join(names) or "no external functions")
        symbols.update(names)
    if not symbols:
        raise ValueError("compiler produced no project prototypes")
    # Retain each relocation even with section garbage collection. GCC and
    # Clang support __typeof__ under -std=c11. No function-pointer casts.
    references = "".join(f"static __typeof__(&{s}) volatile api_{s} = &{s};\n"
                         for s in sorted(symbols))
    checks = "".join(f"    if (!api_{s}) return 1;\n" for s in sorted(symbols))
    probe.write_text(includes + references + "int main(void) {\n" + checks +
                     "    return 0;\n}\n", encoding="utf-8")
    exe = tmp / ("check_api.exe" if os.name == "nt" else "check_api")
    print("Implementations:", ", ".join(p.relative_to(ROOT).as_posix() for p in sources),
          flush=True)
    subprocess.run(cmd + [str(probe), *map(str, sources), "-lm", "-o", str(exe)],
                   cwd=tmp, check=True)
    print(f"PASS: {len(symbols)} external functions, {len(headers)} public headers, "
          f"{len(sources)} implementation files (host link only)")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--zig", default="zig", help="Zig executable (default: zig)")
    group.add_argument("--cc", help="GCC-compatible compiler executable, e.g. gcc")
    args = parser.parse_args()
    executable = shutil.which(args.cc or args.zig)
    if not executable:
        parser.error(f"compiler not found: {args.cc or args.zig}")
    compiler = [str(Path(executable).absolute())]
    if not args.cc:
        compiler.append("cc")
    try:
        with tempfile.TemporaryDirectory(prefix="t6-api-") as path:
            check(compiler, Path(path))
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        print(f"API link check failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
