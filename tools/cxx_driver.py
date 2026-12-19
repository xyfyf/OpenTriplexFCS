# SPDX-License-Identifier: GPL-3.0-or-later
"""Common C++20 driver selection for standalone host checks."""
from __future__ import annotations

import argparse
from pathlib import Path
import re
import shutil


CXX_FLAGS = ("-std=c++20", "-Wall", "-Wextra", "-Werror", "-Wconversion",
             "-Wno-missing-field-initializers", "-fno-exceptions", "-fno-rtti",
             "-UNDEBUG", "-fno-fast-math", "-ffp-contract=off")


def add_compiler_options(parser: argparse.ArgumentParser) -> None:
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--cxx", help="C++20 compiler executable, e.g. g++ or clang++")
    group.add_argument("--cc", help="legacy option, selects the C++ driver for gcc or clang")
    group.add_argument("--zig", default="zig", help="Zig executable (default: zig)")


def cxx_driver(parser: argparse.ArgumentParser, options: argparse.Namespace) -> list[str]:
    name = options.cxx or options.cc or options.zig
    path = Path(name)
    zig = not (options.cxx or options.cc) or path.name.lower() in ("zig", "zig.exe")
    if not zig:
        # Preserve cross prefixes, version suffixes and compiler-selection symlinks.
        drivers = {"cc": "c++", "gcc": "g++", "clang": "clang++"}
        filename = re.sub(r"(^|-)(gcc|clang|cc)(?=(?:-[\d.]+)?(?:\.exe)?$)",
                          lambda m: m[1] + drivers[m[2]], path.name)
        name = str(path.with_name(filename)) if filename != path.name else name
    executable = shutil.which(name)
    if not executable:
        parser.error(f"compiler not found: {name}")
    command = [str(Path(executable).absolute())]
    return command + ["c++"] if zig else command
