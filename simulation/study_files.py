# SPDX-License-Identifier: GPL-3.0-or-later
"""Bounded, link-free source and output checks shared by simulation sweeps."""
import os
from pathlib import Path
import stat

import records


def require(condition, message):
    if not condition:
        raise ValueError(message)


def outside(destination):
    """Inspect the original spelling before resolving any junction or symlink."""
    target = destination.absolute()
    for parent in (target, *target.parents):
        try:
            parent.lstat()
        except FileNotFoundError:
            continue
        records.validate_case(parent, ())
        break
    require(not destination.resolve().is_relative_to(Path(__file__).resolve().parents[1]),
            "keep evidence outside the repository")


def read_local(path, limit):
    """Read only the bounded regular file checked under its original path."""
    records.validate_case(path.parent, ())
    info = path.lstat()
    require(stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and
            not getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT,
            "unsafe study file")
    require(info.st_size <= limit, "oversized study file")
    with path.open("rb") as source:
        require(os.path.samestat(info, os.fstat(source.fileno())), "study file replaced")
        data = source.read(info.st_size + 1)
    require(len(data) == info.st_size, "study file size changed")
    return data


def exact_selection(folder, names):
    records.validate_case(folder, ())
    missing = set(names)
    with os.scandir(folder) as entries:
        for entry in entries:
            require(entry.name in missing, "wrong study selection or case set")
            missing.remove(entry.name)
    require(not missing, "wrong study selection or case set")


def check_inputs(sources, inputs):
    exact_selection(sources, (name + ".json" for name in inputs))
    for name, raw in inputs.items():
        require(read_local(sources / (name + ".json"), records.LIMITS["scenario.json"]) == raw,
                "changed study input")


def check_runs(runs, inputs):
    exact_selection(runs, inputs)
    snapshot = records.validate_run(runs, inputs)
    require(all((runs / name / file).lstat().st_nlink == 1
                for name in inputs for file in records.FILES), "linked study evidence")
    return snapshot
