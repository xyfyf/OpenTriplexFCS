# SPDX-License-Identifier: GPL-3.0-or-later
"""Check local record layout before opening data or starting a verifier."""
from pathlib import Path
import re
import stat


LIMITS = {
    "scenario.json": 131072,
    "receipt.json": 1048576,
    "summary.csv": 32 * 1024 * 1024,
    "trace.jsonl": 27600 * 32768,
}
FILES = tuple(LIMITS)


def _check(path, directory):
    # is_file()/is_dir() follow links. On Windows, junctions and other
    # reparse points can also look like ordinary directories or files.
    info = path.lstat()
    kind = stat.S_ISDIR if directory else stat.S_ISREG
    if (not kind(info.st_mode) or
            getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT):
        raise ValueError("unsafe record path")
    return info


def _directory(folder):
    # Walk from the anchor. Resolving first would hide directory links.
    folder = Path(folder).absolute()
    for parent in reversed(folder.parents):
        _check(parent, True)
    _check(folder, True)
    return folder


def _files(folder, names):
    snapshot = []
    for name in names:
        if name not in LIMITS:
            raise ValueError("unknown record file")
        info = _check(folder / name, False)
        if info.st_size > LIMITS[name]:
            raise ValueError("oversized record file")
        snapshot.append((name, info.st_dev, info.st_ino, info.st_size,
                         info.st_mtime_ns, info.st_ctime_ns))
    return tuple(snapshot)


def validate_case(folder, files=FILES):
    """Check one user-selected folder and only the files this reader needs."""
    return _files(_directory(folder), files)


def validate_run(run, names):
    """Return a change detector for the selected local records.

    Use the original path before resolve(). This catches ordinary concurrent
    edits. It does not lock the filesystem or authenticate the producer.
    """
    root = _directory(run)
    snapshot = []
    for name in names:
        if not isinstance(name, str) or not re.fullmatch(r"[a-z0-9][a-z0-9-]{0,47}", name):
            raise ValueError("invalid record ID")
        folder = root / name
        _check(folder, True)
        snapshot.append((name, _files(folder, FILES)))
    return tuple(snapshot)
