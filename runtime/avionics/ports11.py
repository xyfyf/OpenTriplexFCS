"""Host matrix and an optional object-only adapter build with a local toolchain."""
# SPDX-License-Identifier: GPL-3.0-or-later
from __future__ import annotations

from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import abi11
import contracts11
import intake11

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
CXXFLAGS = ("-std=c++20", "-Wall", "-Wextra", "-Werror", "-Wconversion",
            "-Wno-missing-field-initializers", "-fno-exceptions", "-fno-rtti",
            "-fno-fast-math", "-ffp-contract=off")
FAMILIES = {"vxworks653": ("P11_VXWORKS653", 653, 92), "integrity178": ("P11_INTEGRITY178", 178, 93)}
INCLUDE = [HERE, ROOT/"runtime/include", ROOT/"engineering/flight", ROOT/"engineering/sensors/include"]
ADAPTER = [HERE/"apex11.cpp", HERE/"epoch11.cpp", HERE/"launch11.cpp", HERE/"sil11.cpp", HERE/"mission_port11.cpp", HERE/"review11.cpp"]
SOURCES = [*ADAPTER, *(p for folder in ("runtime/src", "engineering/flight",
                                       "engineering/sensors/drivers", "engineering/sensors/frontend")
                        for p in sorted((ROOT/folder).glob("*.cpp")))]
HEADERS = sorted({p for parent in [*INCLUDE, ROOT/"runtime/src"] for p in parent.glob("*.h")} |
                 set((ROOT/"engineering/sensors/frontend").glob("*.inc")))
BENCH_INCLUDE = [ROOT/"hardware"/name for name in ("logic", "sil", "partition")]
BENCH_SOURCES = [ROOT/"hardware"/path for path in ("logic/guard12.cpp", "sil/transport12.cpp",
                 "sil/bench12.cpp", "sil/cases12.cpp", "partition/app12.cpp")]
BENCH_HEADERS = sorted({p for parent in BENCH_INCLUDE for p in parent.glob("*.h")})
ITEMS = {"compiler", "mapping", "sdk_record", "bsp_record", "module_schedule", "hm_table", "memory_map"}


def compile_checks(cc, directory):
    flags = [*cc, *("-I"+str(path) for path in INCLUDE)]
    negative = subprocess.run([*flags, "-DP11_EXTERNAL=1", "-DOTF11_REPLAY_MATH=1",
                               "-fsyntax-only", str(ROOT/"runtime/src/tilt_alloc11.cpp")],
                              capture_output=True, cwd=directory, timeout=120, text=True)
    if not negative.returncode or "OTF11_REPLAY_HOST_ONLY" not in negative.stderr:
        raise RuntimeError("Replay arithmetic must stay out of external compilation")
    for definitions, marker in [
        (["P11_HOST"], "P11_SELECT_ONE_FAMILY"),
        (["P11_HOST", "P11_VXWORKS653", "P11_INTEGRITY178"], "P11_SELECT_ONE_FAMILY"),
        (["P11_VXWORKS653"], "P11_NO_IMPLICIT_FIXTURE"),
        (["P11_EXTERNAL", "P11_HOST", "P11_INTEGRITY178"], "P11_NO_MIXED_BINDINGS")
    ]:
        res = subprocess.run([*flags, *("-D"+key+"=1" for key in definitions),
                              "-fsyntax-only", str(ADAPTER[0])],
                             capture_output=True, cwd=directory, timeout=120, text=True)
        if not res.returncode or marker not in res.stderr:
            raise RuntimeError(f"Expected {marker}: {res.stderr}")


def review_flags(report):
    return [f"-DP11_REVIEW_{key.upper()}={report[key]}" for key in
            ("tick_ns", "priority", "stack_units", "stack_unit_bytes", "hm_code", "state_bytes",
             "major_ns", "phase_ns", "clock_error_ns", *intake11.WIDTHS)]


def fixture_checks(cc, directory, family, selector):
    cfg = dict(target=family, board="test", review_id="test")
    proposed = contracts11.validate(contracts11.synthetic(family), cfg)
    width = 4 if family == "vxworks653" else 2
    proposed.update(process_id_bytes=width, port_id_bytes=width, message_size_bytes=4,
                    name_bytes=32 if width == 4 else 24)
    flags = [*cc, "-DP11_HOST=1", "-D"+selector+"=1", *("-I"+str(p) for p in INCLUDE)]
    # The extended partition must account for its larger double buffer.
    bench_flags = [*flags, "-DP11_ENABLE_BENCH12=1", *("-I"+str(p) for p in BENCH_INCLUDE)]
    for fits in (True, False):
        report = proposed if fits else dict(proposed, state_bytes=32768)
        res = subprocess.run([*bench_flags, *review_flags(report), "-c", str(HERE/"review11.cpp"),
                              "-o", str(directory/(family+"-bench-review.o"))],
                             capture_output=True, text=True, cwd=directory, timeout=120)
        if fits and res.returncode:
            raise RuntimeError(res.stderr)
        if not fits and (not res.returncode or "P11_REVIEW_STATE_BYTES" not in res.stderr):
            raise RuntimeError("Expected double-buffer size rejection")
    for src in [HERE/"launch11.cpp", *BENCH_SOURCES]:
        subprocess.run([*bench_flags, *review_flags(proposed), "-c", str(src),
                        "-o", str(directory/(family+"-bench-"+src.stem+".o"))],
                       check=True, cwd=directory, timeout=120)
    print(f"PASS {family} checked bench startup, C++ objects and undersized image rejection (host only)")
    for item in (None, "tick_ns", "priority", "stack_units", "stack_unit_bytes", "hm_code",
                 "state_bytes", *intake11.WIDTHS):
        report = proposed.copy()
        if item is not None:
            report[item] = 1 if item == "state_bytes" else report[item]+1
        res = subprocess.run([*flags, *review_flags(report), "-c", str(HERE/"review11.cpp"),
                              "-o", str(directory/(family+"-review.o"))],
                             capture_output=True, text=True, cwd=directory, timeout=120)
        if item is None and res.returncode:
            raise RuntimeError(res.stderr)
        if item and (not res.returncode or "P11_REVIEW_"+item.upper() not in res.stderr):
            raise RuntimeError(f"Missing {family} rejection: {item}")
    for field, marker in (("STACK_UNITS", "P11_STACK_FIELD_RANGE"),
                          ("PRIORITY", "P11_PRIORITY_FIELD_RANGE"), ("HM_CODE", "P11_ERROR_CODE_RANGE")):
        # Keep the expected constants equal, change only field representability.
        test = directory / (family+"-narrow.cpp")
        test.write_text(f'#include "link11.h"\n#include "binding11.h"\n'
                        f'#undef P11_{field}\n#define P11_{field} 4294967296LL\n'
                        '#include "review11.cpp"\n', encoding="ascii")
        report = dict(proposed)
        report[field.lower()] = 2**32
        result = subprocess.run([*flags, *review_flags(report), "-fsyntax-only", str(test)],
                                capture_output=True, text=True, cwd=directory, timeout=120)
        if not result.returncode or marker not in result.stderr:
            raise RuntimeError(f"Missing range rejection: {marker}")
    print(f"PASS {family} host review: positive=1 negative=13")
    # Host reference is the 64-bit C layout, never a default for external projects.
    layout = abi11.validate(abi11.synthetic(family), proposed)
    src = directory / (family+"-abi.cpp")
    trials = 0
    for item in (None, *abi11.STRUCTS):
        for change in (("size", "alignment", "offset", "width") if item else ("ok",)):
            data = abi11.synthetic(family)
            if item:
                if change in ("offset", "width"):
                    member = next(iter(data[item]["members"].values()))
                    member[int(change == "width")] += 1
                else:
                    data[item][change] += 1
            src.write_text(abi11.unit(data), encoding="ascii", newline="\n")
            result = subprocess.run([*flags, "-c", str(src), "-o", str(directory/(family+"-abi.o"))],
                                    capture_output=True, text=True, cwd=directory, timeout=120)
            if not item and (result.returncode or layout != data):
                raise RuntimeError(result.stderr)
            if item and (not result.returncode or "P11_ABI_"+item not in result.stderr):
                raise RuntimeError(f"Missing {family} {item} rejection: {change}")
            trials += int(bool(item))
    print(f"PASS {family} 64-bit fixture layout: 32 assertions, positive=1 negative={trials}")
    # Inject a bad declaration after the host declarations, at the local mapping boundary.
    unit = directory/(family+"-signature.cpp")
    for service in [*intake11.SERVICES, "ENTRY_POINT"]:
        if service == "ENTRY_POINT":
            replacement = ("typedef struct {void (*ENTRY_POINT)(int);} BadProcess;\n"
                           "#define PROCESS_ATTRIBUTE_TYPE BadProcess\n"
                           "void bad_create(BadProcess *,PROCESS_ID_TYPE *,RETURN_CODE_TYPE *);\n"
                           "#define CREATE_PROCESS bad_create\n")
        else:
            replacement = "void bad_service(double *);\n#define "+service+" bad_service\n"
        unit.write_text('#include "host/fixture11.h"\n'+replacement+'#include "services11.h"\n',
                        encoding="ascii", newline="\n")
        bad = subprocess.run([*flags, "-fsyntax-only", str(unit)], cwd=directory,
                             capture_output=True, text=True, timeout=120)
        if not bad.returncode or "P11_SIGNATURE_"+service not in bad.stderr:
            raise RuntimeError(f"Missing {family} signature rejection {service}: {bad.stderr}")
    print(f"PASS {family} 12 service signatures and entry point: negative=13")
    for field, value in (("major_ns", 99000000), ("phase_ns", 1501000), ("clock_error_ns", 10001),
                         ("phase_ns", 500000)):
        reject = value != 500000
        result = subprocess.run([*flags, *review_flags({**proposed, field: value}),
                                 "-c", str(HERE/"launch11.cpp"), "-o", str(directory/(family+"-launch.o"))],
                                capture_output=True, cwd=directory, text=True, timeout=120)
        if bool(result.returncode) != reject or (reject and "P11_REVIEW_"+field.upper() not in result.stderr):
            raise RuntimeError(f"Unexpected schedule check {family} {field}: {result.stderr}")
    print(f"PASS {family} schedule constants: positive=1 negative=3")
    return review_flags(proposed)


def matrix(cc, directory, build=None):
    compile_checks(cc, directory)
    signatures = {}
    for family, (selector, key, count) in FAMILIES.items():
        checked = fixture_checks(cc, directory, family, selector)
        exe = (build or directory) / ("host_"+family+(".exe" if os.name == "nt" else ""))
        if not build:
            subprocess.run([*cc, *checked, "-DP11_HOST=1", "-D"+selector+"=1",
                            *("-I"+str(p) for p in INCLUDE),
                            *map(str, SOURCES), str(HERE/"host/test_partition11.cpp"), str(HERE/"host/stats11.cpp"),
                            str(HERE/"host/trajectory11.cpp"),
                            "-lm", "-o", str(exe)], cwd=directory, check=True, timeout=300)
        cases = subprocess.check_output([exe, "--cases"], text=True, timeout=10).splitlines()
        if len(set(cases)) != count or len(cases) != count or not {
                "old_image", "last_start", "clock_empty_start", "clock_empty_prepare",
                "clock_empty_finish", "clock_empty_read", "empty_write_rc", "warm", "cold", "finish_slow", "recursive", "tilt", "tilt_air", "tilt_late",
                "tilt_checked", "tilt_checked_pre", "tilt_checked_post"} <= set(cases):
            raise RuntimeError(f"Incomplete {family} matrix")
        total = 0
        for name in cases:
            line = subprocess.check_output([exe, name], cwd=directory, text=True, timeout=30)
            if not line.startswith(f"PASS {name} fixture={key} "):
                raise RuntimeError(f"Wrong profile or result: {line}")
            total += int(line.split("committed=")[1].split()[0])
            if name.startswith("tilt") or name in ("cold", "warm"):
                actual = line.strip().split("signature=")[1]
                if signatures.setdefault(name, actual) != actual:
                    raise RuntimeError(f"Committed diagnostics disagree between host profiles: {name}")
        print(f"PASS {family} synthetic ABI trials={count} committed={total} SDK=absent")
    print(f"PASS cross-fixture committed diagnostic sequence checks={len(signatures)}")


def outside(path):
    path = Path(path).resolve()
    if path.is_relative_to(ROOT):
        raise ValueError("Keep private project inputs and build products outside the checkout.")
    return path


def digest(path):
    h = sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1048576), b""):
            h.update(block)
    return h.hexdigest()


def project(target, manifest):
    if target not in FAMILIES or not manifest:
        raise ValueError(f"{target} needs --project with an external SDK/BSP mapping and pinned records")
    manifest = outside(manifest)
    cfg = contracts11.read(manifest)
    if not isinstance(cfg, dict) or cfg.get("target") != target or cfg.get("format") != "P11-1":
        raise ValueError("Project format or target mismatch")
    identifiers = {"sdk_version", "bsp_version", "board", "processor", "toolchain_version", "review_id"}
    contracts11.exact(cfg, identifiers | {"format", "target", "inputs", "flags"}, "project fields")
    for key in identifiers:
        if not contracts11.label(cfg.get(key)):
            raise ValueError("Missing project identity: "+key)
    if not isinstance(cfg.get("inputs"), dict) or set(cfg["inputs"]) != ITEMS:
        raise ValueError("Require SHA-256 records for "+", ".join(sorted(ITEMS)))
    files = {}
    for key, item in cfg["inputs"].items():
        if not isinstance(item, dict) or set(item) != {"path", "sha256"} or not isinstance(item.get("path"), str):
            raise ValueError("Missing input path for "+key)
        path = outside(manifest.parent/item["path"])
        if not path.is_file() or not path.stat().st_size or digest(path) != item.get("sha256"):
            raise ValueError("Missing or unpinned input: "+key)
        files[key] = path
    identity = {(p.stat().st_dev, p.stat().st_ino) for p in files.values()}
    if len(identity) != len(ITEMS) or files["mapping"].name != "p11_project.h":
        raise ValueError("Need distinct controlled files and p11_project.h")
    if files["compiler"].suffix.lower() in {".cmd", ".bat", ".ps1"}:
        raise ValueError("Use an executable compiler driver")
    if not isinstance(cfg.get("flags"), list) or not all(
            isinstance(item, str) and item and item.isprintable() and "P11_" not in item and "OTF11_REPLAY_MATH" not in item
            and not item.startswith(("@", "-o", "-include", "-imacros", "-E", "-S", "-Xclang"))
            and item not in ("-c", "-fsyntax-only", "-ffast-math", "-Ofast", "-DNDEBUG")
            for item in cfg["flags"]):
        raise ValueError("Expected compiler flags without overrides of the binding selection")
    report = contracts11.validate({key: contracts11.read(files[key]) for key in contracts11.KEYS}, cfg)
    intake11.check({key: contracts11.read(files[key]) for key in intake11.KEYS}, cfg, report)
    return cfg, files, report


def external(target, manifest, objects, bench12=False):
    """Do not execute anything until explicitly given a new --objects folder."""
    cfg, files, report = project(target, manifest)
    manifest_hash = digest(Path(manifest))
    if objects is None:
        print(f"{target}: input hashes and normalized records agree. "
              f"releases={report['releases']}. No toolchain run. No target evidence.")
        return
    dest = outside(objects)
    dest.mkdir(parents=True, exist_ok=False)
    selector = FAMILIES[target][0]
    compiler = [str(files["compiler"]), "-I"+str(files["mapping"].parent), *cfg["flags"], *CXXFLAGS,
                "-DP11_EXTERNAL=1", "-D"+selector+"=1", *review_flags(report), *("-I"+str(p) for p in INCLUDE)]
    sources = list(SOURCES)
    headers = list(HEADERS)
    if bench12:
        compiler.extend(["-DP11_ENABLE_BENCH12=1", *("-I"+str(p) for p in BENCH_INCLUDE)])
        sources.extend(BENCH_SOURCES)
        headers.extend(BENCH_HEADERS)
    records = []
    probe = dest/"abi-review.cpp"
    probe.write_text(abi11.unit(report["layout"]), encoding="ascii", newline="\n")
    original = {src: digest(src) for src in [probe, *sources, *headers]}
    for index, source in enumerate([probe, *sources]):
        obj = dest / f"{index:02d}-{source.stem}.o"
        subprocess.run([*compiler, "-c", str(source), "-o", str(obj)], cwd=dest, check=True, timeout=300)
        if not obj.is_file() or not obj.stat().st_size:
            raise ValueError("No object for "+source.name)
        relative = source.name if source == probe else source.relative_to(ROOT).as_posix()
        records.append({"source": relative, "source_sha256": digest(source),
                        "object": obj.name, "object_sha256": digest(obj)})
    if project(target, manifest) != (cfg, files, report) or digest(Path(manifest)) != manifest_hash:
        raise ValueError("Integration inputs changed during compilation")
    if any(original[path] != digest(path) for path in original):
        raise ValueError("Source or project header changed during compilation")
    for item in records:
        if digest(dest/item["object"]) != item["object_sha256"]:
            raise ValueError("Object changed during compilation")
    result = {"target": target, "manifest_sha256": manifest_hash, "objects": records,
              "bench12": bool(bench12),
              "project_headers": {p.relative_to(ROOT).as_posix(): original[p] for p in headers},
              "transitive_sdk_headers": "NOT_VERIFIED",
              "status": "OBJECTS_ONLY", "review": report, "link": "NOT_RUN", "sdk_authenticity": "UNVERIFIED",
              "partition_generation": "NOT_RUN", "hardware": "NOT_RUN"}
    (dest/"object-receipt.json").write_text(json.dumps(result, indent=2)+"\n", encoding="utf8")
    print(f"{target}: compiled {len(records)} objects. No link, partition, deployment or target test.")
