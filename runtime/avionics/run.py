"""Run the isolated APEX contract and the host-only T10 application test."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
RUNTIME = HERE.parent
ENGINEERING = RUNTIME.parent / "engineering"
CASES = (
    "nominal last_start last_finish zero many overflow negative_release "
    "create start mode clock finish_clock negative first_late early late skip "
    "rewind rewind_wait overrun wait callback report"
).split()


def compile_rejection(cc, extra, marker):
    proc = subprocess.run(
        [*cc, *extra, "-fsyntax-only", str(HERE / "apex10.c")],
        text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=120,
    )
    if proc.returncode == 0 or marker not in proc.stdout:
        raise RuntimeError(f"Missing compile-time rejection {marker}\n{proc.stdout}")
    print(f"PASS rejected build {marker}", flush=True)


def build(cc, root, application):
    exe = root / ("t10_application" if application else "t10_contract")
    if os.name == "nt":
        exe = exe.with_suffix(".exe")
    flags = ["-DT10_APEX_HOST_TEST=1", "-I" + str(HERE)]
    sources = [HERE / "apex10.c", HERE / "host" / "test_contract.c"]
    if application:
        flags.append("-DT10_LINK_APPLICATION=1")
        flags += ["-I" + str(x) for x in (
            RUNTIME / "include", ENGINEERING / "flight", ENGINEERING / "sensors" / "include"
        )]
        sources += sorted((RUNTIME / "src").glob("*.c"))
        for folder in ("flight", "sensors/drivers", "sensors/frontend"):
            sources += sorted((ENGINEERING / folder).glob("*.c"))
    command = [*cc, *flags, *(str(p) for p in sources), "-o", str(exe)]
    if os.name != "nt":
        command.append("-lm")
    subprocess.run(command, check=True, cwd=root, timeout=300)
    return exe


def exercise(exe, scenario):
    result = subprocess.run(
        [str(exe), scenario], cwd=exe.parent, text=True, stdout=subprocess.PIPE,
        check=True, timeout=60,
    )
    if not result.stdout.startswith("PASS " + scenario + " "):
        raise RuntimeError("Unexpected test output " + result.stdout)
    print(result.stdout.strip(), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    compilers = parser.add_mutually_exclusive_group()
    compilers.add_argument("--zig", metavar="PATH", help="Zig executable (zig cc)")
    compilers.add_argument("--cc", metavar="PATH", help="Host C compiler, e.g. clang")
    parser.add_argument("--target", choices=("host", "vxworks653", "integrity178"), default="host")
    parser.add_argument("--contract-only", action="store_true", help="Omit the T10 application test")
    parser.add_argument("--temp-dir", type=Path, help="Existing parent for temporary test files")
    opts = parser.parse_args()
    if opts.target != "host":
        parser.error(f"{opts.target} build refused. No reviewed SDK/BSP, APEX binding, "
                     "partition schedule or target toolchain is supplied.")
    selected = opts.cc or opts.zig or "zig"
    compiler = shutil.which(selected)
    if not compiler:
        parser.error(f"Compiler unavailable: {selected}")
    cc = [str(Path(compiler).resolve())]
    if not opts.cc:
        cc.append("cc")
    cc += ["-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wconversion", "-ffp-contract=off"]
    compile_rejection(cc, [], "T10_APEX_PLATFORM_MAPPING_REQUIRED")
    compile_rejection(cc, ["-DT10_APEX_HOST_TEST=1", "-DT10_APEX_BINDING=1"],
                      "T10_APEX_MIXED_BINDINGS")
    compile_rejection(cc, ['-DT10_APEX_BINDING="host/mock_apex.h"'],
                      "T10_MOCK_FOR_HOST_TEST_ONLY")
    with tempfile.TemporaryDirectory(prefix="t10-apex-", dir=opts.temp_dir) as d:
        root = Path(d).resolve()
        exe = build(cc, root, False)
        for scenario in CASES:
            exercise(exe, scenario)
        if not opts.contract_only:
            exercise(build(cc, root, True), "application")
    frames = 0 if opts.contract_only else 400
    print(f"PASS host build guards=3 contract={len(CASES)} T10_frames={frames} "
          "target_evidence=none")


if __name__ == "__main__":
    main()
