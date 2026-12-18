"""Run the legacy contract and two synthetic APEX tests, or check private project inputs."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import ports11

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
    parser.add_argument("--contract-only", action="store_true", help="Run only the legacy APEX10 contract")
    parser.add_argument("--temp-dir", type=Path, help="Existing parent for temporary test files")
    parser.add_argument("--build", type=Path, help="Reuse the two host CMake fixture executables")
    parser.add_argument("--project", type=Path, help="External private adapter manifest for validation")
    parser.add_argument("--objects", type=Path, help="Explicitly compile objects in a new external directory")
    parser.add_argument("--bench12", action="store_true",
                        help="Include the extended SIL partition with --target and --objects")
    opts = parser.parse_args()
    if opts.target != "host":
        if opts.contract_only or opts.cc or opts.zig or opts.build:
            parser.error("Use --project with target toolchain inputs. Host flags are incompatible.")
        if opts.bench12 and not opts.objects:
            parser.error("--bench12 requires the explicit object-only build with --objects")
        try:
            ports11.external(opts.target, opts.project, opts.objects, opts.bench12)
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            parser.error(str(exc))
        return
    if opts.project or opts.objects or opts.bench12:
        parser.error("Private toolchain options require an explicit --target family")
    selected = opts.cc or opts.zig or "zig"
    compiler = shutil.which(selected)
    if not compiler:
        parser.error(f"Compiler unavailable: {selected}")
    # Keep the driver name for compiler wrappers selected through symlinks.
    # The absolute path remains valid inside the temporary build directory.
    cc = [str(Path(compiler).absolute())]
    if not opts.cc:
        cc.append("cc")
    cc += ["-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wconversion", "-UNDEBUG", "-fno-fast-math", "-ffp-contract=off"]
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
            ports11.matrix(cc, root, opts.build.resolve() if opts.build else None)
    frames = 0 if opts.contract_only else 400
    print(f"PASS host build guards=3 contract={len(CASES)} T10_frames={frames} "
          "target_evidence=none")


if __name__ == "__main__":
    main()
