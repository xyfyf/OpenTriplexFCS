# SPDX-License-Identifier: GPL-3.0-or-later
"""Compare RTL and generic synthesis against C++20, and check clock-local invariants."""
import argparse
import hashlib
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT / "guard12.v"
BENCH = ROOT / "compare12.v"


def check(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def verify(dest, cxx):
    check(not dest.resolve().is_relative_to(ROOT.parents[1]), "Use an external directory")
    dest.mkdir(parents=True, exist_ok=False)

    def run(*args, output=None, allow_failure=False):
        return subprocess.run(args, check=not allow_failure, stdout=output, cwd=dest,
                              stderr=subprocess.STDOUT if output else None, timeout=120)

    def yosys(name, commands, marker):
        log = name + ".log"
        run("yosys", "-Q", "-T", "-q", "-l", log, "-p", commands)
        text = (dest / log).read_text(encoding="utf8")
        check(marker in text, (name, "no evidence of proof or synthesis"))
        print(name, marker)

    run(cxx, "-std=c++20", "-O2", "-Wall", "-Wextra", "-Werror", "-Wconversion", "-UNDEBUG",
        "-Wno-missing-field-initializers", "-fno-exceptions", "-fno-rtti", "-fno-fast-math", "-ffp-contract=off",
        "-I", ROOT, ROOT / "guard12.cpp", ROOT.parent / "test/test_guard12.cpp", "-o", "model")
    with (dest / "vectors.txt").open("xb") as out:
        subprocess.run(["./model", "--vectors"], cwd=dest, check=True, stdout=out, timeout=45)
    vectors = (dest / "vectors.txt").read_bytes()
    count = len(vectors.splitlines())
    check(count == 269917, count)
    print("Reference vectors", count, hashlib.sha256(vectors).hexdigest())
    (dest / "guard12.v").write_bytes(SOURCE.read_bytes())
    yosys("synthesis", "read_verilog guard12.v; synth -top ot12_carrier -noabc; "
          "check -assert; stat; write_verilog -noattr gate.v", "Found and reported 0 problems")
    for source, tag in (("guard12.v", "rtl"), ("gate.v", "synthesized")):
        run("iverilog", "-g2012", "-s", "compare12", "-o", "compare", source, BENCH)
        with (dest / (tag + ".log")).open("xb") as out:
            run("vvp", "compare", output=out)
        results = (dest / (tag + ".log")).read_text(encoding="utf8")
        check(f"guard comparisons {count}" in results, results[:1200])
        print(tag, count, "matched")

    # Temporal claims are deliberately local to each sampled input domain.
    # No simultaneous-clock constraint is used to claim CDC correctness.
    for module in ("ot12_frame", "ot12_window", "ot12_carrier"):
        prefix = ("read_verilog -formal guard12.v; prep -flatten -top " + module +
                  "; async2sync; dffunmap; opt_clean; ")
        if module != "ot12_carrier":
            yosys(module + "_bounded", prefix + "sat -seq 107 -set-init-zero -prove-asserts -verify",
                  "SAT proof finished - no model found: SUCCESS!")
            yosys(module + "_induct", prefix +
                  "sat -seq 2 -tempinduct -maxsteps 20 -set-init-zero -prove-asserts -verify",
                  "Induction step proven: SUCCESS!")
        else:
            yosys("combinational", prefix + "sat -seq 1 -prove-asserts -verify",
                  "SAT proof finished - no model found: SUCCESS!")
    # Prove the checker will reject one specific gate fault.
    error = SOURCE.read_text(encoding="utf8").replace("qual && pins[7], qual && pins[6]",
                                                     "qual && pins[6], qual && pins[6]")
    check(error != SOURCE.read_text(encoding="utf8"), "fault injection not applied")
    (dest / "wrong.v").write_text(error, encoding="utf8")
    run("iverilog", "-g2012", "-s", "compare12", "-o", "wrong", "wrong.v", BENCH)
    with (dest / "wrong.log").open("xb") as out:
        rc = run("vvp", "wrong", output=out, allow_failure=True).returncode
    check(rc and "reference" in (dest / "wrong.log").read_text(encoding="utf8"), "undetected path error")
    print("Injected B request miswire rejected")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--cxx", "--cc", default="g++", help="C++20 compiler driver")
    opts = parser.parse_args()
    verify(opts.directory, opts.cxx)
