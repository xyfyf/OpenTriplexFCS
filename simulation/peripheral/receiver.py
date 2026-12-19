# SPDX-License-Identifier: GPL-3.0-or-later
"""Build and exercise the distributed OT12 receiver on a big-endian ARM instruction model."""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from receiver_cases import COPY, FIELDS, POLICIES, REPORT, scenarios
from receiver_trace import TraceError, replay_trace
from replay import ARM_FLAGS, CXX_FLAGS, HERE, RAM, REGION, ROM, digest


ROOT = HERE.parents[1]
SOURCES = ("simulation/peripheral/receiver_task.cpp", "simulation/distributed/receiver.cpp",
           "hardware/sil/transport12.cpp", "runtime/src/vote11.cpp", "runtime/src/publication11.cpp")
HEADERS = ("simulation/distributed/nodes.h", "hardware/logic/guard12.h", "hardware/sil/transport12.h",
           "runtime/src/tilt_internal.h", "runtime/src/replay_math11.h",
           *("runtime/include/" + h + ".h" for h in
             ("control10", "drift11", "flight11", "guards10", "mission11", "observe10",
              "tilt11", "vertical11", "vote11")),
           *("engineering/sensors/include/" + h + ".h" for h in ("fcc", "nav15", "sensors")))
SCRIPT = "simulation/peripheral/virtual.ld"
HOST = ("simulation/peripheral/receiver.py", "simulation/peripheral/receiver_cases.py",
        "simulation/peripheral/receiver_trace.py", "simulation/records.py",
        "simulation/distributed/run.py", "simulation/distributed/audit.py",
        "simulation/distributed/descent_check.py", "simulation/distributed/rate_check.py",
        "simulation/peripheral/replay.py", "simulation/peripheral/model.py",
        "simulation/distributed/ballot.py", "simulation/distributed/profile13.py")
LIBM = ("musl/src/math/fabs.c", "musl/src/math/fmax.c")


def arm_commands(name, sources, math_files, math_options=()):
    """Compile project units as C++20, then link with Zig's bundled C math."""
    common = ["-ffunction-sections", "-fdata-sections", "-fno-inline-functions",
              "-idirafter", "@libc/include/arm-linux-musl", "-idirafter", "@libc/include/generic-musl"]
    includes = ["-Isimulation/distributed", "-Ihardware/logic", "-Ihardware/sil",
                "-Iruntime/include", "-Iruntime/src", "-Iengineering/sensors/include"]
    objects = [f"unit{i}.o" for i in range(len(sources))]
    commands = [[*CXX_FLAGS, *common, *includes, "-c", source, "-o", obj]
                for source, obj in zip(sources, objects)]
    # musl uses C-specific headers and narrowing conversions. Keep its
    # compiler mode and diagnostics separate from all project sources.
    commands.append(["cc", *ARM_FLAGS, "-std=c11", *common, *math_options,
                     *objects, *("@libc/" + f for f in math_files),
                     "-Wl,--gc-sections", "-Wl,--build-id=none", "-Wl,-e,start",
                     "-T", SCRIPT, "-o", name + ".elf"])
    return commands


COMMANDS = arm_commands("receiver", SOURCES, LIBM)
FUNCTIONS = ("d13_open", "d13_decide", "n12_receive", "n12_crc32c", "m11_pick", "n12_decide")
STOP = ROM + REGION - 4
STACK = RAM + REGION
CAP = 1_000_000


class ReplayError(Exception):
    pass


def check(valid, message):
    if not valid:
        raise ReplayError(message)


def image(path):
    from elftools.elf.elffile import ELFFile

    with path.open("rb") as stream:
        elf = ELFFile(stream)
        check(elf["e_machine"] == "EM_ARM" and elf.elfclass == 32 and not elf.little_endian,
              "expected big-endian ARM ELF32")
        symbols = {s.name: s for s in elf.get_section_by_name(".symtab").iter_symbols()}
        addr = {n: s["st_value"] for n, s in symbols.items()}
        text = elf.get_section_by_name(".text")
        end = ROM + text["sh_size"]
        check(elf["e_entry"] == addr["start"] == text["sh_addr"] == ROM < end <= STOP,
              "receiver code layout")
        check(addr["bss_begin"] == RAM and addr["bss_end"] <= STACK - 8192
              and addr["stack_top"] == STACK, "receiver stack layout")
        for name in FUNCTIONS:
            check(symbols[name]["st_info"]["type"] == "STT_FUNC" and ROM <= addr[name] < end
                  and addr[name] % 4 == 0, "missing ARM entry " + name)
        for name, size in (("inbox", 24 * COPY.size), ("report", REPORT.size)):
            check(symbols[name]["st_size"] == size and RAM <= addr[name] <= addr["bss_end"] - size,
                  "receiver buffer " + name)
        return text.data(), addr


def build(zig, libc, folder):
    for name in (*SOURCES, *HEADERS, SCRIPT):
        target = folder / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / name, target)
    for command in COMMANDS:
        flags = [arg.replace("@libc", str(libc)) for arg in command]
        subprocess.run([zig, *flags], cwd=folder, capture_output=True, check=True, timeout=120)
    elf = folder / "receiver.elf"
    return image(elf), digest(elf)


class Receiver:
    def __init__(self, program):
        from unicorn import (Uc, UC_ARCH_ARM, UC_HOOK_CODE, UC_MODE_ARM, UC_MODE_BIG_ENDIAN,
                             UC_PROT_EXEC, UC_PROT_READ, UC_PROT_WRITE)
        from unicorn import arm_const as arm

        code, self.addr = program
        cpu = self.cpu = Uc(UC_ARCH_ARM, UC_MODE_ARM | UC_MODE_BIG_ENDIAN)
        cpu.ctl_set_cpu_model(arm.UC_CPU_ARM_CORTEX_R5F)
        cpu.mem_map(ROM, REGION, UC_PROT_READ | UC_PROT_EXEC)
        cpu.mem_map(RAM, REGION, UC_PROT_READ | UC_PROT_WRITE)
        cpu.mem_write(ROM, code)
        cpu.mem_write(RAM, b"\xa5" * REGION)
        # The R5F profile provides VFPv3-D16. Grant CP10/11 and enable VFP.
        cpu.reg_write(arm.UC_ARM_REG_C1_C0_2, 0xf00000)
        cpu.reg_write(arm.UC_ARM_REG_FPEXC, 1 << 30)
        calls = self.calls = Counter()

        def count(core, pc, size, function):
            calls[function] += 1

        for name in FUNCTIONS:
            pc = self.addr[name]
            cpu.hook_add(UC_HOOK_CODE, count, name, pc, pc)

    def decide(self, frame, index, limited, policy):
        from unicorn import arm_const as arm

        cpu = self.cpu
        count, excess = divmod(len(frame.batch), COPY.size)
        check(count <= 24 and not excess, "invalid OT12 batch size")
        if count:
            cpu.mem_write(self.addr["inbox"], frame.batch)
        cpu.mem_write(self.addr["report"], b"\xa5" * REPORT.size)
        args = (frame.k, count, index, 2 * POLICIES.index(policy) + int(limited))
        for i, word in enumerate(args):
            cpu.reg_write(getattr(arm, f"UC_ARM_REG_R{i}"), word)
        cpu.reg_write(arm.UC_ARM_REG_SP, STACK)
        cpu.reg_write(arm.UC_ARM_REG_LR, STOP)
        self.calls.clear()
        cpu.emu_start(ROM, STOP, count=CAP)
        check(cpu.reg_read(arm.UC_ARM_REG_PC) == STOP and cpu.reg_read(arm.UC_ARM_REG_SP) == STACK,
              "instruction cap or invalid ARM return")
        check(cpu.reg_read(arm.UC_ARM_REG_R0) == 1, "failed receiver call")
        raw = cpu.mem_read(self.addr["report"], REPORT.size)
        return validate(frame, raw, self.calls)


def validate(frame, raw, calls):
    copies = len(frame.batch) // COPY.size
    check(calls["d13_open"] == int(frame.k == 0) and calls["d13_decide"] == calls["n12_decide"] == 1
          and calls["n12_receive"] == calls["n12_crc32c"] == copies + frame.reinspected
          and calls["m11_pick"] >= 1, "missing or unexpected receiver calls")
    expected = frame.expected
    if raw != REPORT.pack(*expected[:13], frame.k + 1, *expected[13:]):
        raise ReplayError(f"decision mismatch at frame {frame.k}")
    words = REPORT.unpack(raw)
    return dict(frame=frame.k, copies=copies, batch_sha256=hashlib.sha256(frame.batch).hexdigest(),
                calls=dict(calls), **dict(zip(FIELDS, words[:13] + words[14:])))


def campaign(program):
    records = []
    for case in scenarios():
        receiver = Receiver(program)
        decisions = [receiver.decide(frame, case.index, case.limited, case.policy) for frame in case.frames]
        records.append(dict(case=case.name, index=case.index, policy=case.policy,
                            limited=case.limited, decisions=decisions))
    return records


class Options(argparse.ArgumentParser):
    def error(self, message):
        self.exit(2, "Use receiver.py [--zig EXECUTABLE] [--out NEW_DIRECTORY] [--trace CASE_DIRECTORY]\n")


def main():
    parser = Options(prog="receiver.py", description=__doc__)
    parser.add_argument("--zig", default="zig", help="Zig executable")
    parser.add_argument("--out", type=Path, help="new directory outside the checkout")
    parser.add_argument("--trace", type=Path, help="also check a strict distributed endpoint run")
    options = parser.parse_args()
    try:
        import elftools
        import unicorn
        executable = shutil.which(options.zig)
        check(executable is not None, "missing compiler")
        zig = str(Path(executable).resolve())
        if options.trace:
            folder = options.trace.resolve(strict=True)
            check(not Path(zig).is_relative_to(folder)
                  and not (options.out and options.out.resolve().is_relative_to(folder)),
                  "keep compiler and output outside the trace")
        env = json.loads(subprocess.check_output([zig, "env"], stderr=subprocess.PIPE, timeout=15))
        check((env["version"], unicorn.__version__, elftools.__version__) == ("0.13.0", "2.1.4", "0.33"),
              "unreviewed tool versions")
        libc = Path(env["lib_dir"]).resolve() / "libc"
        if options.trace:
            check(not libc.is_relative_to(folder), "keep compiler libraries outside the trace")
        check(not Path(tempfile.gettempdir()).resolve().is_relative_to(ROOT),
              "use a temporary directory outside this checkout")
        if options.out:
            check(not options.out.resolve().is_relative_to(ROOT) and not options.out.exists(),
                  "use a new output directory outside this checkout")
        inputs = {n: ROOT / n for n in (*SOURCES, *HEADERS, SCRIPT, *HOST)}
        inputs.update({"@libc/" + n: libc / n for n in LIBM})
        hashes = {name: digest(path) for name, path in inputs.items()}
        with tempfile.TemporaryDirectory(prefix="ot12-receiver-") as tmp:
            program, elf_hash = build(zig, libc, Path(tmp))
            records = campaign(program)
            trace = replay_trace(options.trace, lambda: Receiver(program)) if options.trace else None
        check(all(digest(path) == hashes[n] for n, path in inputs.items()), "sources changed during replay")
        if options.out:
            receipt = dict(schema="opentriplex-receiver-instructions-1", layer="synthetic-instruction",
                           cpu="Cortex-R5F", zig=env["version"], unicorn=unicorn.__version__,
                           pyelftools=elftools.__version__, flags=COMMANDS[-1], commands=COMMANDS,
                           source_sha256=hashes,
                           elf_sha256=elf_hash, text_sha256=hashlib.sha256(program[0]).hexdigest(),
                           instruction_cap=CAP, records=records)
            if trace:
                receipt["trace"] = trace
            options.out.mkdir(parents=True, exist_ok=False)
            with (options.out / "receipt.json").open("x", encoding="utf-8", newline="\n") as output:
                json.dump(receipt, output, indent=2, allow_nan=False)
                output.write("\n")
        for case in records:
            print("PASS", case["case"], "frames", len(case["decisions"]),
                  "copies", sum(d["copies"] for d in case["decisions"]))
        if trace:
            print("PASS trace", trace["frames"], "frames, 10 endpoints,",
                  trace["limited_commands"], "limited commands")
        return 0
    except ImportError:
        print("Receiver replay requires Unicorn 2.1.4 and pyelftools 0.33.", file=sys.stderr)
    except Exception as error:
        print("Receiver replay failed.", str(error) if isinstance(error, (ReplayError, TraceError))
              else type(error).__name__, file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
