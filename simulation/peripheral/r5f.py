# SPDX-License-Identifier: GPL-3.0-or-later
"""Build bounded, big-endian ARM test images from local sources and run a lane."""

import argparse
from collections import Counter
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from receiver_trace import file_hash
from receiver import CAP, HEADERS, ROOT, SCRIPT, STACK, STOP, check
from replay import RAM, REGION, ROM, digest


FLAGS = ["cc", "-target", "armeb-freestanding-eabi", "-mcpu=cortex_r5", "-marm",
         "-std=c11", "-O2", "-g0", "-Werror", "-Wall", "-Wextra", "-ffreestanding",
         "-fno-builtin", "-fno-lto", "-fno-stack-protector", "-nostdlib", "-ffunction-sections",
         "-fdata-sections", "-ffp-contract=off", "-fno-fast-math", "-fno-inline-functions",
         "-Isimulation/distributed", "-Ihardware/logic", "-Ihardware/sil", "-Iruntime/include",
         "-Iruntime/src", "-Iengineering/sensors/include",
         "-idirafter", "@libc/include/arm-linux-musl", "-idirafter", "@libc/include/generic-musl"]


@dataclass(frozen=True)
class Target:
    name: str
    schema: str
    sources: tuple
    tools: tuple
    math_files: tuple
    functions: tuple
    commands: list
    input_size: int
    output_size: int


def image(spec, path):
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
              "ARM code layout")
        check(addr["bss_begin"] == RAM and addr["bss_end"] <= STACK - 8192
              and addr["stack_top"] == STACK, "ARM stack layout")
        for name in spec.functions:
            check(symbols[name]["st_info"]["type"] == "STT_FUNC" and ROM <= addr[name] < end
                  and addr[name] % 4 == 0, "missing ARM entry " + name)
        for name, size in (("stimulus", spec.input_size), ("report", spec.output_size)):
            check(symbols[name]["st_size"] == size and RAM <= addr[name] <= addr["bss_end"] - size,
                  "ARM buffer " + name)
        return text.data(), addr


def build(spec, zig, libc, folder):
    for name in (*spec.sources, *HEADERS, SCRIPT):
        target = folder / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / name, target)
    environment = dict(os.environ, ZIG_LOCAL_CACHE_DIR=str(folder / "cache"))
    for flags in spec.commands:
        args = [arg.replace("@libc", str(libc)) for arg in flags]
        subprocess.run([zig, *args], cwd=folder, env=environment, stdin=subprocess.DEVNULL,
                       capture_output=True, check=True, timeout=120)
    elf = folder / f"{spec.name}.elf"
    return image(spec, elf), digest(elf)


class Machine:
    """One persistent CPU with counted entries and fixed-size mailboxes."""
    def __init__(self, spec, program):
        self.spec = spec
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
        cpu.reg_write(arm.UC_ARM_REG_C1_C0_2, 0xf00000)
        cpu.reg_write(arm.UC_ARM_REG_FPEXC, 1 << 30)
        self.calls = Counter()
        self.inputs = hashlib.sha256()
        self.outputs = hashlib.sha256()
        counts = self.counts = Counter()

        def enter(core, pc, size, name):
            counts[name] += 1

        for name in spec.functions:
            pc = self.addr[name]
            cpu.hook_add(UC_HOOK_CODE, enter, name, pc, pc)

    def call(self, data):
        from unicorn import arm_const as arm

        check(len(data) == self.spec.input_size, "ARM input size")
        self.inputs.update(data)
        cpu = self.cpu
        cpu.mem_write(self.addr["stimulus"], data)
        cpu.mem_write(self.addr["report"], b"\xa5" * self.spec.output_size)
        cpu.reg_write(arm.UC_ARM_REG_SP, STACK)
        cpu.reg_write(arm.UC_ARM_REG_LR, STOP)
        self.counts.clear()
        cpu.emu_start(ROM, STOP, count=CAP)
        check(cpu.reg_read(arm.UC_ARM_REG_PC) == STOP and cpu.reg_read(arm.UC_ARM_REG_SP) == STACK,
              "instruction cap or invalid ARM return")
        check(cpu.reg_read(arm.UC_ARM_REG_R0) == 1, "ARM call rejected")
        self.calls.update(self.counts)
        raw = cpu.mem_read(self.addr["report"], self.spec.output_size)
        self.outputs.update(raw)
        return raw

    def summary(self):
        return dict(calls=dict(self.calls), input_sha256=self.inputs.hexdigest(),
                    output_sha256=self.outputs.hexdigest())


class Options(argparse.ArgumentParser):
    def error(self, message):
        self.exit(2, f"Use {self.prog} [--zig EXECUTABLE] [--trace CASE_DIRECTORY] [--out NEW_DIRECTORY]\n")


def outside(path, trace):
    target = path.resolve()
    return not target.is_relative_to(ROOT) and not (trace and target.is_relative_to(trace.resolve()))


def execute(options, spec, campaign, lane, replay_trace):
    import elftools
    import unicorn

    trace, out = options.trace, options.out
    if out:
        check(outside(out, trace) and not out.exists() and not out.is_symlink(),
              "choose a new output directory outside the checkout and trace")
        # Avoid creating intermediate directories from an unresolved '..'.
        out = out.resolve()
    check(outside(Path(tempfile.gettempdir()), trace), "keep temporary files outside the checkout and trace")
    executable = shutil.which(options.zig)
    check(executable and outside(Path(executable), trace), "select a separate trusted Zig executable")
    zig = str(Path(executable).resolve())
    zig_hash = file_hash(Path(zig))
    env = json.loads(subprocess.check_output([zig, "env"], stderr=subprocess.PIPE, timeout=15))
    check((env["version"], unicorn.__version__, elftools.__version__) == ("0.13.0", "2.1.4", "0.33"),
          "unreviewed tool versions")
    libc = Path(env["lib_dir"]).resolve() / "libc"
    check(all(outside(path, trace) for path in
              (libc, Path(env["global_cache_dir"]), Path(unicorn.__file__), Path(elftools.__file__))),
          "keep tools and caches outside the checkout and trace")
    inputs = {n: ROOT / n for n in (*spec.sources, *HEADERS, SCRIPT, *spec.tools,
                                  "simulation/peripheral/r5f.py", "simulation/peripheral/r5f_trace.py",
                                  "simulation/peripheral/requirements-linux-x86_64.txt")}
    inputs.update({"@libc/" + n: libc / n for n in spec.math_files})
    hashes = {name: digest(path) for name, path in inputs.items()}
    receipt = dict(schema=spec.schema, layer="synthetic-instruction", cpu="Cortex-R5F", zig=env["version"],
                   unicorn=unicorn.__version__, pyelftools=elftools.__version__, commands=spec.commands,
                   zig_sha256=zig_hash, source_sha256=hashes, instruction_cap=CAP)
    with tempfile.TemporaryDirectory(prefix=f"{spec.name}-r5f-") as tmp:
        program, elf_hash = build(spec, zig, libc, Path(tmp))
        receipt.update(elf_sha256=elf_hash, text_sha256=hashlib.sha256(program[0]).hexdigest(),
                       records=campaign(program))
        if trace:
            receipt["trace"] = replay_trace(trace, lambda: lane(program))
    check(all(digest(path) == hashes[n] for n, path in inputs.items()) and file_hash(Path(zig)) == zig_hash,
          "sources or compiler changed during replay")
    if out:
        out.mkdir(parents=True, exist_ok=False)
        with (out / "receipt.json").open("x", encoding="utf-8", newline="\n") as stream:
            json.dump(receipt, stream, indent=2, allow_nan=False)
            stream.write("\n")
    return receipt
