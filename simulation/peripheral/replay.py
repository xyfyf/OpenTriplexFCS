# SPDX-License-Identifier: GPL-3.0-or-later
"""Build one freestanding big-endian ARM image and run synthetic MMIO scenarios."""

import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

from model import BASE, MASK, VALUE, Device, Stimulus

HERE = Path(__file__).resolve().parent
ROM, RAM, REGION = 0x10000, 0x20000, 0x4000
SOURCES = ("startup.cpp", "virtual.ld")
ARM_FLAGS = ["-target", "armeb-freestanding-eabi", "-mcpu=cortex_r5", "-marm",
             "-O2", "-g0", "-Werror", "-Wall", "-Wextra", "-ffreestanding", "-fno-builtin",
             "-fno-lto", "-fno-stack-protector", "-nostdlib", "-ffp-contract=off", "-fno-fast-math"]
CXX_FLAGS = ["c++", *ARM_FLAGS, "-std=c++20", "-Wconversion", "-Wno-missing-field-initializers",
             "-fno-exceptions", "-fno-rtti", "-nostdinc++"]
FLAGS = [*CXX_FLAGS, "startup.cpp", "-T", "virtual.ld", "-Wl,--build-id=none",
         "-Wl,-e,start", "-o", "task.elf"]
RESULTS = {1: "fresh", 2: "stale", 3: "timeout", 4: "safe-restart", 6: "timer-fault"}


def check(condition, message):
    if not condition:
        raise ValueError(message)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def compile_task(zig, work):
    for name in SOURCES:
        shutil.copyfile(HERE / name, work / name)
    subprocess.run([zig, *FLAGS], cwd=work, check=True, timeout=120)
    return work / "task.elf"


def image(path):
    from elftools.elf.elffile import ELFFile

    with path.open("rb") as stream:
        elf = ELFFile(stream)
        check(elf["e_machine"] == "EM_ARM" and elf.elfclass == 32 and not elf.little_endian,
              "expected a big-endian ARM ELF32 image")
        symbols = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
        text = elf.get_section_by_name(".text")
        check(elf["e_entry"] == symbols["start"] == text["sh_addr"] == ROM
              and 0 < text["sh_size"] <= REGION, "unexpected entry or text layout")
        check(RAM <= symbols["bss_begin"] <= symbols["sample"]
              and symbols["sample"] + 8 <= symbols["bss_end"] <= RAM + REGION - 1024
              and symbols["stack_top"] == RAM + REGION, "unexpected SRAM layout")
        return text.data(), symbols["sample"]


def swap(word):
    # Unicorn 2.1.4 presents MMIO callbacks as little-endian integer words.
    return int.from_bytes(word.to_bytes(4, "little"), "big")


def boot(program, stimulus, restarted=False):
    from unicorn import (Uc, UC_ARCH_ARM, UC_HOOK_CODE, UC_MODE_ARM, UC_MODE_BIG_ENDIAN,
                         UC_PROT_EXEC, UC_PROT_READ, UC_PROT_WRITE)
    from unicorn.arm_const import UC_CPU_ARM_CORTEX_R5, UC_ARM_REG_SP

    code, buffer = program
    core = Uc(UC_ARCH_ARM, UC_MODE_ARM | UC_MODE_BIG_ENDIAN)
    core.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_R5)
    core.mem_map(ROM, REGION, UC_PROT_READ | UC_PROT_EXEC)
    core.mem_map(RAM, REGION, UC_PROT_READ | UC_PROT_WRITE)
    core.mem_write(ROM, code)
    core.mem_write(RAM, b"\xa5" * REGION)  # firmware must zero BSS on both boots
    device = Device(stimulus, buffer, restarted)

    def instruction(cpu, address, size, context):
        transfer = device.tick()
        if transfer:
            cpu.mem_write(*transfer)
        if device.expired:
            cpu.emu_stop()

    def read(cpu, offset, size, context):
        return swap(device.read(offset, size))

    def write(cpu, offset, size, word, context):
        device.write(offset, size, swap(word))
        if device.result is not None:
            cpu.emu_stop()

    core.mmio_map(BASE, 4096, read, None, write, None)
    core.hook_add(UC_HOOK_CODE, instruction)
    core.emu_start(ROM, 0, count=2048)
    check(device.result is not None or device.expired, "instruction cap reached without a result or reset")
    check(RAM + REGION - 1024 <= core.reg_read(UC_ARM_REG_SP) <= RAM + REGION, "stack not initialized")
    return device


def campaign(program):
    records = []

    def run(name, stimulus, expected):
        first = boot(program, stimulus)
        last = first
        if first.expired:
            check(first.result is None and first.published is None and not first.done,
                  "watchdog reset after publication or DMA completion")
            check(first.armed is not None and first.ticks - first.armed == 256,
                  "watchdog interval mismatch")
            last = boot(program, stimulus, restarted=True)
            check(last.started is None, "watchdog restart attempted another DMA")
        outcome = RESULTS.get(last.result)
        check(outcome == expected and first.expired == (expected == "safe-restart"),
              f"{name}: unexpected result {last.result} or reset sequence")
        check(last.published == (VALUE if expected == "fresh" else None), f"{name}: publication mismatch")
        check(last.watchdog is None and first.armed is not None and first.started is not None
              and first.armed < first.started and first.timer_reads > 1,
              f"{name}: missing timer, DMA or watchdog handling")
        check(first.cancelled == (expected == "timeout"), f"{name}: cancellation mismatch")
        elapsed = (first.last_timer - first.first_timer) & MASK
        check((elapsed >= 96) == first.cancelled, f"{name}: timeout inconsistent with timer")
        age = None if first.stamp is None else (first.last_timer - first.stamp) & MASK
        records.append({"case": name, "stimulus": asdict(stimulus), "result": outcome,
                        "boot_ticks": [first.ticks, last.ticks] if first.expired else [first.ticks],
                        "timer_reads": first.timer_reads, "elapsed": elapsed, "dma_done": first.done,
                        "dma_cancelled": first.cancelled, "age_at_poll": age, "published": last.published})
        return first

    baseline = run("nominal", Stimulus(), "fresh")
    wrapped = run("timer-wrap", Stimulus(origin=MASK - baseline.started), "fresh")
    check(wrapped.first_timer > wrapped.last_timer, "timer wrap stimulus missed")
    # Calibrate polling latency, never the C++ task's acceptance threshold.
    latency = (baseline.last_timer - baseline.stamp) & MASK
    check(latency <= 64, "polling latency exceeded the age limit")
    run("age-limit", Stimulus(age=64 - latency), "fresh")
    run("age-over", Stimulus(age=65 - latency), "stale")
    run("future-stamp", Stimulus(age=-1 - latency), "stale")
    check([r["age_at_poll"] for r in records[-3:]] == [64, 65, MASK], "age boundary stimulus missed")
    timeout = run("no-dma", Stimulus(delay=None), "timeout")
    tie = run("deadline-priority", Stimulus(delay=timeout.last_poll - timeout.started), "timeout")
    check(tie.done and not timeout.done, "missing completion on deadline poll")
    run("frozen-timer", Stimulus(frozen=True), "timer-fault")
    run("watchdog", Stimulus(delay=None, frozen=True), "safe-restart")
    return records


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--zig", default="zig", help="Zig executable")
    parser.add_argument("--out", type=Path, help="new directory for the JSON receipt")
    opts = parser.parse_args()
    compiler = shutil.which(opts.zig)
    if not compiler:
        parser.error("Zig compiler not found")
    try:
        import elftools
        import unicorn
    except ImportError:
        parser.error("instruction replay requires unicorn and pyelftools")
    if opts.out:
        try:
            opts.out.mkdir(parents=True, exist_ok=False)
        except FileExistsError:
            parser.error("--out requires a new directory")
    zig = str(Path(compiler).resolve())
    with tempfile.TemporaryDirectory(prefix="virtual-peripheral-") as folder:
        elf = compile_task(zig, Path(folder))
        records = campaign(image(elf))
        receipt = {"schema": "opentriplex-virtual-mmio-1", "layer": "synthetic-instruction",
                   "zig": subprocess.check_output([zig, "version"], text=True, timeout=15).strip(),
                   "unicorn": unicorn.__version__, "pyelftools": elftools.__version__, "flags": FLAGS,
                   "source_sha256": {f: digest(HERE / f) for f in (*SOURCES, "model.py", "replay.py")},
                   "elf_sha256": digest(elf), "records": records}
    if opts.out:
        with (opts.out / "receipt.json").open("x", encoding="utf-8", newline="\n") as output:
            json.dump(receipt, output, indent=2)
            output.write("\n")
    for row in records:
        print("PASS", row["case"], row["result"], "ticks", row["boot_ticks"])


if __name__ == "__main__":
    main()
