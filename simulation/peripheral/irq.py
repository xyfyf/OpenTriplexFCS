# SPDX-License-Identifier: GPL-3.0-or-later
"""Replay a synthetic Cortex-R5 IRQ and one DMA completion in a freestanding ELF."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from irq_model import (DEADLINE, MAX_AGE, MAX_READS, REQUEST, Faults, InterruptDevice,
                       ReadbackFaults, ReplayError, check, evaluate)
from model import BASE, MASK
from replay import FLAGS as POLL_FLAGS, HERE, RAM, REGION, ROM, digest, image, swap


FLAGS = ["irq.cpp" if x == "startup.cpp" else x for x in POLL_FLAGS]
READBACK_FLAGS = [*FLAGS, "-DSINK_READBACK=1"]
SOURCES = ("irq.cpp", "virtual.ld", "irq_model.py", "irq.py", "replay.py", "model.py")
IRQ, SVC, I_BIT = 0x12, 0x13, 0x80
CAP = 2048


def build(zig, folder, flags=FLAGS):
    for name in ("irq.cpp", "virtual.ld"):
        shutil.copyfile(HERE / name, folder / name)
    subprocess.run([zig, *flags], cwd=folder, capture_output=True, check=True, timeout=120)
    elf = folder / "task.elf"
    program = image(elf)
    code, sample = program
    check(len(code) > 32 and sample + 12 <= RAM + REGION - 1024, "IRQ image layout")
    return program, digest(elf)


def boot(program, faults):
    from unicorn import (Uc, UC_ARCH_ARM, UC_HOOK_CODE, UC_MODE_ARM, UC_MODE_BIG_ENDIAN,
                         UC_PROT_EXEC, UC_PROT_READ, UC_PROT_WRITE)
    from unicorn import arm_const as arm

    code, sample = program
    cpu = Uc(UC_ARCH_ARM, UC_MODE_ARM | UC_MODE_BIG_ENDIAN)
    cpu.ctl_set_cpu_model(arm.UC_CPU_ARM_CORTEX_R5)
    cpu.mem_map(ROM, REGION, UC_PROT_READ | UC_PROT_EXEC)
    cpu.mem_map(RAM, REGION, UC_PROT_READ | UC_PROT_WRITE)
    cpu.mem_write(ROM, code)
    cpu.mem_write(RAM, b"\xa5" * REGION)
    device = InterruptDevice(faults, sample)
    saved = None
    read_failure = None
    registers = [getattr(arm, f"UC_ARM_REG_R{i}") for i in range(13)]
    registers.extend([arm.UC_ARM_REG_SP, arm.UC_ARM_REG_LR])

    def state():
        return tuple(cpu.reg_read(reg) for reg in registers)

    def instruction(core, pc, size, context):
        nonlocal saved
        cpsr = core.reg_read(arm.UC_ARM_REG_CPSR)
        mode = cpsr & 31
        if device.active:
            if mode == SVC:
                check(saved == (pc, cpsr, state()), "exception return corrupted task context")
                device.exception_return()
                saved = None
            else:
                check(mode == IRQ and cpsr & I_BIT, "nested or unmasked handler")
                check(RAM + REGION - 1024 <= core.reg_read(arm.UC_ARM_REG_SP) <= RAM + REGION - 512,
                      "IRQ stack outside reservation")
        transfer = device.advance()
        if transfer:
            core.mem_write(*transfer)
        if device.dispatch(bool(cpsr & I_BIT)):
            check(mode == SVC and not cpsr & 0x20, "expected ARM supervisor task")
            saved = pc, cpsr, state()
            core.emu_stop()

    def read(core, offset, size, context):
        # Even after emu_stop, the native MMIO callback requires an integer.
        # Propagating an exception here makes ctypes print host diagnostics.
        nonlocal read_failure
        try:
            return swap(device.read(offset, size))
        except Exception as error:
            read_failure = error if isinstance(error, ReplayError) else ReplayError("IRQ read failed")
            core.emu_stop()
            return 0

    def write(core, offset, size, word, context):
        device.write(offset, size, swap(word))
        if device.result is not None:
            core.emu_stop()

    cpu.mmio_map(BASE, 4096, read, None, write, None)
    cpu.hook_add(UC_HOOK_CODE, instruction)
    entry = ROM
    while device.result is None and device.tick < CAP:
        cpu.emu_start(entry, 0, count=CAP - device.tick)
        if read_failure is not None:
            raise read_failure
        if device.result is not None:
            break
        check(saved is not None and device.tick < CAP, "IRQ instruction cap")
        # Unicorn is not wired to a physical interrupt controller. Emulate
        # ARM-state exception entry, then execute the vector and return in ARM.
        pc, cpsr, _ = saved
        cpu.reg_write(arm.UC_ARM_REG_CPSR, (cpsr & ~31) | IRQ | I_BIT)
        cpu.reg_write(arm.UC_ARM_REG_SPSR, cpsr)
        cpu.reg_write(arm.UC_ARM_REG_LR, pc + 4)
        entry = ROM + 0x18
    check(device.result is not None and not device.active and saved is None, "incomplete IRQ replay")
    check(RAM + REGION - 512 <= cpu.reg_read(arm.UC_ARM_REG_SP) <= RAM + REGION, "task stack")
    return device


def campaign(program):
    records = []

    def run(name, expected, **options):
        faults = Faults(**options)
        record = evaluate(boot(program, faults))
        check(record["outcome"] == expected, name + " outcome")
        records.append(dict(case=name, stimulus=asdict(faults), **record))
        return record

    plain = run("nominal", "published")
    check(plain["irq_enter"] == [plain["dma_complete"]], "nominal IRQ latency")
    wrap = run("timer-wrap", "published", origin=MASK - plain["dma_complete"])
    check(wrap["age_at_decision"] == plain["age_at_decision"], "wrapped timer")
    masked = run("masked-pending", "published", unmask_at=40)
    check(masked["dma_complete"] < masked["first_unmasked"] == masked["irq_enter"][0],
          "masked pending event lost")
    blocked = run("masked-timeout", "timeout", unmask_at=DEADLINE + 100)
    check(not blocked["irq_enter"] and blocked["dma_complete"] is not None
          and blocked["first_unmasked"] is None, "masked interrupt executed")
    lag = run("line-delay", "stale", line_delay=60)
    check(lag["irq_enter"][0] - lag["dma_complete"] == 60, "line delay")
    retry = run("ack-retry", "published", drop_first_ack=True)
    check(len(retry["irq_enter"]) == 2 and retry["service"] < retry["irq_enter"][1], "lost ACK")
    run("old-request", "wrong-transfer", sample_id=REQUEST - 1)
    # Calibrate sample stamps from this ELF. Thresholds remain fixed in C++.
    age = plain["age_at_decision"]
    limit = run("age-limit", "published", old_by=MAX_AGE - age)
    over = run("age-over", "stale", old_by=MAX_AGE + 1 - age)
    future = run("future-stamp", "stale", old_by=-1 - age)
    check([row["age_at_decision"] for row in (limit, over, future)] == [MAX_AGE, MAX_AGE + 1, MASK]
          and limit["expired_at_publication"], "age boundary")
    weak = run("service-only", "published", consume_at=180, at_service_only=True)
    strong = run("consumer-recheck", "stale", consume_at=180)
    check(weak["age_at_service"] == strong["age_at_service"] <= MAX_AGE and
          weak["age_at_decision"] == strong["age_at_decision"] > MAX_AGE and
          weak["expired_at_publication"], "delayed-consumer counterexample")
    missing = run("no-dma", "timeout", delay=None)
    for name, delay in (("before-deadline", DEADLINE - 1), ("deadline", DEADLINE)):
        row = run(name, "timeout", delay=delay)
        check(row["irq_enter"] == [row["dma_start"] + delay] and row["elapsed"] >= DEADLINE,
              "completion/deadline race")
    late = run("after-timeout-read", "timeout", delay=missing["elapsed"] + 1)
    check(late["decision"] < late["irq_enter"][0] < late["irq_return"][0] < late["cancelled"],
          "missing interrupt after expired timer read")
    cancel = missing["cancelled"] - missing["dma_start"]
    clash = run("cancel-collision", "timeout", delay=cancel)
    check(clash["dma_complete"] == clash["cancelled"] and not clash["irq_enter"],
          "completion not discarded by simultaneous cancel")
    absent = run("after-cancel", "timeout", delay=cancel + 1)
    check(absent["dma_complete"] is None and absent["cancelled"] < absent["ticks"],
          "late DMA survived cancellation")
    # The same ELF and transaction now face an optional device-side age check.
    offset = MAX_AGE - plain["age_at_write"]
    accept = run("sink-limit", "published", sink_guard=True, old_by=offset)
    reject = run("sink-over", "sink-rejected", sink_guard=True, old_by=offset + 1)
    check(accept["age_at_write"] == MAX_AGE and reject["age_at_write"] == MAX_AGE + 1,
          "sink boundary")
    for name, control, stimulus in (
            ("sink-recheck", limit, dict(old_by=MAX_AGE - age)),
            ("sink-service-only", weak, dict(consume_at=180, at_service_only=True))):
        guarded = run(name, "sink-rejected", sink_guard=True, **stimulus)
        check(all(guarded[k] == control[k] for k in
                  ("task_result", "write_attempt", "age_at_write", "age_at_decision", "age_at_service")),
              "sink control changed firmware observations")
    return records


def readback_campaign(program):
    records = []

    def run(name, outcome, report, *, adverse=False, **options):
        faults = ReadbackFaults(**options)
        row = evaluate(boot(program, faults))
        check(row["outcome"] == outcome and row["task_report"] == report and
              row["report_disagrees"] == adverse and not row["expired_at_publication"],
              name + " result")
        records.append(dict(case=name, stimulus=asdict(faults), **row))
        return row

    plain = run("readback", "published", "accepted")
    offset = MAX_AGE - plain["age_at_write"]
    limit = run("write-limit", "published", "accepted", old_by=offset)
    over = run("write-over", "sink-rejected", "rejected", old_by=offset + 1)
    check(limit["age_at_write"] == MAX_AGE and over["age_at_write"] == MAX_AGE + 1,
          "readback sink boundary")
    run("decision-limit", "sink-rejected", "rejected", old_by=MAX_AGE - plain["age_at_decision"])
    run("delayed-consumer", "sink-rejected", "rejected", consume_at=180, at_service_only=True)
    run("timer-wrap", "sink-rejected", "rejected",
        origin=MASK - over["dma_complete"], old_by=offset + 1)
    run("stale", "stale", "not-requested", consume_at=180)
    run("wrong-request", "wrong-transfer", "not-requested", sample_id=REQUEST - 1)
    run("no-dma", "timeout", "not-requested", delay=None)

    # Place the transition precisely on the last MMIO read, then one tick later.
    absent = run("lost-accept", "published", "unknown", report_delay=None)
    run("lost-reject", "sink-rejected", "unknown", report_delay=None, old_by=offset + 1)
    budget = absent["report_reads"][-1]["tick"] - absent["write_attempt"]
    for name, outcome, report, adjustment, delay in (
            ("last-accept", "published", "accepted", 0, budget),
            ("last-reject", "sink-rejected", "rejected", offset + 1, budget),
            ("too-late", "published", "unknown", 0, budget + 1)):
        row = run(name, outcome, report, old_by=adjustment, report_delay=delay)
        check(len(row["report_reads"]) == MAX_READS and
              row["report_reads"][-1]["tick"] == row["write_attempt"] + budget, "last read race")

    # A nonzero stale or malformed response is terminal. A coherent lying
    # response is deliberately indistinguishable to this ARM consumer.
    run("old-success", "sink-rejected", "unknown", old_by=offset + 1,
        report_override=((REQUEST - 1) << 16) | 1)
    run("bad-status", "published", "unknown", report_override=(REQUEST << 16) | 0x101)
    run("forged-success", "sink-rejected", "accepted", old_by=offset + 1,
        report_override=(REQUEST << 16) | 1, adverse=True)
    return records


class Options(argparse.ArgumentParser):
    def error(self, message):
        self.exit(2, "Use irq.py [--zig EXECUTABLE] [--readback] [--out NEW_DIRECTORY]\n")


def main():
    parser = Options(prog="irq.py", description=__doc__)
    parser.add_argument("--zig", default="zig", help="Zig executable")
    parser.add_argument("--readback", action="store_true", help="build the sink readback variant")
    parser.add_argument("--out", type=Path, help="new directory outside the checkout")
    options = parser.parse_args()
    try:
        import elftools
        import unicorn
        executable = shutil.which(options.zig)
        check(executable is not None, "missing compiler")
        zig = str(Path(executable).resolve())
        version = subprocess.check_output([zig, "version"], stderr=subprocess.PIPE,
                                          text=True, timeout=15).strip()
        check((version, unicorn.__version__, elftools.__version__) == ("0.13.0", "2.1.4", "0.33"),
              "unreviewed tool versions")
        if options.out:
            check(not options.out.resolve().is_relative_to(HERE.parents[1]) and not options.out.exists(),
                  "use a new output directory outside this checkout")
        hashes = {f: digest(HERE / f) for f in SOURCES}
        check(not Path(tempfile.gettempdir()).resolve().is_relative_to(HERE.parents[1]),
              "select a temporary directory outside this checkout")
        flags = READBACK_FLAGS if options.readback else FLAGS
        schema = ("opentriplex-synthetic-irq-readback-1" if options.readback
                  else "opentriplex-synthetic-irq-1")
        with tempfile.TemporaryDirectory(prefix="synthetic-irq-") as temporary:
            program, elf_hash = build(zig, Path(temporary), flags)
            records = readback_campaign(program) if options.readback else campaign(program)
        check(all(digest(HERE / f) == value for f, value in hashes.items()), "sources changed during replay")
        if options.out:
            receipt = dict(schema=schema, layer="synthetic-instruction",
                           zig=version, unicorn=unicorn.__version__, pyelftools=elftools.__version__,
                           flags=flags, source_sha256=hashes, elf_sha256=elf_hash, records=records)
            options.out.mkdir(parents=True, exist_ok=False)
            with (options.out / "receipt.json").open("x", encoding="utf-8", newline="\n") as out:
                json.dump(receipt, out, indent=2, allow_nan=False)
                out.write("\n")
        for row in records:
            label = "ADVERSE" if row["expired_at_publication"] or row.get("report_disagrees") else "PASS"
            extra = ()
            if options.readback:
                extra = ("report", row["task_report"], "reads", len(row["report_reads"]))
            print(label, row["case"], row["outcome"], "IRQs", len(row["irq_enter"]),
                  "ages", row["age_at_service"], row["age_at_decision"], row["age_at_write"], *extra)
        return 0
    except ImportError:
        print("IRQ replay requires Unicorn 2.1.4 and pyelftools 0.33.", file=sys.stderr)
    except Exception as error:
        # Keep compiler output, absolute paths and host diagnostics local.
        print("IRQ replay failed.", str(error) if isinstance(error, ReplayError) else type(error).__name__,
              file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
