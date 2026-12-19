"""Cross-compile the APEX adapter against both fixtures. Replay the wire codec on two ISAs."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile

from ports11 import HERE, ROOT, FAMILIES, CXXFLAGS


def machine_for(elf):
    # Compile-only users do not need the instruction emulator.
    from cpu import Target
    return Target(elf)


def pack(timestamp, field, frame):
    raw = struct.pack(">5IQ4i", 0x4f544631, 0x10001, 12, frame, 610, timestamp, *field)
    crc = 0xffffffff
    for byte in raw:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x82f63b78 if crc & 1 else 0)
    return raw + struct.pack(">I", crc ^ 0xffffffff)


def replay(elf):
    machine = machine_for(elf)
    timestamp = 0x104050607
    field = (-5000, 5000, -7, 1000)
    original = pack(timestamp, field, 37)
    expected = pack(timestamp + 5000000, [-v for v in field], 38)
    samples = [(original, 0), (pack(timestamp-2000001, field, 37), 7),
               (pack(timestamp, field, 36), 6), (pack(timestamp, [5001, 0, 0, 0], 37), 8)]
    for bit in range(384):
        raw = bytearray(original)
        raw[bit//8] ^= 1 << (bit % 8)
        samples.append((bytes(raw), 3))
    for raw, result in samples:
        machine.u.mem_write(machine.addr["incoming"], raw)
        machine.u.mem_write(machine.addr["outgoing"], bytes(48))
        machine.invoke("replay")
        got = int.from_bytes(machine.u.mem_read(machine.addr["outcome"], 4), "big")
        output = bytes(machine.u.mem_read(machine.addr["outgoing"], 48))
        if got != result or output != (bytes(48) if result else expected):
            raise ValueError((elf.name, result, got, output.hex()))
    print(f"PASS {elf.stem} synthetic big-endian codec vectors={len(samples)} adapter images=2 "
          "OS execution=none")


def partition(elf, key):
    # Status, cause, successful prepares, commits, discards, diagnostics.
    cases = [
        (17, 0, 4, 4, 0, 4), (17, 0, 4, 4, 0, 4),
        (11, 5, 1, 1, 0, 1), (11, 3, 1, 1, 0, 1),
        (9, 0, 1, 1, 0, 1), (10, 0, 1, 1, 0, 1),
        (11, 7, 1, 1, 0, 1), (13, 2, 2, 1, 1, 1),
        (13, 3, 2, 1, 1, 2), (15, 0, 2, 1, 1, 2),
        (13, 3, 2, 1, 1, 2), (2, 0, 0, 0, 0, 0),
        (16, 0, 2, 2, 0, 2), (14, 0, 2, 1, 1, 1),
        (11, 6, 1, 1, 0, 1), (8, 2, 2, 1, 1, 1),
        (8, 1, 1, 1, 0, 1), (8, 1, 1, 1, 0, 1),
        (8, 1, 2, 1, 1, 1), (8, 1, 2, 1, 1, 2),
        (17, 0, 4, 4, 0, 4), (19, 4, 2, 1, 1, 2),
        (19, 7, 2, 2, 0, 2), (19, 2, 1, 1, 0, 1),
    ]
    # Reentry during prepare, final commit, wait, rejected commit and write.
    # Run the identical observation contract with and without the second clock.
    cases += [(18, 0, 1, 1, 1, 1), (18, 0, 2, 2, 0, 2), (18, 0, 2, 2, 0, 2),
              (18, 0, 2, 1, 1, 2), (18, 0, 2, 1, 1, 2)]*2
    for i, row in enumerate(cases):
        machine = machine_for(elf)
        machine.u.mem_write(machine.addr["scenario"], struct.pack(">I", i))
        machine.invoke("exercise")
        actual = struct.unpack(">14I", machine.u.mem_read(machine.addr["summary"], 56))
        wanted = (key, i, *row, int(i == 10), int(i not in (0, 1, 11, 20)), int(i != 11), row[3], 0, 0)
        if actual != wanted:
            raise ValueError((elf.name, i, actual, wanted))
    print(f"PASS {elf.stem} emulated APEX driver scenarios={len(cases)} synthetic counter app")


def cross(compiler, root, compile_only=False):
    platform = ROOT/"engineering/platform"
    if not compile_only:
        sys.path.insert(0, str(ROOT/"engineering/tests"))
    for name, target in (("e500mc", "powerpc-freestanding-eabi"), ("cortex_r5", "armeb-freestanding-eabihf")):
        cc = [compiler, "c++", "-target", target, "-mcpu="+name, *CXXFLAGS, "-O2",
              "-ffreestanding", "-nostdinc++", "-fno-builtin", "-fno-lto",
              "-fno-stack-protector", "-I"+str(ROOT/"runtime/include"), "-I"+str(HERE)]
        for family, (flag, key, _) in FAMILIES.items():
            image = root/(name+"-"+family+".elf")
            subprocess.run([*cc, "-DP11_HOST=1", "-D"+flag+"=1", "-nostdlib",
                            str(HERE/"apex11.cpp"), str(HERE/"host/partition_cross11.cpp"),
                            str(ROOT/"runtime/src/link11.cpp"), str(platform/"memory.cpp"),
                            "-T", str(platform/"synthetic.ld"), "-Wl,--no-gc-sections",
                            "-Wl,-e,reset_model", "-o", str(image)], cwd=root, check=True, timeout=120)
            if not compile_only:
                partition(image, key)
        elf = root / (name+".elf")
        subprocess.run([*cc, "-nostdlib", str(HERE/"host/cross11.cpp"), str(ROOT/"runtime/src/link11.cpp"),
                        str(platform/"memory.cpp"), "-T", str(platform/"synthetic.ld"),
                        "-Wl,--no-gc-sections", "-Wl,-e,reset_model", "-o", str(elf)],
                       cwd=root, check=True, timeout=120)
        if compile_only:
            print(f"PASS {name} linked two partition fixtures and the codec. No execution.")
        else:
            replay(elf)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--zig", default="zig")
    parser.add_argument("--compile-only", action="store_true", help="Build and link without emulation")
    opts = parser.parse_args()
    zig = shutil.which(opts.zig)
    if not zig:
        parser.error("Missing Zig")
    with tempfile.TemporaryDirectory(prefix="p11-abi-") as d:
        cross(str(Path(zig).resolve()), Path(d), opts.compile_only)
