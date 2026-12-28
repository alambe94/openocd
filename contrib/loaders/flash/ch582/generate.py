#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Rebuild the CH582M worker. Pass the prefix of the bare-metal RISC-V tools."""

import argparse
from pathlib import Path
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", default="riscv-none-elf-")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    folder = Path(__file__).resolve().parent
    lines = ["/* Generated from code.c with code.ld */"]
    for name, op in (("crc", 0), ("erase", 2), ("write", 3)):
        data = build(args.prefix, folder, op)
        if len(data) > 1280 or data[4:8] != bytes.fromhex("73001000"):
            raise SystemExit("Worker size or EBREAK offset mismatch")
        lines.append(f"static const uint8_t ch582_{name}_code[] = {{")
        for i in range(0, len(data), 12):
            lines.append("\t" + ", ".join(f"0x{byte:02x}" for byte in data[i:i + 12]) + ",")
        lines.append("};")
        print(f"CH582M {name} worker, {len(data)} bytes")
    path = folder / "code.inc"
    result = "\n".join(lines) + "\n"
    if args.check:
        if result != path.read_text(encoding="ascii"):
            raise SystemExit("Worker differs from code.inc")
    else:
        path.write_bytes(result.encode("ascii"))


def build(prefix, folder, op):
    with tempfile.TemporaryDirectory() as tmp:
        elf = Path(tmp) / "code.elf"
        image = Path(tmp) / "code.bin"
        subprocess.run([
            prefix + "gcc", "-march=rv32imac_zicsr_zifencei", "-mabi=ilp32",
            f"-DWORKER_OP={op}", "-Os", "-fno-delete-null-pointer-checks", "-nostdlib", "-ffreestanding",
            "-Wall", "-Werror", "-mno-relax", "-fno-stack-protector",
            "-msmall-data-limit=0", "-Wl,--build-id=none", "-T", folder / "code.ld",
            folder / "code.c", "-o", elf,
        ], check=True)
        subprocess.run([
            prefix + "objcopy", "-O", "binary", "-j", ".text", elf, image,
        ], check=True)
        return image.read_bytes()


if __name__ == "__main__":
    main()
