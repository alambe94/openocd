#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Rebuild the CH32H417 worker. Pass the prefix of the bare-metal RISC-V tools."""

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
    for name in ("program", "blank"):
        generate(args, folder, name)


def generate(args, folder, name):
    with tempfile.TemporaryDirectory() as tmp:
        elf = Path(tmp) / "code.elf"
        image = Path(tmp) / "code.bin"
        subprocess.run([
            args.prefix + "gcc", "-march=rv32imac_zicsr_zifencei", "-mabi=ilp32",
            "-Os", "-fno-delete-null-pointer-checks", "-nostdlib", "-ffreestanding",
            "-Wall", "-Werror", "-mno-relax", "-fno-stack-protector",
            "-msmall-data-limit=0", "-Wl,--build-id=none", "-Wl,-Ttext=0x20100000", "-Wl,-e,start",
            folder / f"{name}.S", "-o", elf,
        ], check=True)
        subprocess.run([
            args.prefix + "objcopy", "-O", "binary", "-j", ".text", elf, image,
        ], check=True)
        data = image.read_bytes()
    if len(data) > 256 or data[4:8] != bytes.fromhex("73001000"):
        raise SystemExit("Worker size or EBREAK offset mismatch")
    lines = [f"/* Generated from {name}.S */"]
    for i in range(0, len(data), 12):
        lines.append(", ".join(f"0x{byte:02x}" for byte in data[i:i + 12]) + ",")
    path = folder / f"{name}.inc"
    result = "\n".join(lines) + "\n"
    if args.check:
        if result != path.read_text(encoding="ascii"):
            raise SystemExit("Worker differs from generated file")
    else:
        path.write_bytes(result.encode("ascii"))
    print(f"CH32H417 {name} worker verified, {len(data)} bytes")


if __name__ == "__main__":
    main()
