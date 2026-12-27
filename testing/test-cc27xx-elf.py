# SPDX-License-Identifier: GPL-2.0-or-later
"""Offline test. Run with python testing/test-cc27xx-elf.py path/to/openocd."""
import struct
import subprocess
import sys
import tempfile
from pathlib import Path


def executable(segments, entry=9, machine=40):
    header = struct.pack("<16sHHIIIIIHHHHHH", b"\x7fELF\x01\x01\x01", 2, machine, 1,
                         entry, 52, 0, 0, 52, 32, len(segments), 0, 0, 0)
    table = bytearray()
    payload = bytearray()
    for addr, vma, data in segments:
        off = 52 + 32 * len(segments) + len(payload)
        table += struct.pack("<8I", 1, off, vma, addr, len(data), len(data), 5, 1)
        payload += data
    return header + table + payload


def cases():
    text = struct.pack("<IIH", 0x20010000, 9, 0xe7fe)
    code = (0, 0, text)
    data = (32, 0x20000000, b"data")
    yield "single", executable([code]), 1
    yield "same-sector", executable([data, code]), 1
    yield "cross-sector", executable([code, (2047, 2047, b"ab")]), 2
    yield "sparse", executable([code, (0xe5fff, 0xe5fff, b"x")]), 2
    for address in (0xe6000, 0xe8000, 0x4e020000, 0x4e040000, 0xffffffff):
        yield f"outside-{address:x}", executable([code, (address, address, b"bad")]), 0
    yield "straddles", executable([code, (0xe5fff, 0xe5fff, b"bad")]), 0
    yield "overlap", executable([code, (8, 8, b"duplicate")]), 0
    yield "bad-machine", executable([code], machine=3), 0
    yield "truncated", executable([code])[:-1], 0
    yield "truncated-late", executable([code, data])[:-1], 0
    yield "empty", executable([]), 0
    yield "bad-entry-gap", executable([code, data], entry=17), 0
    yield "bad-entry-ram", executable([code, data], entry=33), 0
    yield "bad-stack", executable([(0, 0, b"\0" * 4 + text[4:])]), 0
    yield "bad-reset", executable([(0, 0, text[:4] + b"\0" * 6)]), 0
    yield "bad-entry", executable([code], entry=0xffffffff), 0
    yield "bad-ram", executable([code, (32, 0x20028800, b"x")]), 0
    yield "no-vectors", executable([data]), 0


def main():
    scripts = Path(__file__).resolve().parents[1] / "tcl"
    with tempfile.TemporaryDirectory() as directory:
        for name, blob, count in cases():
            image = Path(directory) / f"{name}.elf"
            image.write_bytes(blob)
            cmd = [sys.argv[1], "-s", str(scripts), "-c", "noinit",
                   "-f", "board/ti_lp_em_cc2745r10.cfg",
                   "-c", "cc27xx check_elf {" + image.as_posix() + "}", "-c", "shutdown"]
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
            log = result.stdout + result.stderr
            success = "CC2745R10 ELF validated" in log
            if count:
                if result.returncode or f"validated, {count} MAIN sectors" not in log:
                    raise RuntimeError(name + "\n" + log)
            elif result.returncode != 1 or success:
                raise RuntimeError(name + "\n" + log)
            print("PASS", name)


if __name__ == "__main__":
    main()
