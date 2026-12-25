"""Build the rover 2A drive board firmware (CP-R8) and make a UF2 for drag-and-drop flashing.

    python firmware/tools/build_drive_board.py [build_dir]
Needs: the pico-sdk (BSD-3) in PICO_SDK_PATH (default: tools/pico-sdk beside the repository folder), CMake and Ninja
(`pip install cmake ninja`), and an arm-none-eabi GCC (default: PlatformIO's toolchain-gccarmnoneeabi). No pico
host tools are needed: the PIO program is assembled in quad4.pio.h and the UF2 is written here.
Writes <build_dir>/rover2_drive.elf, .bin and .uf2. Flash: hold BOOTSEL (SW1), press RESET (SW2), copy the .uf2 to
the RPI-RP2 drive.
"""
from __future__ import annotations

import os
import struct
import subprocess
import sys
import sysconfig
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE.parent / "drive_board"
SDK = Path(os.environ.get("PICO_SDK_PATH", Path(__file__).resolve().parents[3] / "tools" / "pico-sdk"))
TOOLCHAIN = Path(os.environ.get("PICO_TOOLCHAIN_PATH",
                                Path.home() / ".platformio" / "packages" / "toolchain-gccarmnoneeabi"))
UF2_FAMILY_RP2040 = 0xE48BFF56
FLASH_BASE = 0x10000000


def tool(name: str) -> str:
    for d in (Path(sysconfig.get_path("scripts")), Path(sysconfig.get_path("scripts", "nt_user")),
              Path(sysconfig.get_path("purelib")) / "cmake" / "data" / "bin",
              Path(sysconfig.get_path("purelib", "nt_user")) / "cmake" / "data" / "bin"):
        for ext in ("", ".exe"):
            p = d / (name + ext)
            if p.exists():
                return str(p)
    return name


def bin_to_uf2(data: bytes, base: int = FLASH_BASE, family: int = UF2_FAMILY_RP2040) -> bytes:
    """UF2: 512-byte blocks, each carrying 256 bytes of the image at its flash address (Microsoft's UF2 format)."""
    blocks = [data[i:i + 256] for i in range(0, len(data), 256)]
    out = bytearray()
    for n, chunk in enumerate(blocks):
        chunk = chunk.ljust(256, b"\0")
        hdr = struct.pack("<IIIIIIII", 0x0A324655, 0x9E5D5157, 0x00002000, base + n * 256, 256, n, len(blocks),
                          family)
        out += hdr + chunk + b"\0" * (512 - 32 - 256 - 4) + struct.pack("<I", 0x0AB16F30)
    return bytes(out)


def build(src: Path, name: str, out: Path) -> Path:
    env = dict(os.environ, PICO_SDK_PATH=str(SDK), PICO_TOOLCHAIN_PATH=str(TOOLCHAIN))
    ninja = tool("ninja")
    subprocess.run([tool("cmake"), "-S", str(src), "-B", str(out), "-G", "Ninja", f"-DCMAKE_MAKE_PROGRAM={ninja}",
                    f"-DPICO_TOOLCHAIN_PATH={TOOLCHAIN}"], check=True, env=env)
    subprocess.run([ninja, "-C", str(out)], check=True, env=env)
    elf, binf, uf2 = (out / f"{name}.{e}" for e in ("elf", "bin", "uf2"))
    subprocess.run([str(TOOLCHAIN / "bin" / "arm-none-eabi-objcopy"), "-O", "binary", str(elf), str(binf)], check=True)
    uf2.write_bytes(bin_to_uf2(binf.read_bytes()))
    print("built", elf, binf.stat().st_size, "bytes; uf2 written")
    return uf2


def main() -> int:
    build(SRC, "rover2_drive", Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / ".pio" / "drive_board")
    return 0


if __name__ == "__main__":
    sys.exit(main())
