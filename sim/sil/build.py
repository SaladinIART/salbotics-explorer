"""Build the Explorer 6 software-in-the-loop DLL (CP-V11a, D-040).

    python sim/sil/build.py      -> sim/sil/build/e6_sil.dll (rebuilt only when a source is newer)

One DLL: the real brain firmware (firmware/lib/SalboticsRobot/src/SalboticsRobot.cpp, unchanged) with its rover_core
headers, the real drive board logic (drive_core.h), and sim/sil/sil_hw.cpp (the Arduino stubs and the C interface).
Compiler: zig's clang (`python -m ziglang`, the one the native firmware tests use), C++17 as the ESP32 build.
"""
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SIL = ROOT / "sim" / "sil"
FW = ROOT / "firmware" / "lib"
DLL = SIL / "build" / "e6_sil.dll"
SOURCES = [FW / "SalboticsRobot" / "src" / "SalboticsRobot.cpp", SIL / "sil_hw.cpp"]
DEPS = SOURCES + list((SIL / "stubs").rglob("*.h")) + list((FW / "rover_core" / "src").glob("*.h")) + \
    list((FW / "SalboticsRobot" / "src").glob("*.h"))


def stale():
    return not DLL.exists() or any(p.stat().st_mtime > DLL.stat().st_mtime for p in DEPS)


def build(force=False):
    if not force and not stale():
        return DLL
    DLL.parent.mkdir(parents=True, exist_ok=True)
    cmd = [sys.executable, "-m", "ziglang", "c++", "-target", "x86_64-windows-gnu", "-std=gnu++17", "-O2", "-shared",
           "-Wall", "-Wno-unused-function", "-Wno-unused-variable", "-Wno-unused-but-set-variable",
           f"-I{SIL / 'stubs'}", f"-I{FW / 'rover_core' / 'src'}", f"-I{FW / 'SalboticsRobot' / 'src'}",
           "-o", str(DLL), *map(str, SOURCES)]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError("SIL build failed:\n" + r.stderr[-6000:])
    return DLL


if __name__ == "__main__":
    print(build(force="--force" in sys.argv))
