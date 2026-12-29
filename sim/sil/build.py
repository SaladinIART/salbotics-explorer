"""Build the Explorer 6 firmware as a library for the simulator (CP-V11a, D-040; Windows, Linux and macOS since 2026-12-29).

    python sim/sil/build.py      -> sim/sil/build/e6_sil.dll, .so or .dylib (rebuilt only when a source is newer)

One library: the real brain firmware (firmware/lib/SalboticsRobot/src/SalboticsRobot.cpp, unchanged) with its rover_core
headers, the real drive board logic (drive_core.h), and sim/sil/sil_hw.cpp (the Arduino stubs and the C interface).
Compiler: zig's clang (native.py; the one the native firmware tests use), C++17 as the ESP32 build.
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SIL = ROOT / "sim" / "sil"
sys.path.insert(0, str(SIL))
import native as N  # noqa: E402

FW = ROOT / "firmware" / "lib"
DLL = SIL / "build" / f"e6_sil{N.SUFFIX}"
SOURCES = [FW / "SalboticsRobot" / "src" / "SalboticsRobot.cpp", SIL / "sil_hw.cpp"]
DEPS = SOURCES + [SIL / "sil_export.h"] + list((SIL / "stubs").rglob("*.h")) + \
    list((FW / "rover_core" / "src").glob("*.h")) + list((FW / "SalboticsRobot" / "src").glob("*.h"))
INCLUDES = [SIL / "stubs", SIL, FW / "rover_core" / "src", FW / "SalboticsRobot" / "src"]
FLAGS = ["-Wall", "-Wno-unused-function", "-Wno-unused-variable", "-Wno-unused-but-set-variable"]


def build(force=False):
    return N.build(DLL, SOURCES, INCLUDES, DEPS, FLAGS, force)


if __name__ == "__main__":
    print(build(force="--force" in sys.argv))
