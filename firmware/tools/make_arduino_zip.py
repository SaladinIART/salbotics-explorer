"""Package the SalboticsRobot library as an Arduino IDE .zip (CP-P8).

    python firmware/tools/make_arduino_zip.py          -> firmware/dist/SalboticsRobot-<version>.zip
In PlatformIO the library finds the tested logic headers in firmware/lib/rover_core by itself; the Arduino IDE only
looks inside the library folder, so the zip copies those headers into its src/. Install in the Arduino IDE with
Sketch > Include Library > Add .ZIP Library.
"""
import re
import sys
import zipfile
from pathlib import Path

FW = Path(__file__).resolve().parents[1]
LIB = FW / "lib" / "SalboticsRobot"
CORE = FW / "lib" / "rover_core" / "src"
DIST = FW / "dist"


def version() -> str:
    return re.search(r"^version=(\S+)", (LIB / "library.properties").read_text(encoding="utf-8"), re.M).group(1)


def entries():
    """(path inside the zip, file on disk), sorted."""
    out = []
    for f in sorted(LIB.rglob("*")):
        if f.is_file():
            out.append((f"SalboticsRobot/{f.relative_to(LIB).as_posix()}", f))
    for f in sorted(CORE.glob("*.h")):
        out.append((f"SalboticsRobot/src/{f.name}", f))
    names = [n for n, _ in out]
    assert len(names) == len(set(names)), "a rover_core header has the same name as a library file"
    return out


def build(dest: Path = None) -> Path:
    dest = dest or DIST / f"SalboticsRobot-{version()}.zip"
    dest.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(dest, "w", zipfile.ZIP_DEFLATED) as z:
        for name, f in entries():
            z.write(f, name)
    return dest


if __name__ == "__main__":
    out = build(Path(sys.argv[1]) if len(sys.argv) > 1 else None)
    print(f"wrote {out} ({len(entries())} files)")
