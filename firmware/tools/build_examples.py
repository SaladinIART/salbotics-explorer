"""Build every SalboticsRobot example sketch for the robot's board (CP-P8). Used by CI and locally:

    python firmware/tools/build_examples.py            (needs PlatformIO: `pio` on PATH, or PIO=path)
Each example is copied into a temporary project by `pio ci` with env:example from firmware/platformio.ini.
"""
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

FW = Path(__file__).resolve().parents[1]
LIB = FW / "lib" / "SalboticsRobot"
PIO = os.environ.get("PIO") or shutil.which("pio") or str(Path.home() / ".platformio" / "penv" / "Scripts" / "pio.exe")


def examples():
    return sorted(d for d in (LIB / "examples").iterdir() if (d / f"{d.name}.ino").exists())


def main():
    failed = []
    for ex in examples():
        t = time.time()
        r = subprocess.run([PIO, "ci", str(ex), "--lib", str(LIB), "--lib", str(FW / "lib" / "rover_core"),
                            "-c", str(FW / "platformio.ini"), "-e", "example"], capture_output=True, text=True)
        ok = r.returncode == 0
        print(f"{'OK  ' if ok else 'FAIL'} {ex.name} ({time.time() - t:.0f} s)", flush=True)
        if not ok:
            failed.append(ex.name)
            print("\n".join(ln for ln in (r.stdout + r.stderr).splitlines() if "error" in ln.lower())[-3000:])
    if failed:
        sys.exit(f"examples that do not build: {', '.join(failed)}")
    print(f"all {len(examples())} examples build")


if __name__ == "__main__":
    main()
