"""Explorer 6 in the simulator, from a fresh copy of this repository, with one command.

    python start.py              sets up what is missing, checks it, then opens the simulator (flat floor)
    python start.py slope        another scene: flat rough slope kerb steep rooms twins corridor
    python start.py --check      sets up and checks, opens nothing (do this on every classroom PC the day before)

Windows and Linux (a macOS build exists, not tried); Python 3.10 or newer (the project is tested with 3.12 and 3.13). The first start needs an internet
connection and a few minutes. Everything goes into the folder .venv here; delete that folder to undo it.
The robot on screen is simulated, but the program inside it is the robot's real firmware.
"""
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
VENV = ROOT / ".venv"
PY = VENV / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
NEEDS = ["mujoco==3.17.0", "ziglang==0.17.1", "numpy", "matplotlib"]        # as base_station/requirements.txt and GitHub's checks
SCENES = ("flat", "rough", "slope", "kerb", "steep", "rooms", "twins", "corridor")
HAVE = "import mujoco, ziglang, numpy, matplotlib, glfw; assert mujoco.__version__ == '3.17.0'"


def step(n, text):
    print(f"[{n}/4] {text}", flush=True)


def stop(why, fix):
    raise SystemExit(f"\nStopped: {why}\nWhat to do: {fix}")


def check():
    """The real firmware drives and stops the simulated robot, without a window. Runs inside .venv."""
    sys.path.insert(0, str(ROOT / "sim" / "sil"))
    from sil import SilRobot
    r = SilRobot()
    if "motion allowed" not in r.console("reset", 0.5):
        stop("the firmware did not accept 'reset'.", "send us the lines above (CONTRIBUTING.md).")
    r.run(3.0, every=0.2, each=lambda s: s.L.sil_console(b"vel 0.3 0"))
    went = r.speed()
    r.console("stop", 1.0)
    if not 0.25 < went < 0.35 or abs(r.speed()) > 0.02:
        stop(f"asked for 0.30 m/s, got {went:.2f}; after stop {r.speed():.2f}.", "send us these numbers (CONTRIBUTING.md).")
    print(f"      Asked for 0.30 m/s: the robot drove {went:.2f}, then stopped.")


def main(args):
    if sys.version_info < (3, 10):
        stop(f"this is Python {sys.version.split()[0]}.", "install Python 3.12 from python.org, then try again.")
    scene = next((a for a in args if not a.startswith("-")), "flat")
    if scene not in SCENES:
        stop(f"there is no scene '{scene}'.", "choose one of: " + " ".join(SCENES))
    if "--inside" in args:
        return check()
    t = time.time()
    step(1, "Python environment" + (" (already there)" if PY.exists() else ": making .venv"))
    if not PY.exists() and subprocess.run([sys.executable, "-m", "venv", str(VENV)]).returncode:
        stop("Python could not make .venv.", "on Ubuntu or Debian: sudo apt install python3-venv; then delete .venv and try again.")
    if subprocess.run([str(PY), "-c", HAVE], capture_output=True).returncode:
        step(2, "Packages: installing (the first time only, a few minutes)")
        if subprocess.run([str(PY), "-m", "pip", "install", "--disable-pip-version-check", "-q", *NEEDS]).returncode:
            stop("the packages could not be installed.", "check the internet connection, or a school proxy, and try again.")
    else:
        step(2, "Packages (already there)")
    step(3, "Firmware: building it for this computer, then a short test drive")
    if subprocess.run([str(PY), str(ROOT / "start.py"), "--inside"]).returncode:
        stop("the test drive failed.", "read the lines above. If they do not help, send them to us (CONTRIBUTING.md).")
    if "--check" in args:
        return print(f"[4/4] Ready ({time.time() - t:.0f} s). Start with: python start.py")
    step(4, f"Opening the simulator: {scene}. The keys are listed in its window.")
    return subprocess.run([str(PY), str(ROOT / "sim" / "sil" / "demo.py"), scene]).returncode


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
