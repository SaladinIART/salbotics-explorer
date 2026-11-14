"""CP-P8 (D-023): the SalboticsRobot student library: public API, examples, Arduino IDE zip."""
import importlib.util
import json
import re
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FW = ROOT / "firmware"
LIB = FW / "lib" / "SalboticsRobot"
HEADER = (LIB / "src" / "SalboticsRobot.h").read_text(encoding="utf-8")
CPP = (LIB / "src" / "SalboticsRobot.cpp").read_text(encoding="utf-8")
EXAMPLES = {d.name: (d / f"{d.name}.ino").read_text(encoding="utf-8")
            for d in sorted((LIB / "examples").iterdir()) if d.is_dir()}
spec = importlib.util.spec_from_file_location("mkzip", FW / "tools" / "make_arduino_zip.py")
MKZIP = importlib.util.module_from_spec(spec)
spec.loader.exec_module(MKZIP)

# public methods: name -> declared in the class
API = set(re.findall(r"^\s+(?:bool|void|float|int|long|const char\*)\s+(\w+)\(", HEADER, re.M))


def test_the_planned_examples_exist():
    # CP-P8's six, plus BatteryTest for the FYP guide's experiment 6 (CP-P11) and Forklift (CP-F3)
    assert set(EXAMPLES) == {"SquareDrive", "WallFollow", "ObstacleAvoid", "LineFollow", "DataLog", "Dashboard",
                             "BatteryTest", "Forklift"}


def test_every_public_function_is_implemented():
    assert {"begin", "update", "wait", "go", "turn", "startGo", "startTurn", "busy", "drive", "stop", "followLine",
            "distance", "x", "y", "heading", "logToSerial", "paused"} <= API
    for name in API:
        assert re.search(rf"SalboticsRobot::{name}\(", CPP), name
    assert "SalboticsRobot robot;" in CPP and "extern SalboticsRobot robot;" in HEADER


def test_examples_use_only_the_public_api_and_keep_the_robot_running():
    for name, src in EXAMPLES.items():
        used = set(re.findall(r"\brobot\.(\w+)\(", src))
        assert used <= API, (name, used - API)
        assert "robot.begin()" in src, name
        assert "robot.update()" in src, name                 # loop() keeps safety, console and dashboard alive
        assert not re.search(r"\bdelay\(", src), name        # robot.wait() instead: delay() would freeze the robot
        assert "Try this:" in src and "// Why:" in src, name  # every example teaches something


def test_students_never_see_the_internal_names():
    seen = [HEADER, (LIB / "README.md").read_text(encoding="utf-8"),
            (LIB / "library.properties").read_text(encoding="utf-8")] + list(EXAMPLES.values())
    for text in seen:
        assert not re.search(r"rover|torquelab", text, re.I)
    assert "Salbotics robot, SalboticsRobot library" in CPP          # the console banner


def test_versions_agree():
    props = re.search(r"^version=(\S+)", (LIB / "library.properties").read_text(encoding="utf-8"), re.M).group(1)
    assert props == json.loads((LIB / "library.json").read_text(encoding="utf-8"))["version"]
    assert f'#define SALBOTICS_ROBOT_VERSION "{props}"' in HEADER
    assert "depends=VL53L0X" in (LIB / "library.properties").read_text(encoding="utf-8")


def test_arduino_zip_has_the_library_and_the_logic_headers(tmp_path):
    out = MKZIP.build(tmp_path / "lib.zip")
    names = set(zipfile.ZipFile(out).namelist())
    assert "SalboticsRobot/library.properties" in names and "SalboticsRobot/src/SalboticsRobot.h" in names
    for h in (FW / "lib" / "rover_core" / "src").glob("*.h"):
        assert f"SalboticsRobot/src/{h.name}" in names, h.name      # the Arduino IDE only searches the library
    for ex in EXAMPLES:
        assert f"SalboticsRobot/examples/{ex}/{ex}.ino" in names
    includes = set(re.findall(r'#include "(\w+\.h)"', CPP))
    assert {f"SalboticsRobot/src/{i}" for i in includes} <= names


def test_ci_builds_every_example():
    wf = (ROOT / ".github" / "workflows" / "firmware.yml").read_text(encoding="utf-8")
    assert "python firmware/tools/build_examples.py" in wf
    assert "[env:example]" in (FW / "platformio.ini").read_text(encoding="utf-8")
