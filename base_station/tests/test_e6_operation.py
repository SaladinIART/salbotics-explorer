"""CP-V5: the operation flowcharts stay traced to real functions and constants in the firmware."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DOC = (ROOT / "product/rover/E6_OPERATION.md").read_text(encoding="utf-8")
FW = "\n".join(p.read_text(encoding="utf-8") for p in [
    *(ROOT / "firmware/lib/rover_core/src").glob("*.h"),
    ROOT / "firmware/lib/SalboticsRobot/src/SalboticsRobot.cpp",
    ROOT / "firmware/drive_board/main.cpp"])


def test_six_charts_each_traced():
    secs = re.split(r"^## ", DOC, flags=re.M)[1:7]
    assert len(secs) == 6
    for s in secs:
        assert "```mermaid" in s, s[:40]
        assert "Traced to:" in s, s[:40]


def test_every_traced_function_exists():
    names = set()
    for line in re.findall(r"Traced to:(.*?)(?:\n\n|$)", DOC, flags=re.S):
        names |= set(re.findall(r"`(?:[\w:]+::)?(\w+)\(\)`", line))
    assert len(names) >= 20
    missing = [n for n in names if not re.search(rf"\b{n}\s*\(", FW)]
    assert not missing, missing


def test_every_question_defined_once_and_used():
    used = set(re.findall(r"\?Q(\d+)", DOC))
    rows = re.findall(r"^\| Q(\d+) \|", DOC, flags=re.M)
    assert len(rows) == len(set(rows))
    assert used == set(rows)
    assert sorted(map(int, rows)) == list(range(1, len(rows) + 1))


def test_constants_named_exist():
    for c in re.findall(r"`(k[A-Z]\w+)`", DOC):
        assert re.search(rf"\b{c}\b", FW), c


def test_d040_gaps_listed():
    gaps = re.findall(r"^\| (E\d+) \|", DOC, flags=re.M)
    assert {"E1", "E2"} <= set(gaps)
    assert "Flat, Rough, Slope, Kerb" in DOC


def test_cp_v8a_redraw_shows_the_new_stops():
    # charts 1, 2, 4 and 5 follow the CP-V8a code: reset latch, held tilt, self-test flag, board output fault
    for w in ["reset needed", "kOutputFault", "kWheelReversed", "under 27 deg", "20 %", "self-test flag",
              "no Explorer 6 job yet", "hardware watchdog"]:
        assert w.lower() in DOC.lower(), w
    assert DOC.count("**done (CP-V8a)**") >= 10
