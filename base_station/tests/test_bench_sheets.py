"""Bench sheets (CP-R12, CP-B4, CP-B5): generated, current, and their commands exist in the firmware console."""
import importlib.util
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RV = ROOT / "product" / "rover"
spec = importlib.util.spec_from_file_location("bench_sheets", RV / "bench_sheets.py")
BS = importlib.util.module_from_spec(spec)
spec.loader.exec_module(BS)
CONSOLE = (ROOT / "firmware" / "lib" / "rover_core" / "src" / "rover_console.h").read_text(encoding="utf-8")


def test_sheets_are_current():
    assert (RV / "BENCH_2A.md").read_text(encoding="utf-8") == BS.sheet_2a()
    assert (RV / "BENCH_2B.md").read_text(encoding="utf-8") == BS.sheet_2b()


def test_every_row_has_an_empty_measured_cell_and_a_pass_rule():
    for name in ("BENCH_2A.md", "BENCH_2B.md"):
        for line in (RV / name).read_text(encoding="utf-8").splitlines():
            if re.match(r"\| \d+ \|", line):
                cells = [c.strip() for c in line.strip("|").split("|")]
                assert cells[4] == "" and cells[5], line


def test_commands_exist():
    text = (RV / "BENCH_2A.md").read_text(encoding="utf-8") + (RV / "BENCH_2B.md").read_text(encoding="utf-8")
    how = [line.strip("|").split("|")[2] for line in text.splitlines() if re.match(r"\| \d+ \|", line)]
    cmds = set(re.findall(r"`(\w+)[^`]*`", "\n".join(how)))          # the How column's console commands
    assert cmds >= {"knee", "drive", "go", "turn"}
    for cmd in cmds:
        assert f'"{cmd}"' in CONSOLE, cmd
