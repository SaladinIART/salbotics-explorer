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


def test_stage_sheet_is_current_and_gated():
    ST = BS.ST
    text = (RV / "BENCH_2A_STAGES.md").read_text(encoding="utf-8")
    assert text == ST.sheet()
    S = ST.stages()
    assert [n for n, *_ in S] == list(range(1, 9)) and text.count("**Gate ") == 8 and "**Gate:**" in text
    ids = [r["id"] for _, _, _, rows in S for r in rows]
    assert len(ids) == len(set(ids))
    for n, _, _, rows in S:
        for r in rows:
            assert r["id"].startswith(f"S{n}.") and r["tools"] and r["rule"], r["id"]
            assert r["label"].split(" ")[0].strip(",;:") in ("Calculated", "Supplier-published", "Assumption", "Design", "Owner"), r["id"]
            if r["unit"]:
                assert r["lo"] < r["hi"], r["id"]


def test_stage_expected_values_follow_the_sums():
    ST = BS.ST
    st = ST.steps()
    assert ST.H["rules"]["motor_peak_a"]["value"] == 3.0 and "3.0 A" in st["S2.6"]["expect"]
    assert str(ST.SIZE["drive"]["choice"]["slope_kgcm"]) in st["S2.8"]["expect"]
    assert f"{ST.CAD['mass']['total_g'] / 1000:.2f} kg" in st["S8.1"]["expect"]
    cables = [c["tag"] for c in ST.H["cables"]]
    assert all(any(f"able {t} (" in r["what"] for r in st.values()) for t in cables)       # every cable is buzzed out


def test_stage_commands_exist():
    how = " ".join(r["how"] for r in BS.ST.steps().values())
    for cmd in set(re.findall(r"`(\w+)[^`]*`", how)) - {"BENCH_2A"}:
        assert f'"{cmd}"' in CONSOLE, cmd
