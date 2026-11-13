"""CP-P10 (D-023): the wiring manual and cable list must match the carrier PCB, its silkscreen and the manual."""
import csv
import importlib.util
import io
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("wiring", ROOT / "product" / "rover" / "wiring.py")
W = importlib.util.module_from_spec(spec)
spec.loader.exec_module(W)
C, L = W.C, W.L
CABLES = W.cables()
CH2 = (ROOT / "product" / "rover" / "manual" / "02_power_up.md").read_text(encoding="utf-8")


def test_every_carrier_plug_has_exactly_one_cable():
    plugs = {r for r in C.PARTS if r.startswith("J") and r not in ("J7", "J8")}   # J7/J8: the ESP32 sockets
    used = [c["a_ref"] for c in CABLES]
    assert len(used) == len(set(used))
    assert set(used) == plugs - set(W.PACK_PLUGS)      # J14, J19: the forklift pack brings their cables (D-024)
    assert len({c["tag"] for c in CABLES}) == len(CABLES)


def test_carrier_end_pins_are_the_plug_pins():
    for c in CABLES:
        pins = C.PARTS[c["a_ref"]][2]
        ends = [pa for _, _, pa, _ in c["wires"]]
        board = [p for p in ends if not p.startswith("MDD3A ")]
        assert set(board) <= set(pins), (c["tag"], set(board) - set(pins))
        missing = {p for p in pins if f"{c['a_ref']}.{p}" not in C.NO_CONNECT} - set(board)
        assert not missing, (c["tag"], missing)            # every connected pin of the plug has its wire


def test_motor_cables_follow_the_wheel_table():
    for code, drv, ch, enc in C.WHEELS:
        c = next(c for c in CABLES if c["tag"] == f"MOT-{code}")
        assert c["a_ref"] == enc
        power = [pa for _, _, pa, _ in c["wires"] if pa.startswith("MDD3A ")]
        assert power == [f"MDD3A {ch}A", f"MDD3A {ch}B"]
        side = "left" if drv == "J5" else "right"
        assert side in c["a_desc"]


def test_power_cables_are_thick_and_lengths_sensible():
    for c in CABLES:
        if c["tag"] in ("BAT", "SW", "PWR-L", "PWR-R"):
            assert c["awg"] == 18, c["tag"]
        assert c["length_mm"] % 50 == 0 and 150 <= c["length_mm"] <= 500, (c["tag"], c["length_mm"])
    mot = [c["length_mm"] for c in CABLES if c["tag"].startswith("MOT-")]
    assert len(set(mot)) == 1                              # one motor cable part for all 4 wheels


def test_silkscreen_prints_the_cable_tags():
    for c in CABLES:
        assert L.LABELS.get(c["a_ref"]) == c["tag"], c["tag"]


def test_chapter_2_uses_every_cable():
    for c in CABLES:
        assert f"`{c['tag']}`" in CH2, c["tag"]
    assert "WIRING.md" in CH2


def test_generated_files_are_current():
    assert W.DOC.read_text(encoding="utf-8") == W.markdown()
    assert W.CSV.read_text(encoding="utf-8") == W.csv_text()
    rows = list(csv.DictReader(io.StringIO(W.csv_text())))
    assert len(rows) == sum(len(c["wires"]) for c in CABLES)
    doc = W.markdown()
    for heading in ("## 1. Power path", "## 2. Carrier plug map", "## 3. Cable list", "## 5. Checks",
                    "## 6. Optional lesson: crimp a JST-XH cable"):
        assert heading in doc
