"""Carrier PCB rev 1 layout and fab pack (CP-P4, D-023): deck fit, copper widths, DRC report, fab files current."""
import csv
import importlib.util
import json
import math
import re
import sys
import zipfile
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
PCB_DIR = ROOT / "product" / "rover" / "pcb"
sys.path.insert(0, str(PCB_DIR))
spec = importlib.util.spec_from_file_location("layout", PCB_DIR / "layout.py")
L = importlib.util.module_from_spec(spec)
spec.loader.exec_module(L)
C = L.C
ROVER = json.loads((ROOT / "cad" / "rover" / "rover.json").read_text(encoding="utf-8"))


def test_every_part_is_placed_once():
    assert set(L.PLACE) == set(C.PARTS)
    pcb = (PCB_DIR / "carrier.kicad_pcb").read_text(encoding="utf-8")
    refs = re.findall(r'\(property "Reference" "([^"]+)"', pcb)
    assert sorted(refs) == sorted(list(C.PARTS) + list(L.MDD3A_MOUNTS) + [f"H{i}" for i in range(1, 5)])


def test_mounting_holes_sit_on_the_deck_grid():
    assert L.DECK_PITCH == ROVER["pack_interface"]["pitch_mm"]
    assert len(L.MOUNT_HOLES) == 4
    for x, y in L.MOUNT_HOLES:
        assert L.on_grid(x, y)
        assert L.BOARD["x0"] + 3 <= x <= L.BOARD["x1"] - 3 and L.BOARD["y0"] + 3 <= y <= L.BOARD["y1"] - 3
        assert math.hypot(x, y) >= 15.0            # the deck grid skips holes next to the cable hole


def test_board_fits_the_deck_and_clears_the_columns():
    hx, hy = ROVER["body"]["length_mm"] / 2, ROVER["body"]["outer_width_mm"] / 2
    assert -hx < L.BOARD["x0"] and L.BOARD["x1"] < hx and -hy < L.BOARD["y0"] and L.BOARD["y1"] < hy
    washer_r = 3.5                                   # Assumption: M3 washer 7 mm on the column bolts
    for cx, cy in ROVER["two_deck"]["columns_xy"]:
        dx = max(L.BOARD["x0"] - cx, 0, cx - L.BOARD["x1"])
        dy = max(L.BOARD["y0"] - cy, 0, cy - L.BOARD["y1"])
        assert math.hypot(dx, dy) >= washer_r + 1.0, (cx, cy)
    w, h = L.board_size()
    assert (w, h) == (160.0, 106.0)


def test_cable_cut_clears_the_deck_hole():
    import importlib
    sys.path.insert(0, str(ROOT / "cad" / "rover"))
    FT = importlib.import_module("features")
    deck_hole = next(f for f in FT.deck_features(ROVER) if f["what"] == "cable hole")
    cx, cy, r = L.CABLE_CUT
    assert (cx, cy) == (deck_hole["x"], deck_hole["y"]) and r >= deck_hole["d"] / 2 + 0.5
    assert L.CABLE_KEEPOUT_R > r


def test_mdd3a_mounts_match_the_datasheet_and_stay_on_the_board():
    w, h = L.MDD3A_SIZE
    assert (w, h) == (48.26, 41.66)
    fp = (PCB_DIR / "Salbotics.pretty" / "MDD3A_mount.kicad_mod").read_text(encoding="utf-8")
    holes = re.findall(r"np_thru_hole circle \(at ([-\d.]+) ([-\d.]+)\)", fp)
    assert sorted({abs(float(a)) for a, _ in holes}) == [43.18 / 2] and sorted({abs(float(b)) for _, b in holes}) == [36.58 / 2]
    boxes = []
    for x, y, _, _ in L.MDD3A_MOUNTS.values():
        x0, x1, y0, y1 = x - w / 2, x + w / 2, y - h / 2, y + h / 2
        assert L.BOARD["x0"] <= x0 and x1 <= L.BOARD["x1"] and L.BOARD["y0"] <= y0 and y1 <= L.BOARD["y1"]
        boxes.append((x0, x1, y0, y1))
    a, b = boxes
    assert a[3] <= b[2] or b[3] <= a[2]               # the two MDD3As do not overlap


def test_power_copper_is_wide_enough():
    rows = L.power_track_rows()
    assert all(ok for *_, ok in rows)
    assert max(r[2] for r in rows) == C.CURRENTS[0][1] == 8.2
    for net, w, amps, pts in L.POWER_TRACKS:
        assert net in C.nets() and len(pts) >= 2


def test_polarity_follows_the_kicad_footprints():
    assert C.PARTS["J1"][2] == ["BAT-", "BAT+"]          # KiCad XT30PW-M: pad 2 is marked +
    assert C.PARTS["D1"][2][0] == "K" and C.PARTS["D2"][2][0] == "K"   # KiCad diodes: pad 1 is the cathode
    assert C.MDD3A == ["M1A", "M1B", "5VO", "GND", "M2A", "M2B"]


def test_drc_report_is_clean():
    d = L.drc_summary()
    assert d["errors"] == 0 and d["unconnected"] == 0
    assert set(d["warnings"]) <= {"silk_overlap", "silk_over_copper", "silk_edge_clearance"}


def test_gerber_zip_has_every_layer():
    names = zipfile.ZipFile(PCB_DIR / "fab" / "carrier_rev1_gerbers.zip").namelist()
    for part in ("F_Cu", "B_Cu", "F_Mask", "B_Mask", "F_Silkscreen", "B_Silkscreen", "Edge_Cuts", "PTH.drl",
                 "NPTH.drl"):
        assert any(part in n for n in names), part
    assert (PCB_DIR / "carrier.step").stat().st_size > 100_000


def test_assembly_files_cover_every_part_once():
    with open(L.BOM_FILE, encoding="utf-8", newline="") as f:
        bom = list(csv.DictReader(f))
    refs = [r for row in bom for r in row["Designator"].split(",")]
    assert sorted(refs) == sorted(C.PARTS)
    assert sum(int(r["Quantity"]) for r in bom) == len(C.PARTS)
    with open(L.CPL_FILE, encoding="utf-8", newline="") as f:
        cpl = list(csv.DictReader(f))
    assert sorted(r["Designator"] for r in cpl) == sorted(C.PARTS)


def test_quote_feeds_the_cost_files():
    rows = {n: (rm, per) for n, _, _, rm, per in L.quote_rows()}
    assert set(rows) == {5, 50} and rows[50][1] < rows[5][1]
    cc = L.carrier_cost()
    assert cc["rm_50"] <= cc["rm_10"] <= cc["rm_1"]
    kit = {r["item"]: r for r in csv.DictReader(open(ROOT / "product" / "rover" / "kit_bom.csv", encoding="utf-8"))}
    k = next(v for n, v in kit.items() if n.startswith("Salbotics carrier PCB"))
    assert [float(k[c]) for c in ("rm_1", "rm_10", "rm_50")] == pytest.approx([cc["rm_1"], cc["rm_10"], cc["rm_50"]])
    bom = {r["item"]: r for r in csv.DictReader(open(ROOT / "product" / "rover" / "bom.csv", encoding="utf-8"))}
    b = next(v for n, v in bom.items() if n.startswith("Salbotics carrier PCB rev 1"))
    assert float(b["total_rm"]) == pytest.approx(rows[5][0], abs=0.01)
    p = next(v for n, v in bom.items() if n.startswith("Carrier PCB parts for 1 board"))
    assert float(p["total_rm"]) == pytest.approx(L.board_parts_rm())


def test_generated_documents_are_current():
    assert L.DOC_FILE.read_text(encoding="utf-8") == L.markdown()
    assert L.BOM_FILE.read_text(encoding="utf-8") == L.jlc_bom()
    assert L.CPL_FILE.read_text(encoding="utf-8") == L.jlc_cpl()
