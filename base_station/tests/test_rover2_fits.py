"""CP-E5a: Explorer 6 fits and running gaps: the bearings run on shoulder bolts and ground shafts, the seats are a
slide fit (owner: 16H7 + retaining compound), every running gap holds in the worst case, the kingpin nut clears the
tyre, and the inputs are labelled."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
F = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_fits.json").read_text(encoding="utf-8"))
CAD = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))


def test_all_fit_checks_pass():
    assert F["all_ok"], F["checks"]


def test_bearing_seat_and_shafts():
    by = {f["fit"]: f for f in F["fits"]}
    seat = by["Bearing OD in the corner head seat"]
    assert seat["hole"].startswith("22H7") and seat["kind"] == "clearance" and seat["clear_max_um"] <= 30
    assert "f9" in by["Bearing bore on the shoulder bolt"]["shaft"]
    assert "tube" in by["Pivot bearing bore on the hollow shaft"]["shaft"]   # D-039


def test_running_gaps_worst_case():
    running = [s for s in F["stacks"] if isinstance(s["worst_mm"], float)]
    assert len(running) >= 4 and all(s["worst_mm"] >= 0.2 for s in running)
    # D-039 reopened (CP-P1b): the pivot's gaps are read from the CAD's solids, 2 mm to the wall and 1 mm hub to hub
    g = {s["gap"]: s["nominal_mm"] for s in running}
    assert g["Tray wall to the rear hub"] == CAD["static_gaps_mm"]["wall_to_rear_hub"] == 2.0
    assert g["Rear hub to the front hub"] == CAD["static_gaps_mm"]["rear_hub_to_front_hub"] == 1.0


def test_the_pivot_bearings_are_the_wider_pair():
    b = CAD["inputs"]["pivot_bearing"]["value"]
    assert (b["d"], b["D"], b["B"]) == (25.0, 42.0, 9.0)
    st = {r[0]: r[1:] for r in CAD["layout_mm"]["pivot_stack_y"]}
    assert st["two 61905 bearings, rear hub"] == [102.0, 120.0] and st["two 61905 bearings, front hub"] == [121.0, 140.0]
    for flat in ("rocker_ring_L", "front_ring", "rocker_L", "front_arm_L", "front_doubler_L", "rocker_doubler_L"):
        assert 42.0 in CAD["flats"][flat]["reamed"], flat       # laser 41, bored 42H7 with its hub
    assert CAD["flats"]["rocker_block"]["reamed"] == [25.0]


def test_the_bogie_turns_on_two_6201():
    # CP-P1e: 6201 pair against the bogie plate, seat bored in the two rings, a turned bolt in the front arm
    b = CAD["inputs"]["bogie_bearing"]["value"]
    assert (b["d"], b["D"], b["B"]) == (12.0, 32.0, 10.0)
    st = {r[0]: r[1:] for r in CAD["layout_mm"]["pivot_stack_y"]}
    assert st["two 6201 bearings, bogie hub"] == st["two bogie hub rings (10 mm)"] == [167.0, 187.0]
    rings = [f for k, f in CAD["flats"].items() if k.startswith("bogie_ring")]
    assert len(rings) == 4 and all(32.0 in f["reamed"] for f in rings)
    assert 10.0 in CAD["flats"]["front_arm_L"]["reamed"] and 10.0 in CAD["flats"]["front_dbl_b"]["reamed"]


def test_shoulder_bolts_in_the_cad():
    assert CAD["inputs"]["shoulder_bolt"]["source"].startswith("Supplier-published")
    rows = [r for r in CAD["fasteners"]["rows"] if r["item"].startswith("ISO 7379")]
    assert sum(1 for r in rows if "8 x 20" in r["item"]) == 3 and len(rows) == 3
    assert CAD["static_gaps_mm"]["kingpin_nut_to_tyre"] >= CAD["inputs"]["clear_min_mm"]["value"]
    assert CAD["all_ok"]
