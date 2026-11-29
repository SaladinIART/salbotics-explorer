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
    seat = by["Bearing OD in the arm seat"]
    assert seat["hole"].startswith("16H7") and seat["kind"] == "clearance" and seat["clear_max_um"] <= 30
    assert "f9" in by["Bearing bore on the shoulder bolt"]["shaft"]
    assert "tube" in by["Pivot bearing bore on the hollow shaft"]["shaft"]   # D-039


def test_running_gaps_worst_case():
    running = [s for s in F["stacks"] if isinstance(s["worst_mm"], float)]
    assert len(running) >= 4 and all(s["worst_mm"] >= 0.2 for s in running)
    knee = next(s for s in running if "3 mm knee gap" in s["gap"])   # D-039: the 6705 pivot, 3 mm spacer
    assert knee["nominal_mm"] == 3.0


def test_shoulder_bolts_in_the_cad():
    assert CAD["inputs"]["shoulder_bolt"]["source"].startswith("Supplier-published")
    rows = [r for r in CAD["fasteners"]["rows"] if r["item"].startswith("ISO 7379")]
    assert sum(1 for r in rows if "8 x 12" in r["item"]) == 3 and sum(1 for r in rows if "8 x 40" in r["item"]) == 1
    assert CAD["static_gaps_mm"]["kingpin_nut_to_tyre"] >= CAD["inputs"]["clear_min_mm"]["value"]
    assert CAD["all_ok"]
