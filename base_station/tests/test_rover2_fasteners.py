"""CP-E4: every Explorer 6 bolt, nut, washer, dowel and e-clip is drawn in its hole, its length fits its stack and
thread, nothing it does not belong to is hit (at rest and over the clash sweep), every screw and nut can be reached
in the build order, and the hardware list is counted from the CAD."""
import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CAD = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
HW = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_hardware.json").read_text(encoding="utf-8"))
ACC = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_access.json").read_text(encoding="utf-8"))
STD = ("ISO 4762", "ISO 7380-1", "ISO 10642", "ISO 7379", "ISO 4032", "ISO 4035", "ISO 10511", "ISO 7089", "ISO 8734", "ISO 6799", "DIN 471")


def test_fasteners_drawn_and_checked():
    f = CAD["fasteners"]
    assert f["drawn"] >= 150 and f["clashes"] == []
    assert CAD["checks"]["fasteners_no_clash"] and CAD["checks"]["fastener_lengths_ok"]
    assert CAD["checks"]["no_clash_over_travel"]                  # the fasteners ride in the sweep with their parts


def test_every_item_is_a_named_standard():
    for r in CAD["fasteners"]["rows"]:
        assert r["item"].startswith(STD) or r["item"].startswith("Turned bogie bolt 12 x 75 (titanium grade 5"), r["item"]   # CP-P1e: turned; D-043


def test_tapped_engagement_and_motor_screws():
    for r in CAD["fasteners"]["rows"]:
        if r["engagement_mm"] is not None:
            assert r["ok"] and r["engagement_mm"] > 0, r
    motor = [r for r in CAD["fasteners"]["rows"] if r["joint"] == "J10"]
    assert len(motor) == 18 and all(r["item"] == "ISO 7380-1 M3 x 8" and r["engagement_mm"] <= 3.0 for r in motor)


def test_left_and_right_dowel_patterns_differ():
    d = [r for r in CAD["fasteners"]["rows"] if r["end"] == "dowel"]
    for j in ("J01", "J03", "J06", "J07"):
        left = sorted(tuple(r["head_p"][i] for i in (0, 2)) for r in d if r["joint"] == j and r["side"] == "L")
        right = sorted(tuple(r["head_p"][i] for i in (0, 2)) for r in d if r["joint"] == j and r["side"] == "Rt")
        assert left and right and left != right, j


def test_access_in_the_build_order():
    assert all(a["key_ok"] and a.get("nut_driver_ok", True) for a in ACC["fasteners"])
    assert all(a["ok_at_fit"] for a in ACC["screws"])


def test_hardware_list_and_bom():
    assert HW["lengths_ok"] and HW["a2_pieces"] > 0 and HW["pieces_drawn"] >= 300
    assert abs(sum(x["total_rm"] for x in HW["drawn"] + HW["not_drawn"]) - HW["total_rm"]) < 0.05
    with (ROOT / "product" / "rover" / "rover2_bom.csv").open(encoding="utf-8") as fh:
        row = next(r for r in csv.DictReader(fh) if r["item"].startswith("Fasteners, dowels"))
    assert abs(float(row["unit_rm"]) - HW["total_rm"]) < 0.01
