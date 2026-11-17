"""CP-R14 (D-030): the hop module study for rover 2A: labelled sums, the concept fit study, and a recommendation
that follows from the findings."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HOP = json.loads((ROOT / "sim" / "out" / "rover2_hop.json").read_text(encoding="utf-8"))
FIT = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_hop_checks.json").read_text(encoding="utf-8"))
LABELS = ("Owner", "Design", "Assumption", "Supplier-published", "Calculated")


def test_every_input_is_labelled():
    for d in (HOP["inputs"], FIT["inputs"]):
        for k, v in d.items():
            assert v["source"].startswith(LABELS), k


def test_sums_use_the_cad_module_and_the_owner_case():
    assert HOP["inputs"]["module_g"]["value"] == FIT["module_g"]
    assert HOP["inputs"]["stroke_mm"]["value"] == 60.0 and HOP["inputs"]["flight_mm"]["value"] == 50.0
    e = HOP["energy"]
    assert e["stored_j"] > e["work_j"] > 0 and e["peak_force_n"] > e["end_force_n"]


def test_springs_are_the_shortest_safe_pair():
    sp = HOP["springs"]
    assert sp["stress_ok"] and sp["free_mm"] < sp["first_guess"]["free_mm"]
    assert sp["cocked_mm"] > sp["solid_mm"]


def test_cam_motor_has_margin():
    assert HOP["cam"]["margin"] >= 1.2


def test_recommendation_follows_the_findings():
    blockers = HOP["finger_hazard"] or FIT["clashes"] or FIT["tower_above_deck_mm"] > 0 or not HOP["landing"]["knee_ok"]
    assert HOP["worth_fitting"] == (not blockers)
    assert HOP["recommendation"].startswith("Not worth" if blockers else "Worth")
    assert any("lands where it took off" in f for f in HOP["findings"])
