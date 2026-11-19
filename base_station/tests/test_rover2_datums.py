"""CP-E3: Explorer 6 datum and fit plan: every CAD part is in a classed joint and a build step, every number is
labelled, the slots take up their tolerances, the angle sensors stay centred, and every screw can be reached when
it is fitted."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
D = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_datums.json").read_text(encoding="utf-8"))
LABELS = ("Owner", "Design", "Assumption", "Supplier-published", "Calculated")
CLASSES = {"FIX-DOWEL", "FIX-SEAT", "FIX-ROD", "FIX-JIG", "PIN", "FLOAT-JIG", "THREAD", "FLOAT"}


def test_every_part_has_a_joint_and_a_step():
    assert D["coverage"]["no_joint"] == [] and D["coverage"]["no_step"] == []
    assert D["coverage"]["parts"] >= 99


def test_every_joint_is_classed_with_a_datum():
    for j in D["joints"]:
        assert j["class"] in CLASSES and j["datum"] and j["why"] and j["tool"], j["id"]


def test_tolerances_are_labelled():
    for k, (v, label) in D["tolerances"].items():
        assert label.startswith(LABELS), k


def test_oblong_holes_take_up_their_mismatch():
    for j in D["joints"]:
        if "oblong" in j:
            o = j["oblong"]
            assert o["length_mm"] >= o["width_mm"] + 2 * o["takes_up_mm"] - 1e-9, j["id"]


def test_every_screw_reachable_at_fit():
    assert D["access"] and all(a["ok_at_fit"] for a in D["access"])


def test_all_checks_pass():
    assert D["all_ok"], D["checks"]
