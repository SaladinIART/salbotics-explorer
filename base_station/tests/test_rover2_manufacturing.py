"""The CAD mistakes found on 2026-12-28 stay fixed (product/rover/E6_MANUFACTURING.md, M1 to M6): no two parts in the same
place, also inside one moving group; every solid valid; the balance bar's bolt has its holes; every countersunk head has
its countersink, in the CAD and marked in the laser files; and the make-or-buy page agrees with the CAD."""
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CAD = json.loads((ROOT / "cad/rover/out/rover2_checks.json").read_text(encoding="utf-8"))
QUOTE = ROOT / "cad/rover/out/quote2"
PAGE = (ROOT / "product/rover/E6_MANUFACTURING.md").read_text(encoding="utf-8")
BUY = (ROOT / "product/rover/E6_MAKE_OR_BUY.md").read_text(encoding="utf-8")


def entities(name, kind, layer):
    rows = [s.strip() for s in (QUOTE / f"{name}_flat.dxf").read_text(encoding="utf-8").splitlines()]
    out = []
    for i in range(len(rows) - 3):
        if rows[i] == "0" and rows[i + 1] == kind and rows[i + 3] == layer:
            e, j = {}, i + 2
            while rows[j] != "0":
                e[rows[j]] = rows[j + 1]
                j += 2
            out.append(e)
    return out


def test_no_two_parts_in_the_same_place():
    a = CAD["all_pairs"]
    assert CAD["checks"]["no_clash_between_any_two_parts"] and a["clashes"] == []
    assert a["parts"] > 300 and a["near_pairs"] > 1000
    assert CAD["checks"]["solids_valid"] and CAD["invalid_solids"] == []


def test_the_balance_bar_bolt_has_its_holes():
    d = [round(2 * float(e["40"]), 2) for e in entities("diff_bracket", "CIRCLE", "CUT")]
    assert sorted(d) == [2.5, 2.5, 2.5, 2.5, 3.3]              # 4 x M3 and one M4, at their tap drills
    assert 4.5 in [round(2 * float(e["40"]), 2) for e in entities("deck", "CIRCLE", "CUT")]
    bolt = next(r for r in CAD["fasteners"]["rows"] if r["what"] == "balance-bar pivot bolt")
    assert bolt["item"] == "ISO 4762 M4 x 25" and bolt["ok"]


def test_every_countersunk_head_has_a_countersink():
    s = CAD["countersinks"]
    heads = sum(1 if r["side"] == "both" else 2 for r in CAD["fasteners"]["rows"] if r["item"].startswith("ISO 10642"))
    assert s["cut"] == s["expected"] == heads == 82                # 66 in the plates, 16 in the bought servo discs (D-051)
    marked = 0
    for name, f in CAD["flats"].items():
        n = len(f["countersinks"])
        assert len(entities(name, "LINE", "CSK")) == 2 * n, name   # a cross in each hole, on its own layer
        marked += n * f["qty_per_rover"]
    assert marked == 66


def test_the_servo_turns_the_wheel():
    """M7 (D-051): the old servo arm gripped nothing, and stood still while the wheel steered."""
    fits = json.loads((ROOT / "cad/rover/out/rover2_fits.json").read_text(encoding="utf-8"))
    assert fits["checks"]["steering_grips_hold_the_servo"] and fits["checks"]["thin_nut_under_its_proof_load"]
    assert len(fits["grips_nm"]) == 2 and all(low >= 1.5 * 1.08 for _name, low, _high in fits["grips_nm"])
    rows = [r for r in CAD["fasteners"]["rows"] if r["joint"] == "J38"]
    assert all(r["ok"] and r["group"] in ("kn_R", "kn_F") for r in rows)          # they turn with the wheel plate
    qty = lambda what: sum(1 if r["side"] == "both" else 2 for r in rows if what in r["what"])
    assert (qty("to clamp"), qty("centre screw"), qty("clamp screw")) == (16, 4, 4)


def test_the_pages_agree_with_the_cad():
    assert all(f"| M{i} " in PAGE or f"### M{i}" in PAGE for i in range(1, 8)) and "66 countersunk" in PAGE
    for pic in re.findall(r"\(fix_img/([\w.]+)\)", PAGE):
        assert (ROOT / "product/rover/fix_img" / pic).exists(), pic
    n = {}
    for f in CAD["flats"].values():
        t = f["material"].split(" ")[0]
        n[t] = n.get(t, 0) + f["qty_per_rover"]
    assert n == {"1.5": 1, "2.0": 3, "3.0": 6, "4.0": 35, "5.0": 1, "6.0": 12, "7.0": 6, "10.0": 8, "20.0": 2}
    assert "**nine thicknesses**" in BUY and "| 35 |" in BUY and "| 12 |" in BUY
    hw = json.loads((ROOT / "cad/rover/out/rover2_hardware.json").read_text(encoding="utf-8")) if (
        ROOT / "cad/rover/out/rover2_hardware.json").exists() else None
    if hw:
        assert f"RM {hw['total_rm']:.2f}" in BUY
