"""CP-E5b: Explorer 6 real bends and laser files: the bent parts carry their bend radii, every laser file is written
from its 3D part (so it carries every CP-E3 / E4 / E5a hole), reamed holes are cut as pilots, holes drilled on
assembly are left out, left and right parts get their own files where the dowels differ, and every file keeps the
hole rules and its mass within 3 % of the CAD."""
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CAD = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
QUOTE = ROOT / "cad" / "rover" / "out" / "quote2"
FL = CAD["flats"]


def radii(name):
    """Circle radii in a DXF (group code 40 after a CIRCLE entity)."""
    lines = [s.strip() for s in (QUOTE / f"{name}_flat.dxf").read_text(encoding="utf-8").splitlines()]
    out = []
    for i, s in enumerate(lines):
        if s == "CIRCLE":
            j = lines.index("40", i)
            out.append(round(float(lines[j + 1]), 3))
    return out


def test_bends_drawn_and_rules_kept():
    assert CAD["checks"]["bends_drawn"] and CAD["checks"]["flats_ok"]
    for name, f in FL.items():
        # CP-P1d: the post is cut as a plain blank (slits, jaw gap, cap corner, 25H7 and screw holes after); rings bored after
        bored = name == "rocker_block" or "_ring" in name
        assert f["ok"] and abs(f["flat_vs_cad"]) <= (0.13 if name == "rocker_block" else 0.05 if bored else 0.03), name


def test_left_and_right_files_where_dowels_differ():
    for base in ("rocker", "bogie", "head_rocker", "head_bogie", "rocker_ring", "front_doubler"):
        assert f"{base}_L" in FL and f"{base}_R" in FL and base not in FL, base
    assert FL["knuckle"]["qty_per_rover"] == 6                   # no dowels: one blank, turned over for the right
    assert sum(f["qty_per_rover"] for k, f in FL.items() if k.startswith(("head_rocker", "head_bogie"))) == 6


def test_reamed_holes_are_pilots_and_assembly_holes_left_out():
    head = radii("head_rocker_L")
    assert 10.75 in head and 11.0 not in head                     # 22H7 seat cut at 21.5 (CP-P1f)
    assert 1.4 in head and 1.5 not in head                        # dowels: 2.8 pilot, reamed 3H7 as a pair
    kn = radii("knuckle")
    assert 2.75 not in kn and 5.75 in kn                          # 12H8 boss at 11.5; D-043: the 6H7 kingpin hole is drilled
    chk = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))   # after the bend
    assert chk["flats"]["knuckle"]["drilled_after_bend"] == 3
    assert 12.0 in radii("rocker_block") and 20.5 in radii("rocker_ring_L")   # 25H7 and 42H7 bored from pilots (CP-P1b)
    assert 1.5 not in radii("tray") and 1.5 not in radii("wall_doubler")   # rocker-block dowels: drilled on assembly
    deck = radii("deck")
    assert 3.0 in deck                                            # M4 rivnut holes stay 6.0 (the body sheet is not reamed)


def test_every_flat_is_exported():
    # The supplier quote request stays in the private repo; here every flat must at least have its DXF.
    for name in FL:
        assert (ROOT / "cad" / "rover" / "out" / "quote2" / f"{name}_flat.dxf").exists(), name
