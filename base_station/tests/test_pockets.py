"""CP-M5/M6: the pockets drawn from the CP-M4 density maps: each pocketed laser part carries its pockets, keeps the
pocket web rule (max(1.5 t, 4 mm) to any hole, edge or other pocket; 2 t + r to a bend, by the flats' own check),
and the pocketed parts stay inside the stress and deflection rules (out/rover2_fea.json)."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "cad" / "rover" / "out"
CAD = json.loads((OUT / "rover2_checks.json").read_text(encoding="utf-8"))
FEA = json.loads((OUT / "rover2_fea.json").read_text(encoding="utf-8"))
POCKETS = {"head_rocker": 1, "head_bogie": 1, "knuckle": 2,   # CP-M5: pockets per part (D-043: the 7 mm knuckle keeps its two upper windows)
           "rocker": 1, "bogie": 2, "diff_bar": 2}                                  # CP-M6


def flats(base):
    return {k: f for k, f in CAD["flats"].items() if k in (base, base + "_L", base + "_R")}


def test_pockets_drawn_and_web_rule_kept():
    for base, n in POCKETS.items():
        fs = flats(base)
        assert fs, base
        for k, f in fs.items():
            assert f["pockets"] == n, k
            assert f["min_pocket_web_mm"] >= f["pocket_web_rule_mm"] - 1e-3 and f["ok"], k


def test_pocketed_parts_pass_fea():
    for p in ("knuckle", "head_rear", "head_bogie", "rocker", "bogie", "diff_bar"):
        r = FEA["parts"][p]
        assert r["ok"], p
