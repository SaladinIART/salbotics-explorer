"""CP-B1: crawler 2B's CAD keeps the CP-W1 / W2 design (gap, wheels, magnet), fits, weighs under the limit and the
magnet still holds the drawn crawler."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
C = json.loads((ROOT / "cad" / "rover" / "out" / "crawler_checks.json").read_text(encoding="utf-8"))
ADH = json.loads((ROOT / "sim" / "out" / "crawler_adhesion.json").read_text(encoding="utf-8"))
DRV = json.loads((ROOT / "sim" / "out" / "crawler_drive.json").read_text(encoding="utf-8"))
LABELS = ("Owner", "Design", "Assumption", "Supplier-published", "Calculated")


def test_inputs_labelled_and_from_the_studies():
    for k, v in C["inputs"].items():
        assert v["source"].startswith(LABELS), k
    assert C["inputs"]["wheel_d_mm"]["value"] == DRV["wheels"]["wheel_d_mm"]
    assert C["inputs"]["gap_mm"]["value"] == ADH["inputs"]["gap_mm"]["value"]
    assert C["inputs"]["plate"]["value"]["t"] == 3.0                     # owner: 3 mm aluminium


def test_all_checks_pass():
    assert C["all_ok"], C["checks"]
    assert C["clashes"] == {} and C["weld"]["hits"] == []
    assert C["gaps_mm"]["magnet_to_wall_mm"] == C["inputs"]["gap_mm"]["value"]


def test_mass_and_the_magnet_with_the_drawn_crawler():
    assert C["mass"]["total_g"] <= C["inputs"]["mass_limit_g"]["value"]
    p = C["peel_with_cad_mass"]
    assert p["magnet_pull_n"] >= p["need_n"] == max(p["slide_n"], p["peel_n"])


def test_flats_exist():
    for n in ("crawler_plate", "crawler_keeper"):
        dxf = (ROOT / "cad" / "rover" / "out" / "quote2" / f"{n}_flat.dxf").read_text(encoding="utf-8")
        assert "CUT" in dxf and C["flats"][n]["ok"]
