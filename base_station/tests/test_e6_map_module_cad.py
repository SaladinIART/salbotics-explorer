"""CP-L7 (D-049): the lidar module's CAD results (cad/rover/build_map_module.py) against the simulator's mounting and the page."""
import ast
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim"))
import e6_lidar as LD  # noqa: E402

C = json.loads((ROOT / "cad" / "rover" / "out" / "map_module_checks.json").read_text(encoding="utf-8"))
DOC = (ROOT / "product" / "rover" / "E6_MAP_PACK.md").read_text(encoding="utf-8")
BASE = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))


def test_every_check_passes_and_the_beam_is_where_the_simulator_has_it():
    assert C["all_ok"] and all(C["checks"].values()) and len(C["checks"]) == 7
    assert [round(v * 1000, 3) for v in LD.MOUNT] == C["beam_mm"]


def test_four_screws_in_the_decks_own_holes():
    src = (ROOT / "cad" / "rover" / "build_rover2.py").read_text(encoding="utf-8")
    assert len(C["screws_xy"]) == 4 and "DECK_HOLES" in src
    assert {(abs(x), abs(y)) for x, y in C["screws_xy"]} == {(140.0, 60.0), (160.0, 60.0)}
    ast.parse((ROOT / "cad" / "rover" / "build_map_module.py").read_text(encoding="utf-8"))


def test_nothing_touches_and_nothing_is_covered():
    t, v = C["travel"], C["view"]
    assert t["poses"] == 315 and not t["clashes"] and t["nearest_moving_part_mm"] >= 3.0 and not C["clashes_at_rest"]
    assert all(C["free"].values()) and len(C["free"]) == 3
    assert not v["blocked_by_the_body"] and v["kerb_150_mm_at_drive_height_deg"] == 0
    assert len(v["level_ground"]) == 3 and all(s["blocked_deg"] == 0 for s in v["level_ground"].values())


def test_the_page_says_what_the_cad_found():
    r, m = C["robot"], C["mass_g"]["total"]
    assert r["mass_g"][0] == BASE["mass"]["total_g"]             # drawn for the robot as it is now
    low = [min(t.values()) for t in r["tips_at_deg"]]
    for text in (f"{m:.0f} g", f"{low[0]} deg to {low[1]} deg", f"{r['com_z_mm'][0]} to {r['com_z_mm'][1]} mm", f"{C['travel']['poses']} poses",
                 f"{C['travel']['nearest_moving_part_mm']} mm", "x ".join(f"{v:.0f} " for v in C["size_mm"]).strip() + " mm",
                 f"{max(C['view']['worst_by_bogie_angle_deg'].values())} deg"):
        assert text in DOC, text
    assert (ROOT / "product" / "rover" / "map_img" / "map_module.png").exists() and "map_img/map_module.png" in DOC
