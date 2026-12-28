"""CP-L8 (D-049): the lidar module's cable, pin table and parts list are its own, current and labelled; the base robot's lists have none of it."""
import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
R = ROOT / "product" / "rover"
sys.path.insert(0, str(R))
import e6_map_module_kit as K  # noqa: E402

DOC = (R / "E6_MAP_PACK.md").read_text(encoding="utf-8")
CAD = json.loads((ROOT / "cad" / "rover" / "out" / "map_module_checks.json").read_text(encoding="utf-8"))


def test_the_files_are_current_and_every_check_passes():
    b = json.loads(K.OUT.read_text(encoding="utf-8"))
    assert b == K.build(), "run python product/rover/e6_map_module_kit.py"
    assert b["all_ok"] and len(b["checks"]) == 6
    with K.CABLES.open(encoding="utf-8") as f:
        assert [{k: str(v) for k, v in r.items()} for r in K.cables()] == list(csv.DictReader(f))


def test_every_part_has_a_source_a_date_and_a_label():
    rs = K.parts()
    assert {r["group"] for r in rs} == {"module", "cable", "fasteners"}
    for r in rs:
        assert r["evidence"] in ("Supplier-published", "Assumption") and r["source"] and r["date"].startswith("2026-"), r["item"]
        assert float(r["unit_rm"]) > 0 and int(r["qty"]) > 0, r["item"]
        if r["evidence"] == "Supplier-published":
            assert r["url"].startswith("https://"), r["item"]
        if "USD" in r["note"]:
            assert "rate: Assumption" in r["note"], r["item"]


def test_plus_is_fused_and_the_speed_pin_is_grounded():
    c = K.cables()
    plus = [r for r in c if r["cable"] == "MAP" and r["pin"] == 1]
    assert "main switch" in plus[0]["from"] and "FM" in plus[0]["to"] and "FM" in plus[1]["from"]
    assert next(r for r in c if r["signal"] == "PWM")["to"] == "GND"
    assert {(r["pin"], r["signal"]) for r in c if r["cable"] == "LIDAR"} == {(1, "Tx"), (2, "PWM"), (3, "GND"), (4, "P5V")}


def test_the_screws_are_on_the_list_and_match_the_cad():
    n = {r["item"]: int(r["qty"]) for r in K.parts()}
    assert n["ISO 4762 M3 x 12"] >= len(CAD["screws_xy"]) and n["ISO 10511 M3"] >= 4 and n["ISO 4762 M2 x 8"] >= len(CAD["lidar"]["ears"])


def test_the_base_robots_lists_have_none_of_it():
    for f in ("rover2_bom.csv", "e6_cables.csv", "E6_HARDWARE.md", "e6_harness.json"):
        t = (R / f).read_text(encoding="utf-8")
        assert not any(w in t for w in ("D500", "STL-19P", "XIAO", "D24V10F5", "43645-0200", "map module")), f


def test_the_page_matches():
    b = K.build()
    assert f"about RM {b['cost_rm']['total']:.0f}" in DOC and f"{b['price_seen_share'] * 100:.0f} % of the sum" in DOC
    for r in K.cables():
        assert f"| {r['piece']} | {r['pin']} | {r['signal']} |" in DOC
        assert not r["cut_mm"] or f"| {r['cut_mm']} | {r['from']} | {r['to']} |" in DOC
    assert f"{min(v[0] for v in K.ROUTE['nearest_mm'].values())} mm, the fuse holder" in DOC
