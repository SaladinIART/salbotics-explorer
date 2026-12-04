"""CP-R3 (rover plan, D-022): hardware list per joint must match the CAD, and the parts list must stay in budget."""
import csv
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "cad" / "rover"))
import hardware_bom as HB  # noqa: E402

CHECKS = json.loads((ROOT / "cad" / "rover" / "out" / "rover_checks.json").read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def res():
    return HB.build()


def test_cad_joint_totals_match_cad_hardware_counts(res):
    assert res["cad_totals"] == CHECKS["hardware_counts"]


def test_every_cad_joint_has_a_type():
    for j in json.loads(HB.JOINTS.read_text(encoding="utf-8")):
        name, how = HB.joint_type(j["joint"])
        assert name and how


def test_unknown_joint_is_rejected():
    with pytest.raises(ValueError):
        HB.joint_type("mystery_1")


def test_spares_rule():
    assert HB.spares(6) == 2 and HB.spares(28) == 3 and HB.spares(54) == 6


def test_order_covers_need_plus_spares(res):
    for k, v in res["order"].items():
        assert v["buy"] == v["need"] + v["spare"] and v["spare"] >= 2, k
    for ln, s in res["standoffs"].items():
        assert s["buy"] >= res["order"][f"M3 brass standoff {ln} mm"]["buy"]
        assert s["buy"] % HB.STANDOFF["min_qty"] == 0


def test_only_lengths_in_the_set_are_used(res):
    spec = json.loads((ROOT / "cad" / "rover" / "rover.json").read_text(encoding="utf-8"))["hardware"]
    assert set(res["bolt_lengths_needed"]) <= set(spec["bolt_lengths_mm"])
    assert set(res["standoffs"]) <= set(spec["standoff_lengths_mm"])





def test_hardware_md_lists_every_stage(res, tmp_path):
    HB.write_md(res, tmp_path / "h.md")
    text = (tmp_path / "h.md").read_text(encoding="utf-8")
    for st, name in HB.STAGES.items():
        assert f"{st}. **{name}.**" in text

# Supplier quote, order and kit-price files are kept outside this repository, so nothing here checks them.
