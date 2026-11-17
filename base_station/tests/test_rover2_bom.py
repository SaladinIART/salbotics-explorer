"""CP-R3 (D-027): rover 2A's parts list is sourced and labelled, inside the budget, and fed back into the sums."""
import csv
import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("rover2_bom", ROOT / "product" / "rover" / "rover2_bom.py")
B = importlib.util.module_from_spec(spec)
spec.loader.exec_module(B)
OUT = json.loads((ROOT / "product" / "rover" / "rover2_bom.json").read_text(encoding="utf-8"))
SIZE = json.loads((ROOT / "sim" / "out" / "rover2_check.json").read_text(encoding="utf-8"))
with (ROOT / "product" / "rover" / "rover2_bom.csv").open(encoding="utf-8") as f:
    ROWS = list(csv.DictReader(f))


def test_output_is_current():
    assert OUT == json.loads(json.dumps(B.run()))           # re-run product/rover/rover2_bom.py after any change


def test_every_line_has_a_source_a_date_and_a_label():
    for r in ROWS:
        assert r["evidence"] in ("Supplier-published", "Assumption"), r["item"]
        assert r["source"].strip() and r["date"].startswith("2026-"), r["item"]
        assert float(r["unit_rm"]) > 0 and int(r["qty"]) > 0, r["item"]
        if r["evidence"] == "Supplier-published":
            assert r["url"].startswith("https://"), r["item"]       # a price someone can check
        if "USD" in r["note"] or "GBP" in r["note"]:
            assert "rate: Assumption" in r["note"] or "RM 4.10/USD" in r["note"], r["item"]


def test_budget_plan_reports_two_rovers_without_a_limit():
    assert B.BUDGET_RM is None                                # owner, 2026-11-17: no limit during the concept stage
    assert OUT["within_budget"] is None and OUT["two_rovers_fit"] is None and "concept" in OUT["budget_note"]
    assert OUT["plan_rm"]["second rover"] == OUT["one_robot_parts_rm"]
    assert abs(sum(v for k, v in OUT["plan_rm"].items() if k != "total_rm") - OUT["plan_total_rm"]) < 0.05
    assert abs(sum(OUT["by_group_rm"].values()) - OUT["one_robot_parts_rm"]) < 0.05
    assert OUT["floor_price_30pct_rule_rm"] == round(OUT["one_robot_parts_rm"] / 0.7, 2)
    assert OUT["one_robot_parts_with_generic_motors_rm"] < OUT["one_robot_parts_rm"]


def test_the_sums_use_the_sourced_motor_and_it_meets_both_targets():
    d = SIZE["drive"]
    assert d["choice"]["name"].startswith("Pololu 37D 12 V 70:1")
    assert d["choice"]["fast_enough"] and d["choice"]["strong_enough"] and d["gap"] is None
    motor = next(r for r in ROWS if r["item"].startswith("Gearmotor"))
    assert "70:1" in motor["item"] and "27 kg.cm stall" in motor["note"] and "150 rpm" in motor["note"]
    assert SIZE["budget"]["one_robot_parts_rm"] == OUT["one_robot_parts_rm"]
    # the motor stalls above the prototype driver's peak: the drive board must limit current (CP-R4)
    driver = next(r for r in ROWS if "MDD3A" in r["item"])
    assert "5 A peak" in driver["note"] and "5.5 A" in driver["note"] and "CP-R4" in driver["note"]
