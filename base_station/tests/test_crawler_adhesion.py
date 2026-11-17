"""CP-W1: crawler 2B's adhesion sums are labelled, consistent and match the write-up."""
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
R = json.loads((ROOT / "sim" / "out" / "crawler_adhesion.json").read_text(encoding="utf-8"))
DOC = (ROOT / "product" / "rover" / "CRAWLER_ADHESION.md").read_text(encoding="utf-8")
LABELS = ("Owner", "Design", "Assumption", "Supplier-published", "Calculated")


def test_every_input_is_labelled():
    for k, v in R["inputs"].items():
        assert v["source"].startswith(LABELS), k


def test_owner_case():
    i = R["inputs"]
    assert i["mass_kg"]["value"] == 1.2 and i["sf_slide"]["value"] == 2.5 and i["sf_peel"]["value"] == 2.0
    assert i["gap_mm"]["value"] == 5.0 and i["wall_t_mm"]["value"][0] == 2.0


def test_needed_force_is_the_larger_case():
    n = R["need"]
    w = R["inputs"]["mass_kg"]["value"] * 9.81
    assert abs(n["slide_n"] - 2.5 * w / R["inputs"]["grip_mu"]["value"]) < 0.1
    assert n["need_n"] == max(n["slide_n"], n["peel_n"])
    assert n["climb_grip_margin"] >= 1.0


def test_magnet_meets_the_force_at_the_design_gap_and_within_the_bay():
    m, bay = R["magnet"], R["recommendation"]["module_bay"]
    assert m["pull_n"] >= R["need"]["need_n"]
    assert m["pull_at_gap_n"]["3 mm"] > m["pull_n"] > m["pull_at_gap_n"]["8 mm"]
    assert m["pull_on_5mm_steel_n"] >= m["pull_n"]
    assert m["mass_g"] <= bay["mass_limit_g"]
    assert m["size_mm"][0] <= bay["size_mm"][1] and m["size_mm"][1] <= bay["size_mm"][0]


def test_fan_pressure_power_and_run_time_are_consistent():
    f, i = R["fan"], R["inputs"]
    area = f["skirt_mm"][0] * f["skirt_mm"][1] * 1e-6
    assert abs(f["pressure_pa"] * area - R["need"]["need_n"]) < 1.0
    assert f["pressure_pa"] <= i["fan_max_pa"]["value"]
    assert abs(f["air_w"] / i["fan_eff"]["value"] - f["electric_w"]) < 0.2
    assert abs(i["pack_wh"]["value"] / (f["electric_w"] + i["base_w"]["value"]) * 60 - f["run_time_min"]) < 0.2


def test_tether_margin_and_recommendation():
    assert R["tether"]["margin"] >= 10
    assert R["recommendation"]["first_module"] == "magnet"


def test_write_up_carries_the_numbers():
    for v in (R["need"]["need_n"], R["magnet"]["pull_n"], R["magnet"]["mass_g"], R["fan"]["electric_w"],
              R["fan"]["run_time_min"], R["tether"]["margin"]):
        assert str(v) in DOC, v
