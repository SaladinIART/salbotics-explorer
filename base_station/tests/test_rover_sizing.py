"""CP-1 (rover plan, D-021): sanity checks for the rover base sizing (Calculated model)."""
import copy
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim"))
import rover_sizing as rs  # noqa: E402


def test_steel_plate_mass_per_area():
    # 2 mm mild steel = 15.7 kg/m2; a 1 m2 panel with no cutouts weighs 15,700 g
    spec = copy.deepcopy(rs.SPEC)
    spec["body"]["panels"] = [{"name": "test", "w": 1000.0, "h": 1000.0, "count": 1, "cutout_fraction": 0.0}]
    assert rs.body_mass_g(spec) == pytest.approx(15700.0)
    assert rs.body_mass_g(spec, "aluminium_3mm") == pytest.approx(8100.0)


def test_steel_is_heaviest_and_mass_adds_up():
    m = rs.material_compare()
    assert m["mild_steel_2mm"]["body_g"] > m["aluminium_3mm"]["body_g"] > m["acrylic_3mm"]["body_g"]
    ms = rs.masses(["line_follower"])
    assert ms["total_g"] == pytest.approx(sum(ms["parts_g"].values()))


def test_point_turn_formula_and_limit():
    spec = copy.deepcopy(rs.SPEC)
    c = rs.wheel_cases(1000.0, spec)
    a, b = 0.075, 0.100
    assert c["force_per_wheel_n"]["point_turn"] == pytest.approx(0.8 * 1.0 * 9.81 * a / (4 * b), rel=1e-3)
    assert c["point_turn_possible"]
    spec["frame"]["wheelbase_mm"] = 260.0          # longer than the track: cannot turn on the spot
    assert not rs.wheel_cases(1000.0, spec)["point_turn_possible"]


def test_ramp_force():
    c = rs.wheel_cases(2000.0)
    th = math.radians(15.0)
    assert c["force_per_wheel_n"]["ramp"] == pytest.approx(2.0 * 9.81 * (math.sin(th) + 0.03 * math.cos(th)) / 4,
                                                           rel=1e-3)


def test_factors_applied_and_heavier_needs_more():
    light, heavy = rs.requirement(1500.0), rs.requirement(3000.0)
    worst = light["torque_per_wheel_nm"][light["worst_case"]]
    assert light["required_stall_torque_nm"] == pytest.approx(worst * 1.2 * 1.5 * 2.0, rel=1e-3)
    assert heavy["required_stall_torque_nm"] > light["required_stall_torque_nm"]


def test_speed_requirement():
    r = rs.requirement(2000.0)
    loaded = 0.5 / (math.pi * 0.065) * 60
    assert r["required_no_load_rpm_at_battery_nominal"] == pytest.approx(loaded / 0.7, rel=1e-3)


def test_run_sizes_on_the_heaviest_config_and_fuse_covers_peak():
    res = rs.run()
    # D-024: the forklift steers (no scrub), so the line follower's skid point turn is now the hardest case
    assert res["sizing_config"] == "base_line_follower"
    for c in res["configs"].values():
        e = c["electrical"]
        assert e["fuse_a"] >= e["peak_battery_current_a_all_stalled"]
        assert e["runtime_h"] > 0
        assert e["logic_regulator_load_fraction"] < 1.0
    assert res["forklift_tipping"]["static_margin"] > 1.0


def test_steered_forklift_rolls_instead_of_scrubbing():
    res = rs.run()
    fk = res["configs"]["base_forklift_loaded"]
    assert fk["steered"] and "steering" in fk["mass"]["parts_g"]
    f = fk["requirement"]["force_per_wheel_n"]
    assert "point_turn" not in f and f["steer_turn"] < f["ramp"]          # rolling resistance only
    m = fk["mass"]["total_g"] / 1000
    assert f["steer_turn"] == pytest.approx(0.03 * m * 9.81 / 4, abs=1e-3)      # rounded to 3 places
    skid = rs.requirement(fk["mass"]["total_g"])                          # the same robot skid-steering
    assert fk["requirement"]["required_stall_torque_kgcm"] < skid["required_stall_torque_kgcm"]


def test_cad_body_mass_used_and_scaled_by_material():
    spec = copy.deepcopy(rs.SPEC)
    spec["body"]["cad_mass_g"] = 1000.0
    assert rs.cad_body_mass_g(spec) == pytest.approx(1000.0)
    # 3 mm aluminium vs 2 mm steel: (3 x 2.70) / (2 x 7.85)
    assert rs.cad_body_mass_g(spec, "aluminium_3mm") == pytest.approx(1000.0 * 8.1 / 15.7)
    del spec["body"]["cad_mass_g"]
    assert rs.cad_body_mass_g(spec) == pytest.approx(rs.body_mass_g(spec))
