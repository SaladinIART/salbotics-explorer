"""CP-11 (rover plan, D-021): forklift pack concept. The CAD must pass, the robot must not tip at rest with the rated
load, the lift must be strong enough and self-locking, and FORKLIFT.md must quote the calculated numbers."""
import json
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim"))
import forklift_check as FC  # noqa: E402

CHECKS = json.loads((ROOT / "cad" / "rover" / "out" / "forklift_checks.json").read_text(encoding="utf-8"))
SPEC = json.loads((ROOT / "cad" / "rover" / "rover.json").read_text(encoding="utf-8"))
DOC = (ROOT / "product" / "rover" / "FORKLIFT.md").read_text(encoding="utf-8")


@pytest.fixture(scope="module")
def res():
    return FC.build()


def test_cad_passes_at_both_fork_positions():
    assert CHECKS["all_pass"] and CHECKS["bolts_on_flange_grid"]
    for pos in ("low", "high"):
        assert CHECKS["positions"][pos]["overlaps_mm3"] == {}
    assert CHECKS["positions"]["high"]["fork_top_z_mm"] - CHECKS["positions"]["low"]["fork_top_z_mm"] == CHECKS["lift_mm"]
    assert all(f["ok"] for f in CHECKS["flats"].values())


def test_front_laser_rides_on_the_forks_with_a_clear_beam():
    fl = CHECKS["fork_laser"]
    parts = CHECKS["positions"]["low"]["parts"]
    assert parts["fork_laser"]["kind"] == "VL53L0X laser sensor"
    for pos in ("low", "high"):
        assert fl["beam"][pos]["blocked_by"] == []                    # 300 mm clear ahead at both fork heights
    assert fl["beam"]["high"]["origin_mm"][2] - fl["beam"]["low"]["origin_mm"][2] == CHECKS["lift_mm"]
    assert 20.0 <= fl["beam_above_fork_top_mm"] <= 40.0              # above the forks, so it sees a load on them


def test_spec_uses_the_cad_pack_mass():
    fk = SPEC["packs"]["forklift"]
    assert fk["mass_g"] == CHECKS["pack_mass_g"]
    assert fk["load_centre_ahead_of_front_axle_mm"] == CHECKS["positions"]["low"]["fork_centre_x_mm"] - 75.0


def test_does_not_tip_at_rest_with_rated_load(res):
    for pos in ("low", "high"):
        t = res["tipping"][pos]
        assert t["com_behind_front_axle_mm"] > 0
        assert t["static_margin"] >= 1.5
        assert t["max_static_load_g"] >= 2 * FC.ASSUMPTIONS["load_g"]


def test_raised_load_tips_easier_on_braking(res):
    lo, hi = res["tipping"]["low"], res["tipping"]["high"]
    assert hi["braking_tip_decel_mps2"] < lo["braking_tip_decel_mps2"]   # higher centre of mass
    if hi["can_tip_on_hard_stop"]:
        assert any("ramp drive stops" in r for r in res["requirements_for_firmware"])


def test_screw_formula_textbook_cases():
    s = FC.screw(10.0, 0.0)                    # no friction: efficiency 1, back-drives
    assert s["efficiency"] == pytest.approx(1.0) and not s["self_locking"]
    s = FC.screw(10.0, 0.15)
    assert s["self_locking"] == (s["friction_angle_deg"] > s["lead_angle_deg"])
    assert s["raise_nm"] > 10.0 * 0.002 / (2 * math.pi)   # more than the frictionless torque


def test_lift_is_strong_enough_and_holds(res):
    lift = res["lift"]
    assert lift["motor_torque_margin"] >= 3.0
    assert lift["self_locking"]
    assert 4.0 <= lift["lift_time_s"] <= 20.0


def test_document_quotes_the_numbers(res):
    hi, lo, lift = res["tipping"]["high"], res["tipping"]["low"], res["lift"]
    for text in (f"| {CHECKS['pack_mass_g']:.0f} g |", f"| {hi['com_behind_front_axle_mm']} mm |",
                 f"| {hi['static_margin']} |", f"| {hi['max_static_load_g']} g |",
                 f"| {hi['braking_tip_decel_mps2']} m/s² ", f"| {lo['braking_tip_decel_mps2']:g} m/s² |",
                 f"| {lift['raise_torque_nmm']} N·mm |", f"{lift['motor_torque_margin']}x margin",
                 f"| {lift['lift_speed_mm_s']} mm/s, {lift['lift_time_s']} s |",
                 f"over at least {hi['stop_ramp_needed_s']:.2f} s",
                 f"(flat {CHECKS['flats']['mast']['flat_mm'][0]:.1f} x 64 mm",
                 f"(flat {CHECKS['flats']['carriage']['flat_mm'][0]:.1f} x 100 mm)", f"Travel:** {CHECKS['lift_mm']:.0f} mm"):
        assert text in DOC, text
    sizing = json.loads((ROOT / "sim" / "out" / "rover_sizing.json").read_text(encoding="utf-8"))
    assert f"{sizing['motor_spec_to_buy']['min_stall_torque_kgcm_at_battery_nominal']:.2f} kg·cm" in DOC


def test_parts_cost_adds_up():
    rows = [ln.split("|") for ln in DOC.splitlines() if ln.startswith("| ") and ln.count("|") == 5]
    prices = [float(r[3]) for r in rows if r[3].strip().replace(".", "").isdigit()]
    total = float(DOC.split("**Bought parts** | | **")[1].split("**")[0])
    assert sum(prices) == pytest.approx(total)


def test_steering_bogie_counterweights_and_steers(res):
    """CP-S3 (D-024): with the bogie the loaded forklift cannot tip on a hard stop, slides before it tips sideways at
    any bogie angle, keeps grip on the ramp, and the servo only works when the rear motors roll the bogie round."""
    hi, before = res["tipping"]["high"], res["tipping_without_steering"]["high"]
    assert hi["static_margin"] > before["static_margin"] and not hi["can_tip_on_hard_stop"]
    lat = res["lateral"]["high"]
    assert lat["worst_tip_accel_mps2"] > hi["grip_limited_decel_mps2"] and lat["full_speed_up_to_deg"] == 90
    assert res["axle_loads"]["high"]["ramp_grip_ok"] and res["axle_loads"]["low"]["ramp_grip_ok"]
    sv = res["steering_servo"]
    assert sv["helped_ok"] and not sv["alone_ok"]                       # D-024: the motors must help
    for text in (f"| {hi['static_margin']} |", f"| {hi['max_static_load_g']} g |",
                 f"| {lat['worst_tip_accel_mps2']} m/s² |", f"| {sv['servo_alone_kgcm']} kg·cm |",
                 f"| {sv['motors_helping_kgcm']} kg·cm |", f"| {res['axle_loads']['high']['lightest_wheel_grip_on_ramp_n']} N |"):
        assert text in DOC, text
    assert any("opposite directions" in r for r in res["requirements_for_firmware"])
