"""CP-M1: Explorer 6 load cases and mass baseline (sim/rover2_loads.py): the owner's 3 g / yield-over-2 / 1 mm rule,
free bodies that balance, the CP-R2 cases reproduced, the CAD knee force reproduced, and masses equal to the CAD."""
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
L = json.loads((ROOT / "sim" / "out" / "rover2_loads.json").read_text(encoding="utf-8"))
CONTACT = json.loads((ROOT / "sim" / "out" / "rover2_contact.json").read_text(encoding="utf-8"))
CAD = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
G = 9.81


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def unbalance(body):
    """Largest force (N) and moment (N.m) left over on a free body: loads plus the support."""
    about = body["support"]["point_mm"]
    f = [0.0, 0.0, 0.0]
    m = [0.0, 0.0, 0.0]
    for ld in body["loads"] + [body["support"]]:
        f = [a + b for a, b in zip(f, ld["force_n"])]
        r = [(p - q) / 1000.0 for p, q in zip(ld["point_mm"], about)]
        m = [a + b + c for a, b, c in zip(m, ld["moment_nm"], cross(r, ld["force_n"]))]
    return max(abs(c) for c in f), max(abs(c) for c in m)


def test_owner_rule_and_materials():
    r = L["rule"]
    assert r["g_factor"]["value"] == 3.0 and r["safety_factor"]["value"] == 2.0
    assert r["max_deflection_mm"]["value"] == 1.0 and r["target_mass_kg"]["value"] == 7.5
    for name, m in L["materials"].items():
        assert m["allowable_mpa"] == round(m["yield_mpa"] / 2, 1), name
        assert m["source"].startswith("Supplier-published"), name
    assert L["materials"]["5052-H32"]["allowable_mpa"] == 96.5


def test_wheel_loads_are_cp_r2_times_3():
    for name, c in L["arm_cases"].items():
        n = CONTACT["cases"][name]["loads_n"]
        got = [L["arm_cases"][name]["wheel_forces_n"][s][k][2] for s in ("left", "right") for k in "RMF"]
        assert all(abs(a - 3 * b) < 0.02 for a, b in zip(got, n)), name
    flat = sum(L["arm_cases"]["flat"]["wheel_forces_n"][s][k][2] for s in ("left", "right") for k in "RMF")
    assert abs(flat - 3 * CAD["mass"]["total_g"] / 1000 * G) < 0.5          # 3 g of the whole robot
    assert "20 deg uphill, both front wheels on the kerb" not in L["arm_cases"]   # CP-R2 rules it out


def test_every_arm_free_body_balances():
    for set_name in ("arm_cases", "arm_cases_lumped"):
        for name, c in L[set_name].items():
            for s in ("left", "right"):
                for part in ("bogie", "front_arm", "rocker"):
                    body = c["sides"][s][part]                   # the bogie's support carries the damper moment
                    fu, mu = unbalance(body)
                    assert fu < 0.05 and mu < 0.01, (set_name, name, s, part, fu, mu)


def test_lumped_cases_close_like_cp_r2():
    assert L["envelope"]["lumped_closure_worst"] < 0.01             # equal rocker torques, free bogies
    for set_name in ("arm_cases", "arm_cases_lumped"):
        for name, c in L[set_name].items():
            assert max(abs(x) for x in c["body"]["residual_force_n"]) < 0.5, (set_name, name)
    assert L["envelope"]["damper_moment_nm"] < 1.0                  # only the corners' own masses load the damper


def test_knee_force_matches_the_cad_and_pins_cover_it():
    e = L["envelope"]
    assert abs(e["lumped_flat_actuator_n"] - e["cad_rest_actuator_3g_n"]) / e["cad_rest_actuator_3g_n"] < 0.02
    assert e["actuator_design_n"] >= e["actuator_n"] and e["actuator_design_n"] >= e["actuator_3g_from_cad_n"]
    assert e["actuator_3g_from_cad_n"] == round(3 * CAD["knee_lift"]["actuator"]["force_max_n"], 1)


def test_corner_cases():
    cc = L["corner_cases"]
    assert abs(cc["n_design_n"] - 3 * cc["n_max_static_n"]) < 0.02
    assert cc["n_max_static_n"] >= max(max(c["loads_n"]) for c in CONTACT["cases"].values() if c["ok"])
    stall = 25.0 * G / 100 / 0.065                                   # 70:1 at the pack, 130 mm wheel
    assert abs(cc["drive_force_n"] - min(stall, 0.8 * cc["n_design_n"])) < 0.05
    assert set(cc["corners"]["M"]) == {"vertical", "drive forward", "drive back", "side outward", "side inward"}
    for c, cases in cc["corners"].items():
        for case, e in cases.items():
            for part in ("knuckle", "head"):
                fu, mu = unbalance(e[part])
                assert fu < 0.05 and mu < 0.01, (c, case, part, fu, mu)
            assert ("servo_plate" in e) == (case.startswith("steer"))


def test_mass_baseline_matches_the_cad():
    b = L["mass_baseline"]
    assert b["total_g"] == round(CAD["mass"]["total_g"], 1) and b["target_g"] == 7500.0
    assert abs(b["gap_g"] - (b["total_g"] - 7500.0)) < 0.2
    for k, v in b["in_scope"].items():
        assert v["mass_g"] == CAD["mass"]["by_part_g"][k], k
    body = sum(CAD["mass"]["by_part_g"][k] for k in ("tray", "deck", "wall_doubler"))
    assert abs(b["body_g"] - body) < 0.2
    assert b["before_cp_m2"]["total_g"] == 9432.4                 # CP-M1: steel body
    assert abs(b["change_since_cp_m1_g"] - (b["total_g"] - 9432.4)) < 0.2   # CP-M3b/c stiffening outweighed CP-M2
    assert b["before_pockets"]["total_g"] == 10020.3 and b["saved_by_pockets_g"] == 293.1   # CP-M5 / M6
    assert abs(b["change_since_pockets_g"] - (b["total_g"] - 9727.2)) < 0.2      # D-037 changes since CP-M6
    assert abs(b["pocket_share_needed"] - max(0.0, b["gap_g"]) / b["aluminium_in_scope_g"]) < 0.002
    carried = L["carried_masses_g"]
    side = carried["corner_steered"] * 2 + carried["corner_middle"] + sum(carried["arms_per_side"].values())
    assert abs(2 * side + carried["body"] - carried["total"]) < 0.5
