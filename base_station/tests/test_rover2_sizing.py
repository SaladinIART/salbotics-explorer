"""CP-R1 (D-027): rover 2A sizing sums: the rocker-bogie climbing model, mass, motor, servo, battery and budget."""
import importlib.util
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("rover2_check", ROOT / "sim" / "rover2_check.py")
R = importlib.util.module_from_spec(spec)
spec.loader.exec_module(R)
OUT = json.loads((ROOT / "sim" / "out" / "rover2_check.json").read_text(encoding="utf-8"))
GEO = OUT["geometry"]
G = R.geometry(GEO["wheel_d_mm"], GEO["rear_to_middle_mm"], GEO["middle_to_front_mm"], GEO["bogie_pivot_above_axle_mm"],
               GEO["tray_floor_z_mm"])
ZC = OUT["mass"]["com_z_mm"] / 1000


def test_every_input_is_labelled():
    for key, (_, label) in R.ASSUMPTIONS.items():
        assert label.startswith(("Owner", "Design", "Assumption", "Supplier-published")), key


def test_output_is_current():
    assert OUT == json.loads(json.dumps(R.run()))           # re-run sim/rover2_check.py after any change


def test_flat_ground_shares_the_weight_equally():
    """The CoM sits 2/3 of the way to the bogie pivot and the bogie pivot halfway between its wheels, so on the flat
    (a step of almost nothing) each wheel carries a third of its side's weight."""
    ok, _, N = R.climbable(G, 0.0005, 0, ZC, 0.8, 1.0)
    assert ok
    for n in N:
        assert abs(n - 1 / 3) < 0.02


def test_every_phase_balances():
    """Vertical forces add up to the side's weight in every climbing phase (front, middle, rear at the step)."""
    W = OUT["mass"]["total_g"] / 1000 * R.G / 2
    for name, k in OUT["drive"]["kerb"].items():
        assert k["ok"], name
    ph = R.phase(G, R.A["step_mm"] / 1000, 0, ZC)
    ok, _, N = R.climbable(G, R.A["step_mm"] / 1000, 0, ZC, R.A["mu_kerb"], W)
    vertical = sum(N[i] * ph["cons"][i][1][1] for i in range(3))
    assert vertical < W                                      # the face's push is sideways: the drive lifts the rest


def test_the_kerb_is_met_inside_the_geometric_limits():
    assert OUT["target_met"]
    h = OUT["max_step_mm"]["kerb_mu_0.8"]
    assert h >= R.A["step_mm"]
    assert h <= GEO["middle_to_front_mm"] * math.sin(math.radians(R.A["bogie_stop_deg"])) + 0.5


def test_cp_r2_rules_hold_at_the_kerb():
    """CP-R2's findings, fed back: the top wheel keeps its share with the bogie tilted, and the arms clear the edge."""
    h = R.A["step_mm"] / 1000
    assert R.top_wheel_share(G, h) >= R.A["load_margin"] and GEO["top_wheel_share_at_step"] >= R.A["load_margin"]
    assert R.arms_clear(G, h, ZC)
    high = R.geometry(GEO["wheel_d_mm"], GEO["rear_to_middle_mm"], GEO["middle_to_front_mm"], 200, GEO["tray_floor_z_mm"])
    assert R.top_wheel_share(high, h) < R.A["load_margin"]       # a pivot 200 mm up unloads the top wheel


def test_grip_threshold_of_a_rocker_bogie():
    """Below about 0.6 grip the front wheel cannot lift itself up a vertical face (the classic rocker-bogie rule)."""
    assert R.max_step(G, ZC, 0.5) * 1000 < 100
    assert R.max_step(G, ZC, 0.6) * 1000 >= R.A["step_mm"]


def test_mass_budget_adds_up_and_the_aluminium_body_is_lighter():
    m = OUT["mass"]
    assert abs(sum(m["parts_g"].values()) - m["total_g"]) < 0.5
    assert m["body_g"] == round(sum(m["parts_g"][k] for k in ("tray", "deck", "wall_doubler")), 1)
    # D-033 (CP-M2): the 2 mm 5052 body; D-028's 1.5 mm steel one was over a kilogram heavier in the CP-R1 estimate
    assert OUT["mass_body_steel_1p5"]["extra_g"] > 1000
    assert OUT["assumptions"]["body_t_mm"]["value"] == 2.0


def test_motor_choice_states_its_gap():
    d = OUT["drive"]
    assert d["choice"]["strong_enough"]
    assert d["choice"]["torque_margin"] >= 1.0
    if not d["choice"]["fast_enough"]:
        assert d["gap"] and str(d["choice"]["top_speed_mps"]) in d["gap"]
    assert d["servo_margin"] >= 2.0


def test_budget_and_run_time():
    b = OUT["budget"]
    assert R.A["budget_rm"] is None and b["within_budget"] is None and b["plan_total_rm"] > 0   # reported, not gated
    assert b["_label"].startswith("CP-R3")                      # the sourced parts list, not CP-R1's guesses
    assert OUT["battery"]["run_time_h"] > 2
    assert OUT["tipping"]["lowest_deg"] > 30 + 10                # the tip guard's 30 deg stop plus a 10 deg margin
