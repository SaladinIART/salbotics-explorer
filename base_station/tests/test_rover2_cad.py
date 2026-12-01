"""CP-R6 / CP-R7: rover 2A main CAD (body, rocker-bogie, corner steering; knees, dampers, angle sensors): it matches
the CP-R1 layout, nothing clashes over the stops and the knee's ends, the flat patterns keep the hole rules, the knee
lift frees the body from the ridge, and its mass is fed back into the sizing sums."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CAD = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
SIZE = json.loads((ROOT / "sim" / "out" / "rover2_check.json").read_text(encoding="utf-8"))
QUOTE = ROOT / "cad" / "rover" / "out" / "quote2"
LABELS = ("Owner", "Design", "Assumption", "Supplier-published", "Calculated")


def test_every_input_is_labelled():
    for key, v in CAD["inputs"].items():
        assert v["source"].startswith(LABELS), key


def test_cad_matches_the_cp_r1_layout():
    g, lay = SIZE["geometry"], CAD["layout_mm"]
    ax = lay["axles_x"]
    assert abs(ax["M"] - ax["R"] - g["rear_to_middle_mm"]) < 0.01
    assert abs(ax["F"] - ax["M"] - g["middle_to_front_mm"]) < 0.01
    assert abs(2 * lay["wheel_y"] - g["track_mm"]) < 0.01 and g["track_mm"] == 500.0      # D-039
    assert lay["bogie_pivot"][2] == g["bogie_pivot_z_mm"] and lay["tray_floor_z"] == g["tray_floor_z_mm"]
    assert CAD["inputs"]["body_t_mm"]["value"] == 2.0                                     # D-033 (CP-M2): 2 mm 5052


def test_no_clash_over_the_stops_and_full_lock():
    sw = CAD["sweep"]
    assert max(sw["rocker_deg"]) == CAD["inputs"]["diff_stop_deg"]["value"] == -min(sw["rocker_deg"])
    assert CAD["inputs"]["bogie_stop_deg"]["value"] == -min(sw["bogie_deg"])
    assert max(sw["bogie_deg"]) == CAD["inputs"]["bogie_stop_down_deg"]["value"] == 38.0       # CP-H3: cables at the tube's end
    # the damper's spacer stops it before that angle (95.8 mm long there) and after the 150 mm kerb's 35.2 deg
    d = CAD["inputs"]["damper"]["value"]["ext"] - CAD["inputs"]["damper_spacer_mm"]["value"]
    assert 95.1 < d < CAD["damper"]["length_range_mm"][1]
    assert max(sw["steer_deg"]) == 60.0 == -min(sw["steer_deg"])
    assert sw["poses"] == len(sw["rocker_deg"]) * len(sw["knee_deg"]) * len(sw["bogie_deg"]) * len(sw["steer_deg"])
    lift = CAD["knee_lift"]
    assert sorted(sw["knee_deg"]) == sorted([lift["lower"]["knee_deg"], 0.0, lift["raise"]["knee_deg"]])
    assert sw["clashing_poses"] == []
    rule = CAD["inputs"]["clear_min_mm"]["value"]
    assert min(sw["min_gaps_mm"].values()) >= rule
    assert min(CAD["steer_sweep_min_gap_mm"].values()) >= rule


def test_spin_turn_fits_the_steering_lock():
    a = CAD["layout_mm"]["spin_turn_angles_deg"]
    assert max(a.values()) <= CAD["inputs"]["steer_lock_deg"]["value"]


def test_motors_clear_body_and_rockers():
    """The D-028 / D-029 reason for the 484 mm track: the motors sit outside the body, the rocker plates and the knee pivot."""
    s = CAD["static_gaps_mm"]
    assert s["middle_motor_inner_end_y"] > CAD["layout_mm"]["rocker_pivot"][1] + 8 + 3
    assert CAD["checks"]["middle_motor_outside_rocker"]


def test_flat_patterns_keep_the_rules_and_exist():
    for name, f in CAD["flats"].items():
        assert f["ok"], name
        dxf = (QUOTE / f"{name}_flat.dxf").read_text(encoding="utf-8")
        assert "CUT" in dxf and "EOF" in dxf, name
        if name in ("tray", "deck", "head_rocker", "head_bogie", "knuckle"):
            assert "BEND" in dxf, name
    for k in ("tray", "deck"):
        assert abs(CAD["flats"][k]["flat_vs_cad"]) <= 0.03


def test_mass_fed_back_to_the_sizing():
    m = CAD["mass"]
    assert abs(SIZE["mass"]["total_g"] - m["total_g"]) < 1.0
    assert SIZE["mass"]["_label"].startswith("Calculated (CP-R6 CAD")
    assert abs(m["com_x_with_allowances_mm"]) < 10.0          # CP-R2: the CoM above the rocker pivots
    assert SIZE["drive"]["choice"]["strong_enough"] and SIZE["drive"]["choice"]["torque_margin"] >= 1.0


def test_all_checks_pass():
    assert CAD["all_ok"], CAD["checks"]


def test_knee_lift_frees_the_ridge():
    """D-029: the knees close to raise the body; the 150 mm ridge case is cleared under the rocker pivots."""
    lift, rule = CAD["knee_lift"], CAD["inputs"]["ridge_clear_mm"]["value"]
    assert lift["raise"]["ridge_case"]["rise_at_pivot_mm"] >= rule
    assert lift["raise"]["pivot_height_change_mm"] > 20.0 and lift["lower"]["pivot_height_change_mm"] < -20.0
    x0, x1 = lift["raise"]["ridge_case"]["clears_ridge_from_x_mm"], lift["raise"]["ridge_case"]["clears_ridge_to_x_mm"]
    assert x0 < 0.0 < x1                                       # the middle of the belly at least


def test_knee_actuator_inside_stroke_and_strong_enough():
    a, inp = CAD["knee_lift"]["actuator"], CAD["inputs"]["actuator"]["value"]
    assert a["no_dead_centre"] and a["margin"] >= 1.5
    lo, hi = CAD["sweep"]["length_range_mm"]["actuator"]
    assert inp["closed"] <= lo and hi <= inp["closed"] + inp["stroke"]


def test_damper_covers_the_bogie_travel():
    d, inp = CAD["damper"], CAD["inputs"]["damper"]["value"]
    assert inp["comp"] <= d["length_range_mm"][0] and d["length_range_mm"][1] <= inp["ext"]
    assert d["rate_nms_rad"] == CAD["inputs"]["damper_rate_nms_rad"]["value"]


def test_angle_sensors_and_knee_parts_drawn():
    names = CAD["mass"]["by_part_g"]
    for k in ("sensor_cap_diff", "sensor_cap_bogie", "actuator", "damper", "front_arm"):
        assert k in names, k
    assert "dampers" not in CAD["mass"]["allowances_g"] and "belly lift" not in CAD["mass"]["allowances_g"]
    fa = [f for k, f in CAD["flats"].items() if k.startswith("front_arm")]     # CP-E5b: left and right files
    assert all(f["ok"] for f in fa) and sum(f["qty_per_rover"] for f in fa) == 2
