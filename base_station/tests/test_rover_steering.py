"""CP-S2 (D-024): the forklift's steered rear bogie. The CAD must place the arm on the rear flange's pack grid clear
of the power switch, swing the bogie +/-90 deg without touching anything, keep the cable path inside the bearing,
and give valid flat patterns for the steel quote."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "cad" / "rover" / "out"
C = json.loads((OUT / "steering_checks.json").read_text(encoding="utf-8"))
SPEC = json.loads((ROOT / "cad" / "rover" / "rover.json").read_text(encoding="utf-8"))


def test_cad_passes_straight_and_across_the_swing():
    assert C["all_pass"]
    assert C["tab_bolts_on_flange_grid"] and C["tab_clear_of_switch_mm"] >= 1.0
    assert C["overlaps_straight_mm3"] == {} and C["overlaps_new_static_mm3"] == {}
    assert C["overlaps_within_bogie_mm3"] == {}
    assert C["swing_clashes"] == {}                                   # every 5 deg from -90 to +90
    assert C["swing_min_gap_to_body_and_arm_mm"] >= 3.0 and C["wheel_to_arm_gap_mm"] >= 3.0


def test_bogie_keeps_the_axle_height_and_ground_clearance():
    # the brackets are turned over about the axle, so the wheels still touch the floor and the axle stays at 32.5 mm
    assert C["ground_clearance_mm"] >= 10.0
    assert C["servo_spline_face_z_mm"] > C["horn_to_arm_gap_mm"] >= 0.5


def test_kingpin_clears_the_body_and_the_robot_length_is_recorded():
    g = C["geometry"]
    hx = SPEC["body"]["length_mm"] / 2
    assert -C["kingpin_x_mm"] - C["swing_radius_mm"] >= hx + 2.0 + 3.0     # tab outer face + clearance
    assert g["wheelbase_mm"] == SPEC["motor_mount"]["axle_x_mm"] - C["kingpin_x_mm"]
    assert 150.0 <= g["longer_than_before_straight_mm"] <= g["longer_than_before_at_90deg_mm"] <= 260.0


def test_cable_path_and_flat_patterns():
    assert all(v["inside_opening"] for v in C["cable_path"].values())
    for name, f in C["flats"].items():
        assert f["ok"], name
        assert (OUT / "quote" / f"{'steer_arm' if name == 'steer_arm' else 'bogie_plate'}_flat.dxf").exists()
    rule = SPEC["sheet"]["min_hole_to_bend_mm"]
    assert C["flats"]["steer_arm"]["min_hole_to_bend_mm"] >= rule
    assert abs(C["flats"]["steer_arm"]["flat_mass_g"] - C["mass_g"]["steer_arm"]) / C["mass_g"]["steer_arm"] < 0.1


def test_added_mass_is_recorded_for_the_sums():
    m = C["mass_g"]
    assert m["added_total"] == round(sum(v for k, v in m.items() if k not in ("added_total", "net_added_cad")), 1)
    mp = C["mass_points"]
    net = sum(p[0] for p in mp["added"]) - sum(p[0] for p in mp["removed_from_base"])
    assert m["net_added_cad"] == round(net, 1) and abs(net - m["added_total"]) / net < 0.05
    assert SPEC["packs"]["steering"]["mass_g"] == m["net_added_cad"]            # the sizing uses the CAD mass
    assert SPEC["packs"]["steering"]["wheelbase_mm"] == C["geometry"]["wheelbase_mm"]
    assert (ROOT / "product" / "rover" / "manual" / "img" / "steering_bogie.png").exists()
