"""CP-O1 (D-026): the off-road pack's sums: mass, step climbing, motor torque, gearbox, tipping, clearance."""
import importlib.util
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("offroad_check", ROOT / "sim" / "offroad_check.py")
O = importlib.util.module_from_spec(spec)
spec.loader.exec_module(O)
OUTPUT = json.loads((ROOT / "sim" / "out" / "offroad_check.json").read_text(encoding="utf-8"))
RES = O.run()
DECISIONS = (ROOT / "docs" / "DECISIONS.md").read_text(encoding="utf-8")


def test_output_is_current():
    assert OUTPUT == json.loads(json.dumps(RES))           # re-run sim/offroad_check.py after any change


def test_every_input_is_labelled():
    for key, (_, label) in O.ASSUMPTIONS.items():
        assert label.startswith(("Owner", "Design default", "Assumption", "Supplier-published", "Calculated (CAD")), key


def test_mass_and_centre_of_mass_rise_with_the_pack():
    m = RES["mass"]
    assert m["total_g"] > m["base_robot_g"] + 500
    assert m["body_raised_mm"] == (100 - 65) / 2
    assert 45 < m["com_z_mm"] < 80                     # CP-O2: the 70 mm columns and the steel cover raise it


def test_step_model_behaves():
    mc = RES["mass"]
    assert O.step_case(5, 0.8, True, mc)["ok"] and O.step_case(5, 0.8, False, mc)["ok"]   # a small step always
    assert not O.step_case(60, 0.8, True, mc)["ok"]                                          # higher than the radius
    s08, s10 = RES["max_step_mm"]["kerb_mu_0.8"], RES["max_step_mm"]["soft_tread_mu_1.0"]
    assert s08["front"] > s08["rear"] and s08["robot"] == s08["rear"]   # the rear axle limits
    assert s10["robot"] > s08["robot"] > RES["max_step_mm"]["grass_mu_0.6"]["robot"]         # more grip, higher step
    sweep = RES["max_step_mm"]["wheel_sizes_mu_0.8"]
    assert sweep["130"] - sweep["100"] < 5                                                   # bigger wheels hardly help
    assert RES["max_step_mm"]["target_straight_ok"] is False                                 # D-026 says so


def test_gearbox_choice():
    gb = RES["gearbox"]
    need = RES["loads"]["required_stall_kgcm"]
    assert RES["loads"]["worst_case"] == "point_turn_paving"
    kit = next(o for o in gb["options"] if o["ratio"] == 35)
    assert not kit["ok"] and not gb["kit_motor_enough"]
    assert gb["choice"]["ratio"] == 78 and gb["choice"]["stall_kgcm_at_cap"] >= need
    assert gb["choice"]["counts_per_wheel_turn"] == 11 * 4 * 78
    assert math.isclose(gb["choice"]["stall_kgcm_at_cap"], 10.0 * 7.2 / 6.0)


def test_tilt_limits_keep_their_margin():
    tp = RES["tipping"]
    assert tp["lowest_deg"] == min(tp["side_pivoting_axle_deg"], tp["side_rigid_axle_deg"], tp["nose_down_deg"],
                                   tp["nose_up_deg"])                     # past the swing stop the body is rigid
    assert tp["warn_deg"] == O.a("slope_deg") and tp["ok"] and tp["stop_margin_deg"] >= 10


def test_clearance_and_swing():
    g = RES["geometry"]
    assert g["plate_clearance_mm"] > 2 * 14                                  # about twice today's 14 mm
    assert math.isclose(g["front_wheel_travel_mm"], round(100 * math.sin(math.radians(O.a("swing_deg"))), 1))
    assert O.a("swing_deg") == O.CADC["swing"]["stop_deg"]              # the CAD's stop, not the CP-O1 guess


def test_cad_checks_pass_and_feed_the_sums():
    """CP-O2: the off-road CAD (cad/rover/build_offroad.py) passes its own checks; the sums use its mass."""
    c = O.CADC
    assert c["all_pass"] and not c["overlaps_at_rest_mm3"] and not c["overlaps_within_axle_mm3"]
    assert 8 <= c["swing"]["stop_deg"] < c["swing"]["largest_clash_free_deg"] <= 20
    assert c["ground_clearance_mm"]["lowest_body_part"] >= 20 and c["windows_clear_holder_mm"] >= 2
    assert all(f["ok"] for f in c["flats"].values())
    assert RES["mass"]["total_g"] == c["mass_g"]["total"] and RES["mass"]["com_z_mm"] == c["com_mm"][2]
    for dxf in ("offroad_plate_flat.dxf", "axle_cradle_flat.dxf", "pivot_hanger_flat.dxf"):
        assert (ROOT / "cad" / "rover" / "out" / "quote" / dxf).exists(), dxf


def test_decision_records_the_results():
    d = DECISIONS.split("## D-026")[1]
    assert "pivoting front axle" in d and "77 rpm 1:78" in d
    assert "**Kerb (owner, 2026-11-14, after CP-O1):**" in d and "about 25 mm straight on" in d   # the open point closed
    cp2 = d.split("**Amendment (2026-11-14, CP-O2")[1]                  # the CAD's numbers
    assert f"about {RES['max_step_mm']['kerb_mu_0.8']['robot']:.0f} mm" in cp2
    assert f"{RES['loads']['required_stall_kgcm']} kg·cm" in cp2
    assert f"+/-{O.CADC['swing']['stop_deg']} deg" in cp2


def test_quote_request_lists_every_pack_part():
    """The steel quote request names every add-on pack's flat pattern, with the CAD's own flat sizes (so one round
    of quotes replaces the steel Assumptions in kit_bom.csv for the base, the forklift and the off-road pack)."""
    q = (ROOT / "product" / "rover" / "QUOTE_REQUEST.md").read_text(encoding="utf-8")
    out = ROOT / "cad" / "rover" / "out"
    flats = {**json.loads((out / "forklift_checks.json").read_text(encoding="utf-8"))["flats"],
             **json.loads((out / "steering_checks.json").read_text(encoding="utf-8"))["flats"],
             **O.CADC["flats"]}
    for name in ("mast", "carriage", "nut_bracket", "steer_arm", "bogie_plate", "offroad_plate", "axle_cradle",
                 "pivot_hanger", "deck_cover"):
        dxf = f"{name}_flat.dxf"
        assert f"`{dxf}`" in q, dxf
        assert (out / "quote" / dxf).exists(), dxf
    for name in ("mast", "carriage", "nut_bracket", "steer_arm", "axle_cradle", "pivot_hanger", "deck_cover"):
        a, b = flats[name]["flat_mm"]
        assert q.count(f"{a:.1f} × {b:.1f} mm") >= 2, name            # English and Malay
    assert O.CADC["flats"]["deck_cover"]["ok"] and "**1.0 mm**" in q and "Off-road (parts 11-14)" in q
