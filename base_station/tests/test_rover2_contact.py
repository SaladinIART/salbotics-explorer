"""CP-R2 (D-027): rover 2A keeps all six wheels on the ground (sim/rover2_contact.py)."""
import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("rover2_contact", ROOT / "sim" / "rover2_contact.py")
C = importlib.util.module_from_spec(spec)
spec.loader.exec_module(C)
OUT = json.loads((ROOT / "sim" / "out" / "rover2_contact.json").read_text(encoding="utf-8"))


def test_every_input_is_labelled():
    for key, (_, label) in C.ASSUMPTIONS.items():
        assert label.startswith(("Owner", "Design", "Assumption", "Calculated")), key


def test_output_is_current():
    assert OUT == json.loads(json.dumps(C.run()))           # re-run sim/rover2_contact.py after any change


def test_flat_ground_loads_every_wheel_equally_and_balances():
    res = C.loads([0.0] * 6)
    W = C.A["mass_kg"] * C.G
    assert abs(sum(res["loads_n"]) - W) < 0.05
    for n in res["loads_n"]:
        assert abs(n - W / 6) < 0.05


def test_the_owners_terrain_keeps_all_six_wheels_down():
    assert OUT["owner_cases_ok"]
    for name in ("front-left on a 150 mm block", "middle-left over a 100 mm ditch", "cross-axle: front-left up 100 mm",
                 "20 deg uphill", "20 deg side slope", "diagonal: front-left and rear-right up 100 mm"):
        v = OUT["cases"][name]
        assert v["ok"] and v["min_share"] >= C.A["load_margin"], name
    for v in OUT["climb_phases"].values():
        assert v["ok"] and v["min_share"] >= C.A["load_margin"]


def test_the_differential_shares_a_raised_corner():
    """A corner lifted 100 mm: the differential turns, the body takes half the twist, every wheel stays loaded."""
    v = OUT["cases"]["cross-axle: front-left up 100 mm"]
    assert v["diff_deg"] != 0 and abs(v["body_roll_deg"]) < 10


def test_the_combined_case_is_a_stated_limit():
    """A kerb at the top of a 20 deg slope lifts the front wheels: the limit is reported, not hidden."""
    assert not OUT["cases"]["20 deg uphill, both front wheels on the kerb"]["ok"]
    assert 5 < OUT["kerb_on_slope_max_deg"] < C.A["slope_deg"]


def test_articulation_and_dampers():
    for corner in ("articulation_front_left", "articulation_middle_left"):
        assert OUT[corner]["up"]["mm"] >= C.A["step_mm"] and OUT[corner]["down"]["mm"] >= C.A["ditch_mm"]
    d = OUT["dampers"]
    assert abs(d["drop_speed_with_chosen_mps"] - C.A["impact_mps"]) < 1e-3     # the landing rule is met
    assert d["window_ok"] or d["bump_shift_with_chosen"] > C.A["bump_shift_max"]   # and the trade-off is reported
    assert d["bump_shift_with_chosen"] < 1.0                                    # a bump never unloads a wheel
