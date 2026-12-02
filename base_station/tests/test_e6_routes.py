"""CP-H3 (D-038, D-039): the cable routes hold 3 mm in every pose, and the cut lengths follow the rule."""
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
R = json.loads((ROOT / "cad" / "rover" / "out" / "e6_routes.json").read_text(encoding="utf-8"))
H = json.loads((ROOT / "product" / "rover" / "e6_harness.json").read_text(encoding="utf-8"))
CAD = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))


def test_every_cable_has_a_route_and_a_length():
    outside = {c["tag"] for c in H["cables"] if c["plug"]}
    assert set(R["cables"]) == outside == set(R["tails_cut_mm"])
    assert set(R["board_cables_cut_mm"]) == {c["tag"] for c in H["cables"] if not c["plug"]}
    for c in H["cables"]:
        if c["plug"]:
            assert {w["to"].split(".")[0] for w in c["cores"]} == set(R["tails_cut_mm"][c["tag"]]), c["tag"]


def test_no_span_is_closer_than_3_mm_in_any_pose():
    assert R["ok"] and not R["failing_spans"] and R["min_gap_mm"] >= R["rules"]["clear_mm"]["value"] == 3.0
    assert R["poses"] == 3 * 3 * 8 * 3                        # arm stops, knees, bogie, steering
    assert R["bogie_stops_deg"] == [-CAD["inputs"]["bogie_stop_deg"]["value"], CAD["inputs"]["bogie_stop_down_deg"]["value"]]
    assert all(s["own_min_mm"] is None or s["own_min_mm"] >= -0.5 for s in R["spans"])


def test_cut_lengths_follow_the_rule_and_the_loops_cover_the_moves():
    f, loops = R["rules"]["cut_factor"]["value"], R["rules"]["loop_mm"]["value"]
    for t, c in R["cables"].items():
        assert c["loop_mm"] == sum(loops[j] for j in c["joints"]) and c["joints"][0] == "pivot", t
        assert c["cut_mm"] == math.ceil((c["stretched_mm"] * f + c["loop_mm"]) / 10) * 10
        assert c["loops_cover_take_up"] and sum(c["loop_take_up_mm"].values()) <= c["loop_mm"] + 0.1 * c["stretched_mm"]
    assert all(R["cables"][t]["mirror_of"] == t[:-1] + "L" for t in R["cables"] if t.endswith("R"))
    assert "SW-HOME" not in R["cables"]
    assert {"IMU", "LAS-F", "LAS-FL", "LAS-FR"} <= set(R["board_cables_cut_mm"])   # CP-V2b: inside, to the brain
    assert {"ESTOP", "RESET", "RELAY-GND"} <= set(R["board_cables_cut_mm"])        # CP-V3a: the e-stop circuit


def test_routes_start_at_the_plugs_drawn_in_the_harness():
    at = {p["tag"]: p["site"] for p in H["plugs"]["L"]}
    for t, ch in R["clips"].items():
        x, y, z = ch[0]["xyz"]
        s = at[t]
        assert abs(x - s["x_mm"][1]) < 0.1 and s["y_mm"][0] <= y <= s["y_mm"][1] and s["z_mm"][0] <= z <= s["z_mm"][1]
