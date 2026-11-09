"""CP-R1 (D-022): two-deck body features must line up and respect the sheet-metal rules (plain Python)."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "cad" / "rover"))
import features as FT  # noqa: E402

G = FT.geometry()
RULE = FT.SPEC["sheet"]["min_hole_to_bend_mm"]


def all_features():
    return FT.plate_features() + FT.deck_features() + FT.bracket_features()


def test_every_hole_respects_bend_and_edge_rules():
    for f in all_features():
        assert FT.edge_to_bend(f) >= RULE - 1e-9, f
        assert FT.edge_to_free_edge(f) >= 2 * G["t"] - 1e-9, f


def test_columns_sit_on_deck_grid_holes_and_plate_holes():
    deck = {(f["x"], f["y"]) for f in FT.deck_features() if f["kind"] == "circle"}
    plate = {(f["x"], f["y"]) for f in FT.plate_features() if f["face"] == "plate"}
    for x, y in FT.SPEC["two_deck"]["columns_xy"]:
        assert (float(x), float(y)) in deck and (float(x), float(y)) in plate


def test_bracket_foot_holes_match_plate_holes_at_all_four_corners():
    plate = {(round(f["x"], 3), round(f["y"], 3)) for f in FT.plate_features() if f["face"] == "plate"}
    feet = [f for f in FT.bracket_features() if f["face"] == "foot"]
    for cx in (G["axle_x"], -G["axle_x"]):
        for sy in (1, -1):
            for f in feet:
                assert (round(cx + f["u"], 3), round(sy * (G["y_up_out"] - f["w"]), 3)) in plate


def test_deck_clears_flanges_and_motor_axle_matches_wheel():
    assert G["zd"] > G["flange_top"]
    assert G["axle_z"] == pytest.approx(FT.SPEC["drive"]["wheel_diameter_mm"] / 2)
    assert G["up_top"] > G["axle_z"] + FT.SPEC["motor_mount"]["gearbox_diameter_mm"] / 2


def test_standoff_and_bolt_sizes_are_available():
    hw = FT.SPEC["hardware"]
    assert FT.SPEC["two_deck"]["column_length_mm"] in hw["standoff_lengths_mm"]
    assert FT.SPEC["two_deck"]["board_standoff_mm"] in hw["standoff_lengths_mm"]
    assert {8, 10} <= set(hw["bolt_lengths_mm"])
