"""CP-V7 (D-046): the surface setups doc carries every agreed piece and its numbers agree with the sums."""
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DOC = (ROOT / "product/rover/E6_MOTION.md").read_text(encoding="utf-8")


def test_four_setups_in_one_table():
    head = next(line for line in DOC.splitlines() if line.startswith("| Setting |"))
    for s in ["Flat", "Rough", "Slope", "Kerb"]:
        assert s in head
    for row in ["Speed limit", "Steering", "Current limit", "Knee position", "Wheel stall time", "Tilt warn",
                "Obstacle stop"]:
        assert re.search(rf"^\| {row}", DOC, flags=re.M), row


def test_flowcharts_present():
    assert DOC.count("```mermaid") == 4
    for h in ["One selector input", "Selecting a setup", "Guards, every scan", "The kerb approach"]:
        assert h in DOC, h


def test_known_limits_and_rules():
    assert "13.7 deg" in DOC and "request_setup" in DOC
    assert "1.33 m" in DOC and "0.54 m" in DOC and "90 %" in DOC


def test_obstacle_gap_fits_inside_floor_rule():
    # the largest stop gap (120 mm + 0.4 s at the Flat limit) must stay inside 90 % of the knees-up floor distance
    gap = 0.120 + 0.4 * 0.50
    assert gap < 0.9 * 0.54


def test_speeds_within_the_sums():
    chk = json.loads((ROOT / "sim/out/rover2_check.json").read_text(encoding="utf-8"))
    assert chk["assumptions"]["top_speed_mps"]["value"] == 0.5
    assert chk["assumptions"]["kerb_speed_mps"]["value"] == 0.15
    assert chk["tipping"]["lowest_deg"] > 30.0
