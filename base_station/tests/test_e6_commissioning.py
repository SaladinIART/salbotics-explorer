"""CP-V4: the commissioning flowcharts stay in step with the firmware they describe."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DOC = (ROOT / "product/rover/E6_COMMISSIONING.md").read_text(encoding="utf-8")
CONSOLE = (ROOT / "firmware/lib/rover_core/src/rover_console.h").read_text(encoding="utf-8")
LINK = (ROOT / "firmware/lib/rover_core/src/drive_link.h").read_text(encoding="utf-8")

CHARTS = ["Encoder direction and counts a turn", "Current sensor zero", "Steering servos: centre and scale",
          "Linkage angle sensors: zero and direction", "Knee pots and stroke", "IMU at rest",
          "Speed loop, one wheel", "Front lasers: names, distance and a dead one"]


def sections():
    """Heading -> body for each '## ' section."""
    parts = re.split(r"^## ", DOC, flags=re.M)[1:]
    return {p.split("\n", 1)[0]: p for p in parts}


def test_one_mermaid_chart_per_item():
    sec = sections()
    for name in CHARTS:
        heads = [h for h in sec if name in h]
        assert heads, name
        assert sec[heads[0]].count("```mermaid") == 1, name


def test_every_card_and_gap_named_is_defined():
    cards = set(re.findall(r"^\| (C\d+) \|", DOC, flags=re.M))
    gaps = set(re.findall(r"^\| (G\d+) \|", DOC, flags=re.M))
    assert len(cards) >= 14 and len(gaps) >= 6
    used_cards = set(re.findall(r"Card (C\d+)", DOC))
    used_gaps = set(re.findall(r"GAP (G\d+)", DOC))
    assert used_cards <= cards, used_cards - cards
    assert used_gaps <= gaps, used_gaps - gaps
    assert cards <= used_cards, "a card no chart reaches"


def test_every_chart_fails_to_a_card_and_says_where_saved():
    sec = sections()
    for name in CHARTS:
        body = sec[[h for h in sec if name in h][0]]
        assert "Card C" in body, name
        assert "Saved:" in body and "Pass" in body and "Tools:" in body, name


def test_commands_exist_in_the_console():
    for cmd in ["ctrim", "azero", "bpid", "kpot", "kstroke", "knee", "status", "pose", "test", "service", "vel",
                "motor", "wstep", "cal", "zero", "laser", "level"]:
        assert f'"{cmd}"' in CONSOLE, cmd


def test_config_fields_exist():
    for field in ["counts_per_rev", "kp_x1000", "ki_x1000", "servo_us_centre", "angle_zero_raw", "knee_stroke_ms",
                  "knee_pot_lo", "knee_pot_hi", "wheel_stall_ms"]:
        assert field in LINK, field
