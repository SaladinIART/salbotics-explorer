"""CP-B6: the Salbotics Gecko manual (product/rover/manual_gecko) agrees with the CAD, the crawler sums and the
firmware, and keeps internal names out. Update the manual, not the test, when something changes."""
import json
import math
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
MAN = ROOT / "product" / "rover" / "manual_gecko"
DOCS = {p.name: p.read_text(encoding="utf-8") for p in MAN.glob("*.md")}
ALL = "\n".join(DOCS.values())
CAD = json.loads((ROOT / "cad" / "rover" / "out" / "crawler_checks.json").read_text(encoding="utf-8"))
ADH = json.loads((ROOT / "sim" / "out" / "crawler_adhesion.json").read_text(encoding="utf-8"))
DRV = json.loads((ROOT / "sim" / "out" / "crawler_drive.json").read_text(encoding="utf-8"))
MAIN = (ROOT / "firmware" / "lib" / "SalboticsRobot" / "src" / "SalboticsRobot.cpp").read_text(encoding="utf-8")
CONSOLE = (ROOT / "firmware" / "lib" / "rover_core" / "src" / "rover_console.h").read_text(encoding="utf-8")


def test_no_internal_names():
    for n, t in DOCS.items():
        assert not re.search(r"rover|torquelab|crawler 2B|\b2B\b|\bCP-|\bD-0\d\d", t, re.I), n
        assert "Gecko" in t, n


def test_pictures_exist_and_are_used():
    refs = set(re.findall(r"\]\(img/([\w.]+)\)", ALL))
    assert refs == {p.name for p in (MAN / "img").glob("*.png")} and refs


def test_cad_and_sums_numbers():
    b = DOCS["01_build_and_test.md"]
    ov = CAD["layout_mm"]["overall_mm"]
    assert f"{ov[0]:.0f} x {ov[1]:.0f} x {round(ov[2]):.0f} mm" in b
    assert f"{CAD['mass']['total_g'] / 1000:.2f} kg" in b
    p = CAD["peel_with_cad_mass"]
    for doc in ("01_build_and_test.md", "fyp_experiments.md"):
        assert f"{p['need_n']} N" in DOCS[doc] and f"{p['magnet_pull_n']} N" in DOCS[doc]
    g = ADH["magnet"]["pull_at_gap_n"]
    for v in (g["3 mm"], g["8 mm"]):
        assert f"{v} N" in b and f"{v} N" in DOCS["fyp_experiments.md"]
    assert f"{round(ADH['tether']['margin'])} times" in b
    w = DRV["wheels"]
    e = DOCS["fyp_experiments.md"]
    assert f"{w['pull_on_weld_n']} N" in e and f"to {w['sliding_sf_on_weld']}" in e
    assert f"{w['torque_kgcm']} kg·cm" in e and f"{w['torque_margin']} times" in e and f"{w['turn_ratio']} of its grip" in e
    assert f"about {w['max_step_mm']} mm" in b


def test_firmware_numbers():
    b = DOCS["01_build_and_test.md"]
    assert "about 4200 per wheel turn" in b and "7.0f};" in (ROOT / "firmware" / "lib" / "rover_core" / "src" /
                                                            "rover_chassis.h").read_text(encoding="utf-8")
    top = 100.0 / 6.0 * 7.2 * 0.85 / 60.0 * math.pi * 0.060
    assert f"about {top:.2f} m/s" in b


def test_commands_exist():
    for cmd in set(re.findall(r"`(chassis|service|status|cal|go|turn)\b[^`]*`", ALL)):
        assert f'"{cmd}"' in CONSOLE, cmd
    assert '"crawler"' in (ROOT / "firmware" / "lib" / "rover_core" / "src" / "rover_chassis.h").read_text(encoding="utf-8")


@pytest.mark.parametrize("message", ["no adhesion module", "Wheels stopped; the tether holds it", "not on a wall",
                                     "on the wall"])
def test_quoted_messages_exist(message):
    assert message in ALL and message in MAIN
