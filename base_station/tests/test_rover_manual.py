"""CP-8 (rover plan, D-021): the manual chapters must agree with the CAD (CP-R1/R3) and the firmware (CP-7).
If one of these fails after a CAD or firmware change, update the chapter, not the test."""
import json
import re
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
MAN = ROOT / "product" / "rover" / "manual"
CH = {n: (MAN / f).read_text(encoding="utf-8") for n, f in
      ((1, "01_build_the_body.md"), (2, "02_power_up.md"), (3, "03_motor_encoder_test.md"))}
FW = ROOT / "firmware"
CONFIG = (FW / "lib" / "rover_core" / "src" / "rover_config.h").read_text(encoding="utf-8")
SELFTEST = (FW / "lib" / "rover_core" / "src" / "rover_selftest.h").read_text(encoding="utf-8")
CONSOLE = (FW / "lib" / "rover_core" / "src" / "rover_console.h").read_text(encoding="utf-8")
BATTERY = (FW / "lib" / "rover_core" / "src" / "rover_battery.h").read_text(encoding="utf-8")
MAIN = (FW / "src" / "rover" / "main.cpp").read_text(encoding="utf-8")
CHECKS = json.loads((ROOT / "cad" / "rover" / "out" / "rover_checks.json").read_text(encoding="utf-8"))
SPEC = json.loads((ROOT / "cad" / "rover" / "rover.json").read_text(encoding="utf-8"))
sys.path.insert(0, str(ROOT / "cad" / "rover"))
import hardware_bom as HB  # noqa: E402

ALL = "\n".join(CH.values())


def const(text, name):
    m = re.search(rf"\b{name}\s*=\s*([^;]+);", text)
    assert m, name
    return eval(m.group(1).replace("f", "").replace("u", ""))  # simple arithmetic like 11.0f * 4.0f * 34.0f


def table_after(text, marker):
    m = re.search(re.escape(marker) + r"\s*\n((?:\|.*\|\s*\n)+)", text)
    assert m, marker
    rows = [[c.strip() for c in ln.strip().strip("|").split("|")] for ln in m.group(1).strip().splitlines()]
    return rows[2:]  # skip header and separator


def test_parts_per_step_match_the_cad_joints():
    want = {s: {} for s in HB.STAGES}
    for r in HB.build()["rows"]:
        for k, q in r["items"].items():
            want[r["stage"]][k] = want[r["stage"]].get(k, 0) + q * r["n"]
    for stage in HB.STAGES:
        rows = table_after(ALL, f"<!-- parts stage={stage} -->")
        got = {name: int(q) for name, q in rows if name.startswith("M3 ")}
        assert got == want[stage], f"step {stage}"


def test_pin_table_matches_the_firmware():
    def pairs(name):
        body = re.search(rf"{name}\[kWheels\]\[2\]\s*=\s*\{{(.*?)\}};", CONFIG, re.S).group(1)
        return [tuple(int(v) for v in p) for p in re.findall(r"\{(\d+),\s*(\d+)\}", body)]

    want = pairs("kMotorPins") + pairs("kEncoderPins") + [(const(CONFIG, "kBatteryPin"),),
                                                          (const(CONFIG, "kBuzzerPin"),)]
    got = [tuple(int(v) for v in re.findall(r"\d+", gpio)) for _, gpio in table_after(CH[2], "<!-- pins -->")]
    assert got == want
    enc = pairs("kEncoderPins")
    for w, row in enumerate(("front-left", "rear-left", "front-right", "rear-right")):
        assert re.search(rf"\| {row} \(\w+\) \| MDD3A #{1 if w < 2 else 2} M{1 if w % 2 == 0 else 2}A, "
                         rf"M{1 if w % 2 == 0 else 2}B \| {enc[w][0]}, {enc[w][1]} \|", CH[2]), row


def test_test_ranges_match_the_self_test():
    lo, hi = const(SELFTEST, "kTestRpmLo"), const(SELFTEST, "kTestRpmHi")
    for text in (f"{lo:.0f} to {hi:.0f} rpm", f"-{hi:.0f} to -{lo:.0f} rpm",
                 f"{const(CONFIG, 'kBattCutoffV'):.1f} to {const(CONFIG, 'kBattFullV') + 0.1:.1f} V",
                 f"{const(SELFTEST, 'kMaxSagV'):.1f} V below", f"{const(SELFTEST, 'kTestVolts'):.1f} V",
                 f"{const(CONFIG, 'kDefaultCountsPerRev'):,.0f} counts per wheel turn",
                 f"{const(CONFIG, 'kMotorMaxVolts'):.1f} V", f"{const(CONFIG, 'kRemoteHoldMs')} ms",
                 f"{const(CONFIG, 'kDriveMaxMs'):,} ms", f"{const(CONFIG, 'kBattWarnV'):.1f} V",
                 f"above {const(CONFIG, 'kBattRecoverV'):.1f} V"):
        assert text in CH[3], text


def test_console_commands_exist():
    commands = set(re.findall(r'"  ([a-z]+)', CONSOLE[CONSOLE.index("help_text"):])) | {"help"}  # help prints it
    used = set()
    for span in re.findall(r"`([^`\n]+)`", CH[2] + CH[3]):
        # a console command: one word, then only numbers or wheel codes (PC commands and messages do not match)
        m = re.fullmatch(r"([a-z]+)((?: (?:-?\d+(?:\.\d+)?|fl|rl|fr|rr))*)", span)
        if m and m.group(1) not in ("fl", "rl", "fr", "rr", "fix"):
            used.add(m.group(1))
    assert used and used <= commands, used - commands
    assert {"zero", "watch", "cal", "test", "drive", "rc", "status", "help"} <= used


@pytest.mark.parametrize("message", [
    "Salbotics rover base, firmware CP-7. Type help.", "Battery: %s", "STOP: %s", "stop command",
    "link lost (no rc command for 300 ms)", "SELF-TEST %s: %d of %d checks passed", "Motors off: battery",
    "Saved: %.1f counts per wheel turn", "Not saved"])
def test_quoted_firmware_messages_exist(message):
    assert message in MAIN


def test_battery_state_words_match():
    for words in ("no battery (USB power only)", "ok", "low: charge soon"):
        assert f'"{words}"' in BATTERY
        assert words in ALL


def test_cad_numbers_in_chapter_1_and_2():
    m = CHECKS["mass_g"]
    assert f"plate {m['plate']:.0f} g" in CH[1]
    assert f"4 brackets {4 * m['bracket_each']:.0f} g" in CH[1]
    d = SPEC["drive"]
    assert f"4 motors {4 * d['motor_mass_g']:.0f} g" in CH[1]
    assert f"4 wheels {4 * d['wheel_mass_g']:.0f} g" in CH[1]
    chassis_kg = (m["plate"] + 4 * m["bracket_each"] + 4 * d["motor_mass_g"] + 4 * d["wheel_mass_g"] + 20 + 24) / 1000
    stated = float(re.search(r"about (\d\.\d+) kg \(1\.30 to 1\.60 kg\)", CH[1]).group(1))
    assert abs(stated - chassis_kg) < 0.02
    assert f"{CHECKS['ground_clearance_plate_mm']:.0f} mm (lowest point: the bolt heads, " \
           f"{CHECKS['ground_clearance_lowest_mm']:.0f} mm)" in CH[1]
    assert f"| {CHECKS['track_mm']:.0f} mm |" in CH[1] and f"| {CHECKS['wheelbase_mm']:.0f} mm |" in CH[1]
    assert f"CAD {m['robot_cad']:,.0f} g" in CH[2]
    assert f"about {CHECKS['bolt_engagement_worst'][0]['engaged_mm']} mm into the column" in CH[2]


def test_divider_example_matches_the_resistors():
    ratio = 33.0 / 133.0
    assert abs(const(CONFIG, "kDividerRatio") - 1 / ratio) < 1e-9
    assert f"x {ratio:.3f}" in CH[2] and f"8.0 V reads {8.0 * ratio:.2f} V" in CH[2]


def test_every_picture_exists_and_is_used():
    refs = set(re.findall(r"\]\(img/([\w.]+)\)", ALL))
    files = {p.name for p in (MAN / "img").glob("*.png")}
    assert refs == files


def test_every_chapter_has_why_test_and_fault_cards():
    for n, text in CH.items():
        assert re.search(r"^## \d\.1 Why", text, re.M), n
        assert re.search(r"^## \d\.\d+ Test", text, re.M) or "predict, then measure" in text, n
        assert re.search(r"^## \d\.\d+ Fault cards", text, re.M), n
