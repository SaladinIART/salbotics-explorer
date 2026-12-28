"""CP-R13: the Explorer 6 manual (product/rover/manual_e6) agrees with the CAD, the sizing and contact sums and the
firmware, and keeps internal names out. If one of these fails after a change, update the manual, not the test."""
import json
import math
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
MAN = ROOT / "product" / "rover" / "manual_e6"
DOCS = {p.name: p.read_text(encoding="utf-8") for p in MAN.glob("*.md")}
ALL = "\n".join(DOCS.values())
CAD = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
SIZE = json.loads((ROOT / "sim" / "out" / "rover2_check.json").read_text(encoding="utf-8"))
CONTACT = json.loads((ROOT / "sim" / "out" / "rover2_contact.json").read_text(encoding="utf-8"))
FW = ROOT / "firmware"
MAIN = (FW / "lib" / "SalboticsRobot" / "src" / "SalboticsRobot.cpp").read_text(encoding="utf-8")
CONSOLE = (FW / "lib" / "rover_core" / "src" / "rover_console.h").read_text(encoding="utf-8")
R2 = (FW / "lib" / "rover_core" / "src" / "rover2.h").read_text(encoding="utf-8")
DRIVE_MD = (ROOT / "product" / "rover" / "pcb" / "DRIVE.md").read_text(encoding="utf-8")


def fconst(name, text=R2):
    return float(re.search(rf"\b{name}\s*=\s*([-0-9.]+)f?", text).group(1))


def test_no_internal_names_or_ids():
    for name, text in DOCS.items():
        assert not re.search(r"rover|torquelab|\bCP-[A-Z]?\d|\bD-0\d\d", text, re.I), name
    assert all("Explorer 6" in t for n, t in DOCS.items())


def test_every_picture_exists_and_is_used():
    refs = set(re.findall(r"\]\(img/([\w.]+)\)", ALL))
    files = {p.name for p in (MAN / "img").glob("*.png")}
    assert refs == files and len(files) == 10


def test_size_mass_and_knees_match_the_cad():
    ov = CAD["layout_mm"]["overall_mm"]
    assert f"{ov[0]:.0f} x {ov[1]:.0f} x {math.ceil(ov[2]):.0f} mm" in DOCS["01_build.md"]
    assert f"{CAD['mass']['total_g'] / 1000:.1f} kg" in DOCS["01_build.md"]
    kl = CAD["knee_lift"]
    up, down = round(kl["raise"]["pivot_height_change_mm"]), round(-kl["lower"]["pivot_height_change_mm"])
    assert f"rises {up} mm or sits down {down} mm" in DOCS["01_build.md"]
    assert f"rises about {up} mm" in DOCS["02_setup_test.md"] and f"sits down about {down} mm" in DOCS["02_setup_test.md"]
    a = kl["actuator"]
    assert f"{round(a['force_max_n'])} N needed at most, {a['force_rated_n']:.0f} N rated" in DOCS["01_build.md"]
    assert f"{SIZE['geometry']['track_mm']:.0f} mm track" in DOCS["01_build.md"]


def test_climb_tipping_and_drive_match_the_sums():
    d = SIZE["drive"]
    step = SIZE["max_step_mm"]["kerb_mu_0.8"]
    for doc in ("01_build.md", "fyp_experiments.md"):
        assert f"{step:.0f} mm" in DOCS[doc]
    assert f"{SIZE['tipping']['lowest_deg']:.0f}°" in DOCS["01_build.md"]
    e1 = DOCS["fyp_experiments.md"]
    assert f"{d['kerb_torque_nm']:.2f} N·m" in e1 and f"{d['required_stall_kgcm']} kg·cm" in e1
    assert f"{d['choice']['stall_kgcm_at_pack']:.1f} kg·cm" in e1 and f"{d['choice']['torque_margin']} times" in e1
    assert f"about {SIZE['geometry']['bogie_angle_at_step_deg']:.0f}°" in DOCS["02_setup_test.md"]


def test_wheel_loads_match_the_contact_sums():
    e2 = DOCS["fyp_experiments.md"]
    assert f"{CONTACT['cases']['flat']['loads_n'][0]} N" in e2
    for case in ("front-left on a 150 mm block", "both front wheels on the 150 mm kerb", "rear-left on a 150 mm block"):
        c = CONTACT["cases"][case]
        row = next(l for l in e2.splitlines() if l.lower().startswith("| " + case))
        assert f"{min(c['loads_n']):.2f} N" in row and f"{round(c['min_share'] * 100)} %" in row, case


def test_steering_numbers_match_the_firmware_geometry():
    fx, rx, h = fconst("kFrontX"), fconst("kRearX"), fconst("kHalfTrack")
    rmin = h + max(abs(fx), abs(rx)) / math.tan(math.radians(60))
    assert f"{rmin:.2f} m" in DOCS["01_build.md"] and f"{rmin:.2f} m" in DOCS["02_setup_test.md"]
    spin_f, spin_r = math.degrees(math.atan2(fx, h)), math.degrees(math.atan2(-rx, h))   # rolled backwards, under 90 deg
    for doc in ("01_build.md", "02_setup_test.md", "fyp_experiments.md"):
        assert f"about {spin_f:.0f}° (front) and {spin_r:.0f}° (rear)" in DOCS[doc] or \
            f"about {spin_f:.0f}° at the front and {spin_r:.0f}° at the rear" in DOCS[doc], doc
    e3 = DOCS["fyp_experiments.md"]
    for name, (x, y) in {"front-left": (fx, h), "front-right": (fx, -h), "rear-left": (rx, h),
                         "rear-right": (rx, -h)}.items():
        ang = math.degrees(math.atan2(x, 1.0 - y))
        assert f"| {name} | {ang:.1f}° |" in e3, name


def test_recovery_numbers_match_the_firmware():
    t = DOCS["02_setup_test.md"]
    assert "Up to 4 cycles" in t and "kInchCycles = 4" in (FW / "lib" / "rover_core" / "src" / "rover_stuck.h").read_text(
        encoding="utf-8")
    assert f"about {fconst('kInchStrideM') * 100:.0f} cm" in t
    assert f"less than {fconst('kInchMinGainM') * 100:.0f} cm" in t
    stride_s = 2 * fconst("kKneeStrokeS")
    assert f"{stride_s:.1f}"[:2] == "12" and "12 s each" in t


def test_console_commands_exist():
    for cmd in set(re.findall(r"`(knee|chassis|vel|drive|go|service|status)\b[^`]*`", ALL)):
        assert f'"{cmd}"' in CONSOLE, cmd
    assert "parse_chassis" in CONSOLE and '"sixwheel"' in (FW / "lib" / "rover_core" / "src" / "rover_chassis.h").read_text(
        encoding="utf-8")


@pytest.mark.parametrize("message", [
    "Six-wheel: drive board link on J18", "drive board NOT answering",
    "a wheel is held to its 3 A limit", "an angle sensor does not answer", "knees stopped: a knee pot reads off its ends",
        "a wheel had drive but did not turn for", "a wheel turned against its command", "drive board outputs fault",
    "motor power off (e-stop)", "RESET NEEDED", "held; drive it off by hand", "the last self-test FAILED",
    "Start-up done: manual", "No lasers found: the obstacle stop is OFF", "Reset: motion allowed",
    "Stuck: help me", "Free again (try", "drive board not answering", "two cycles gained under 2 cm",
    "Another wheel moved",
])
def test_quoted_firmware_messages_exist(message):
    assert message in ALL and (message in MAIN or message in R2)       # the self-test's hints live in rover2.h


def test_link_answering_message_is_built_from_the_firmware_words():
    assert "drive board answering" in ALL
    assert 'drive board %s.' in MAIN and '"answering"' in MAIN


def test_wiring_table_matches_the_drive_board():
    t = DOCS["02_setup_test.md"]
    servos = [re.search(rf"\| {j} \|[^\n]*Steering servo ([\w-]+)", DRIVE_MD).group(1) for j in ("J23", "J24", "J25", "J26")]
    assert "| J23-J26 | steering servos: " + ", ".join(servos) + " |" in t
    enc = [re.search(rf"\| {j} \|[^\n]*Encoder ([\w-]+)", DRIVE_MD).group(1) for j in
           ("J10", "J11", "J12", "J13", "J14", "J15")]
    assert "| J10-J15 | encoders: " + ", ".join(enc) + " |" in t
    angles = [re.search(rf"\| {j} \|[^\n]*mux channel \d: ([\w ]+) \|", DRIVE_MD).group(1) for j in ("J19", "J20", "J21")]
    assert "| J19-J21 | angle sensors: balance bar, left bogie, right bogie |" in t
    assert angles == ["differential bar", "left bogie", "right bogie"]


def test_teaching_rules_match_the_firmware():
    """The speeds and limits students are told are the ones the firmware uses."""
    import re
    rules = DOCS["teaching_rules.md"]
    setups = (ROOT / "firmware/lib/rover_core/src/rover_setups.h").read_text(encoding="utf-8")
    speed = dict(re.findall(r'\{"(\w+)", ([\d.]+)f, r2::Steering', setups))
    assert f"{speed['slope']} m/s instead of {speed['flat']} m/s" in rules
    assert re.search(r'\{"slope", [^}]*kArcs', setups) and "no turning on the spot" in rules
    assert re.search(r'\{"kerb", [^}]*false\}', setups) and "obstacle stop is **off**" in rules


def test_the_what_to_do_card_quotes_what_the_robot_says_and_does():
    card = DOCS["what_to_do.md"]
    core = FW / "lib" / "rover_core" / "src"
    fw = MAIN + "".join((core / f"rover_{n}.h").read_text(encoding="utf-8") for n in ("safety", "lookout", "stuck", "battery", "power", "scan_time"))
    quoted = re.findall(r'"([^"]{5,})"', "\n".join(l.split("|")[1] for l in card.splitlines() if l.startswith("| **")))
    assert len(quoted) >= 10
    for q in quoted:
        assert q in fw, q
    safety = (core / "rover_safety.h").read_text(encoding="utf-8")
    assert f"{fconst('kDeadMotorMps', safety):.2f} m/s at most" in card
    assert round(math.degrees(math.asin(fconst("kDeadClimbSin", safety)))) == 10 and "no climbing over 10 deg" in card
    assert "n <= 2 ? DeadStep::kCrawl : (n == 3 ? DeadStep::kNoClimb : DeadStep::kNoDrive)" in safety   # the card's three rows


def test_the_map_pack_chapter_says_what_the_programs_say_and_do():
    t = DOCS["04_map_pack.md"]
    link = (ROOT / "sim/e6_map_link.py").read_text(encoding="utf-8")
    view = (ROOT / "sim/sil/mapview.py").read_text(encoding="utf-8")
    rows = re.findall(r"^\| `([^`]+)` \|", t, re.M)
    assert len(rows) == 8 and all(f'"{q}"' in link + view for q in rows), rows
    sums = json.loads((ROOT / "product/rover/e6_map_module.json").read_text(encoding="utf-8"))["sums"]
    assert f"about {sums['run_h_with']} instead of {sums['run_h_without']} hours" in t
    assert f"about {sums['module_alone_h']:.0f} hours" in t
    assert "[env:map_module]" in (FW / "platformio.ini").read_text(encoding="utf-8") and "-e map_module -t upload" in t
    assert "not a safety device" in t and "nobody has built this pack" in t
    core = (ROOT / "sim/e6_map.py").read_text(encoding="utf-8")
    assert "LEVEL_RAD = math.radians(4)" in core and "SEARCH_TURNS = 30 " in core      # "more than 4 degrees", "wait 3 seconds"
    bench = (ROOT / "product/rover/E6_MAP_PACK.md").read_text(encoding="utf-8")
    assert re.findall(r"^\| MP(\d+) \|", bench, re.M) == [str(k) for k in range(1, 13)]
    done = [r for r in re.findall(r"^\| MP\d+ \|.*$", bench, re.M) if r.split("|")[-2].strip()]
    assert not done or "None of these has been done" not in bench                       # a measured value and that sentence exclude each other
