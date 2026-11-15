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
      ((1, "01_build_the_body.md"), (2, "02_power_up.md"), (3, "03_motor_encoder_test.md"),
       (4, "04_line_follower.md"), (5, "05_forklift.md"), (6, "06_forklift_modes.md"), (7, "07_offroad.md"))}
FW = ROOT / "firmware"
CONFIG = (FW / "lib" / "rover_core" / "src" / "rover_config.h").read_text(encoding="utf-8")
SELFTEST = (FW / "lib" / "rover_core" / "src" / "rover_selftest.h").read_text(encoding="utf-8")
CONSOLE = (FW / "lib" / "rover_core" / "src" / "rover_console.h").read_text(encoding="utf-8")
BATTERY = (FW / "lib" / "rover_core" / "src" / "rover_battery.h").read_text(encoding="utf-8")
MAIN = (FW / "lib" / "SalboticsRobot" / "src" / "SalboticsRobot.cpp").read_text(encoding="utf-8")   # CP-P8: the firmware lives in the library
LINE = (FW / "lib" / "rover_core" / "src" / "rover_line.h").read_text(encoding="utf-8")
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
    for span in re.findall(r"`([^`\n]+)`", CH[2] + CH[3] + CH[4]):
        # a console command: one word, then only numbers or wheel codes (PC commands and messages do not match)
        m = re.fullmatch(r"([a-z]+)((?: (?:-?\d+(?:\.\d+)?|fl|rl|fr|rr))*)", span)
        # a lone word (`kp`, `ok`) is only a command if it is one; a word with numbers after it must be a command
        if m and m.group(1) not in ("fl", "rl", "fr", "rr", "fix") and (m.group(2) or m.group(1) in commands):
            used.add(m.group(1))
    assert used and used <= commands, used - commands
    assert {"zero", "watch", "cal", "test", "drive", "rc", "status", "help", "lcal", "lshow", "lgo", "lpid"} <= used


@pytest.mark.parametrize("message", [
    "Salbotics robot, SalboticsRobot library ", "Control pack: %s", "Motor pack: %s", "STOP: %s", "stop command",
    "link lost (no rc command for 300 ms)", "SELF-TEST %s: %d of %d checks passed", "Motors off: %s", "motor pack %s (%.2f V)",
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
    forklift = (ROOT / "product" / "rover" / "FORKLIFT.md").read_text(encoding="utf-8")  # concept doc, CP-11
    refs |= set(re.findall(r"\]\(manual/img/([\w.]+)\)", forklift))
    files = {p.name for p in (MAN / "img").glob("*.png")}
    assert refs == files


def test_every_chapter_has_why_test_and_fault_cards():
    for n, text in CH.items():
        assert re.search(r"^## \d\.1 Why", text, re.M), n
        assert re.search(r"^## \d\.\d+ Test", text, re.M) or "predict, then measure" in text, n
        assert re.search(r"^## \d\.\d+ Fault cards", text, re.M), n


LINE_CHECKS = json.loads((ROOT / "cad" / "rover" / "out" / "line_pack_checks.json").read_text(encoding="utf-8"))


def test_line_pack_numbers_match_cad_and_sizing():
    c = LINE_CHECKS
    assert c["all_pass"]
    assert f"**{c['sensor_face_height_mm']:.1f} mm** (CAD)" in CH[4]
    assert f"about **{c['mass_g']['pack']:.0f} g** (CAD: bracket {c['mass_g']['bracket']:.0f} g" in CH[4]
    assert f"flat {c['flat']['flat_mm'][0]:.1f} x {c['flat']['flat_mm'][1]:.0f} mm, {c['flat']['holes']} holes" in CH[4]
    assert SPEC["packs"]["line_follower"]["mass_g"] == c["mass_g"]["pack"]
    sizing = json.loads((ROOT / "sim" / "out" / "rover_sizing.json").read_text(encoding="utf-8"))
    need = sizing["configs"]["base_line_follower"]["requirement"]["required_stall_torque_kgcm"]
    assert f"needs {need:.2f} kg·cm" in CH[4]
    assert c["sensor_pitch_mm"] == 20.0 and "20 mm apart" in CH[4]


def test_line_firmware_defaults_in_the_lesson():
    kp, ki, kd = (re.search(rf"float {k} = ([\d.]+)f;", LINE).group(1) for k in ("kp", "ki", "kd"))
    assert f"lpid {float(kp):g} {float(ki):g} {float(kd):g}" in CH[4]
    assert const(LINE, "kLineLostMs") == 500 and "not seen for 0.5 s" in CH[4]
    assert const(LINE, "kLineCalMs") == 4000 and "spins on the spot for 4 s" in CH[4]
    body = re.search(r"kLineY\[kLineSensors\] = \{([^}]*)\}", LINE).group(1)
    assert [float(v) for v in body.replace("f", "").split(",")] == LINE_CHECKS["sensor_y_mm"]
    assert "n0 x 30 + n1 x 10 + n2 x (-10) + n3 x (-30)" in CH[4]


@pytest.mark.parametrize("message", [
    "Line pack found (ADS1115 at 0x%02X), %s.", "not calibrated: put it on the track and type lcal",
    "line lost (not seen for 0.5 s)", "line mode stopped", "Line calibration saved.", "FAIL (too little difference)",
    "Line pack not found"])
def test_line_messages_exist(message):
    assert message in MAIN


def test_track_matches_the_simulation():
    import math
    track = (ROOT / "product" / "rover" / "track.py").read_text(encoding="utf-8")
    sim = (FW / "test" / "sim" / "line_sim.h").read_text(encoding="utf-8")
    st, r, tape = (float(v) for v in re.search(r"STRAIGHT, RADIUS, TAPE = ([\d.]+), ([\d.]+), ([\d.]+)", track).groups())
    assert f"kStraight = {st / 1000:.2f}f, kRadius = {r / 1000:.2f}f, kTape = {tape / 1000:.3f}f" in sim
    assert f"two {st:.0f} mm straights joined" in CH[4] and f"{r:.0f} mm radius" in CH[4]
    assert f"Lap length {2 * st + 2 * math.pi * r:,.0f} mm" in CH[4]
    assert (MAN / "track_oval_a4.pdf").exists()


# --- Chapter 5, forklift pack (CP-S6 draft, D-024; lift firmware CP-S7). ---
FORK_CHECKS = json.loads((ROOT / "cad" / "rover" / "out" / "forklift_checks.json").read_text(encoding="utf-8"))
STEER_CHECKS = json.loads((ROOT / "cad" / "rover" / "out" / "steering_checks.json").read_text(encoding="utf-8"))
FORK_SUMS = json.loads((ROOT / "sim" / "out" / "forklift_check.json").read_text(encoding="utf-8"))


def _commands():
    return set(re.findall(r'"  ([a-z]+)', CONSOLE[CONSOLE.index("help_text"):])) | {"help"}


def test_chapter_5_commands_exist():
    commands = _commands()
    used = set()
    for span in (sp for line in CH[5].splitlines() for sp in re.findall(r"`([^`]+)`", line)):
        m = re.fullmatch(r"([a-z]+)((?: (?:-?\d+(?:\.\d+)?|on|off))*)", span)
        if m and (m.group(2) or m.group(1) in commands):
            used.add(m.group(1))
    assert {"status", "drive", "go", "turn", "square", "laser", "fork", "fhome", "strim"} <= used
    assert used <= commands, used - commands
    assert "pending" not in CH[5].lower()                       # CP-S7: the lift firmware exists


def test_chapter_5_lift_matches_the_firmware():
    lift = (FW / "lib" / "rover_core" / "src" / "rover_lift.h").read_text(encoding="utf-8")
    for msg in ("forks homed (0 mm, just above the bottom switch)", "the limit loop stays open: a switch wire is loose",
                "the lift ran 12 s without arriving", "the bottom switch was not reached", "lift not homed"):
        assert msg in lift and msg in CH[5], msg
    assert "Forklift lift found (limit loop closed): type fhome before fork." in MAIN
    assert "Forklift lift found (limit loop closed): type fhome before fork." in CH[5]
    top, rate = const(CONFIG, "kLiftMaxTargetMm"), const(CONFIG, "kLiftMmPerS")
    assert f"`fork {top:.0f}`" in CH[5] and f"in about {top / rate:.1f} s at 6 V" in CH[5]
    assert const(CONFIG, "kLiftTimeoutMs") == 12000 and const(CONFIG, "kForkLoadMm") < 100
    assert f"{rate:.1f} mm/s" in CH[5]


def test_chapter_5_steering_matches_the_firmware():
    steer_cpp = MAIN[MAIN.index("void steer_setup"):]
    found = re.search(r'Serial\.println\("(Forklift steering found[^"]*)"\)', steer_cpp).group(1)
    assert found in CH[5]
    assert "steering servo board not answering (J14): check the cable, then restart" in MAIN
    assert "STOP: steering servo board not answering (J14): check the cable, then restart" in CH[5]
    assert '" | bogie %.0f deg' in MAIN and "`bogie 0 deg`" in CH[5]
    assert const(CONFIG, "kServoCentreUs") == 1500 and "`strim 1500` is the start" in CH[5]
    us_per_deg = const(CONFIG, "kServoUsPerDeg")
    assert f"about {us_per_deg:.0f} us per degree" in CH[5]
    assert const(CONFIG, "kSteerServoSign") == 1 and "`strim 1520 -1`" in CH[5]
    assert const(CONFIG, "kServoTrimMinUs") <= 1520 <= const(CONFIG, "kServoTrimMaxUs")
    rate = const(CONFIG, "kSteerRateDegS")
    assert f"about {90 / rate:.2f} s ({rate:.0f} deg/s" in CH[5]
    assert const(CONFIG, "kServoBoardAddr") == 0x40 and const(CONFIG, "kSteerServoChannel") == 0
    assert "channel 0" in CH[5]
    assert re.search(r"a positive turn is to\s+the right", CH[5])
    assert "Turn > 0 turns right" in (FW / "lib" / "rover_core" / "src" / "rover_drive.h").read_text(encoding="utf-8")
    assert f"L = {const(CONFIG, 'kSteerWheelbaseM') * 1000:.0f} mm" in CH[5]


def test_chapter_5_numbers_match_cad_and_sums():
    f, s, st = FORK_CHECKS, FORK_SUMS, STEER_CHECKS
    assert f["all_pass"] and st["all_pass"] and s["cad_all_pass"]
    assert f"cut to {f['geometry']['rod_len_mm']:.0f} mm" in CH[5]
    assert f"cut to {f['geometry']['screw_len_mm']:.0f} mm" in CH[5]
    assert f"lift pack weighs {f['pack_mass_g']:.0f} g and the steering adds {s['steering_mass_g']:.0f} g" in CH[5]
    for part, key in (("Mast", "mast"), ("Fork carriage", "carriage"), ("Nut bracket", "nut_bracket")):
        w, h = f["flats"][key]["flat_mm"]
        assert re.search(rf"{part}.*flat {w:.1f} x {h:.0f} mm", CH[5]), part
    assert f"{f['fork_laser']['beam_above_fork_top_mm']:.0f} mm above the fork tops" in CH[5]
    t, t0 = s["tipping"]["low"], s["tipping_without_steering"]["low"]
    assert f"| {t0['com_behind_front_axle_mm']} mm | {t['com_behind_front_axle_mm']} mm |" in CH[5]
    assert f"| {t0['static_margin']:.2f} | {t['static_margin']:.2f} |" in CH[5]
    assert f"| {t0['max_static_load_g']} g | {t['max_static_load_g']} g |" in CH[5]
    hi = s["tipping"]["high"]
    assert f"needs {hi['braking_tip_decel_mps2']:.2f} m/s²" in CH[5] and f"about {hi['grip_limited_decel_mps2']:.2f} m/s²" in CH[5]
    lift = s["lift"]
    assert f"{lift['raise_torque_nmm']:.2f} N·mm" in CH[5] and f"({lift['motor_torque_margin']:.1f}x" in CH[5]
    assert f"{lift['screw_efficiency'] * 100:.0f} % efficient" in CH[5]
    assert f"at 6 V (Calculated: {lift['lift_speed_mm_s']:.1f} mm/s)" in CH[5]
    sv = s["steering_servo"]
    assert f"{sv['servo_alone_kgcm']:.2f} kg·cm" in CH[5] and f"{sv['motors_helping_kgcm']:.2f} kg·cm" in CH[5]
    assert f"{sv['servo_stall_kgcm']:.1f} kg·cm stall" in CH[5]
    rear = s["axle_loads"]["low"]["flat"]
    assert f"**{rear['rear_n']:.2f} N, a scale reading of about {rear['rear_n'] / 9.81:.2f} kg**" in CH[5]
    assert re.search(rf"{rear['rear_share'] * 100:.0f} % of the\s+weight", CH[5])
    assert f"{st['tab_clear_of_switch_mm']} mm clear of both power switches" in CH[5]
    assert f"at least {st['swing_min_gap_to_body_and_arm_mm']:.0f} mm between the bogie" in CH[5]
    assert f"{f['fork_floor_gap_mm']:.0f} mm above the floor" in CH[5] and f"opens at {f['fork_floor_gap_mm'] + f['lift_mm']:.0f} mm" in CH[5]
    sys.path.insert(0, str(ROOT / "sim"))
    import rover_sizing as RS
    total = RS.run()["configs"]["base_forklift_loaded"]["mass"]["total_g"]
    steered, skid = (RS.requirement(total, RS.SPEC, st)["required_stall_torque_kgcm"] for st in (True, False))
    assert f"need {steered:.2f} kg·cm" in CH[5] and f"instead of {skid:.2f} kg·cm as a skid-steer" in CH[5]


# --- CP-9 bench log (BUILD_LOG.md): every "Expected" copied from the manual must still match it. ---
LOG = (ROOT / "product" / "rover" / "BUILD_LOG.md").read_text(encoding="utf-8")


@pytest.mark.parametrize("chapter,marker,col", [
    (1, 'unless it says Assumption.', 2), (2, "could damage the next part if it were wrong.", 3),
    (2, "## 2.8 Test: is the base right?", 1), (3, "The board keeps it after power-off.", 1),
    (3, "so expect a bit less.", 1), (5, "**Steering:**", 1), (5, "**Lift:**", 1),
    (6, "## 6.7 Test: are the modes right?", 1), (7, "## 7.6 Test: is the pack right?", 1),
    (7, "checks and `obst on` after them.", 1)])
def test_build_log_expected_matches_the_manual(chapter, marker, col):
    rows = table_after(CH[chapter], marker)
    assert rows
    for row in rows:
        assert row[col] in LOG, (chapter, row[0])


def test_build_log_times_commands_and_messages():
    for n in (1, 2, 3, 4, 5):
        minutes = re.search(r"\*\*Time:\*\* about (\d+) minutes", CH[n]).group(1)
        assert re.search(rf"\| Ch\. {n} [^|]*\| {minutes} min \|", LOG), n
    commands = _commands()
    used = set()
    for span in re.findall(r"`([^`\n]+)`", LOG):
        m = re.fullmatch(r"([a-z]+)((?: (?:-?\d+(?:\.\d+)?|fl|rl|fr|rr|<centre>))*)", span)
        if m and m.group(1) not in ("fl", "rl", "fr", "rr") and (m.group(2) or m.group(1) in commands):
            used.add(m.group(1))
    assert {"status", "drive", "cal", "test", "rc", "fhome", "fork", "laser", "strim", "go", "turn"} <= used
    assert used <= commands, used - commands
    assert "Motor pack monitor found (INA219 at 0x41, carrier socket U3)." in MAIN
    assert "Motor pack monitor found (INA219 at 0x41, carrier socket U3)." in CH[2]
    assert "motor pack at rest" in SELFTEST and "motor pack under load" in SELFTEST


def test_build_log_firmware_defaults_and_sums():
    defaults = {"kMotorCurrentScale": "1.0 (Assumption)", "kLiftMmPerS": "10.4 mm/s (Calculated at 6 V)",
                "kForkLoadMm": "90 mm (Assumption)", "kServoCentreUs": "1500 us (Assumption)"}
    for name, shown in defaults.items():
        assert f"| `{name}` | {shown} |" in LOG, name
        assert f"{const(CONFIG, name):g}" in shown, name
    for name in ("kLiftUpSign", "kSteerServoSign"):
        assert const(CONFIG, name) == 1 and f"| `{name}` | +1 (Assumption) |" in LOG, name
    assert f"{const(CONFIG, 'kDefaultCountsPerRev'):,.0f} (Assumption)" in LOG
    assert const(CONFIG, "kMotorShuntOhm") == 0.01 and "R11 (0.01 ohm, Design)" in LOG
    split = json.loads((ROOT / "sim" / "out" / "power_split.json").read_text(encoding="utf-8"))
    base = split["configs"]["base"]
    assert f"Assumption: {split['brownout_split']['pack_resistance_ohm']} ohm" in LOG
    assert f"Calculated {base['control_pack_avg_a']} A average" in LOG
    assert f"under {split['control_fuse']['peak_control_pack_current_a_at_cutoff']} A" in LOG
    assert f"F4's {split['control_fuse']['fuse_hold_a']} A" in LOG
    assert f"Calculated: {split['brownout_split']['sag_v']} V" in LOG
    assert f"about {base['motor_pack_avg_a']} A (Calculated, base robot)" in LOG
    assert f"{base['motor_pack_runtime_h']} h motor pack run time" in LOG


def test_chapter_5_safety_locks_match_the_firmware():
    """CP-F5: the lock messages and numbers in chapter 5 are the firmware's."""
    for msg in ("Lift waits: the robot is still moving", "Waiting for the lift: "):
        assert msg in MAIN and msg in CH[5], msg
    assert f"above {const(CONFIG, 'kCarryMm'):.0f} mm the top speed is {const(CONFIG, 'kRaisedSpeedFactor') * 100:.0f} %" in CH[5]
    assert f"within {const(CONFIG, 'kCreepZoneMm'):.0f} mm of the box the robot creeps at about {const(CONFIG, 'kCreepMps'):.2f} m/s" in CH[5]


def test_service_mode_steps_match_the_firmware():
    """CP-F6: cal, test and strim need service mode; the manual says so with the firmware's own words."""
    modes = (FW / "lib" / "rover_core" / "src" / "rover_modes.h").read_text(encoding="utf-8")
    assert "Service mode: robot on its stand." in MAIN and "Service mode: robot on its stand." in CH[3]
    assert "Manual mode: phones and programs may drive again." in MAIN and \
        "Manual mode: phones and programs may drive again." in CH[3]
    assert '"type service first (robot on its stand)"' in modes
    assert "Refused: type service first (robot on its stand)." in CH[3] and 'Refused: %s.' in MAIN
    for ch in (3, 5):
        assert "`service`" in CH[ch] and "`service off`" in CH[ch], ch
    ch3 = CH[3]
    assert ch3.index("`service`") < ch3.index("`cal fl 10`") < ch3.index("`service off`")   # service around cal/test



JOB_H = (FW / "lib" / "rover_core" / "src" / "rover_job.h").read_text(encoding="utf-8")
MODES_H = (FW / "lib" / "rover_core" / "src" / "rover_modes.h").read_text(encoding="utf-8")
FORKLIFT_INO = (FW / "lib" / "SalboticsRobot" / "examples" / "Forklift" / "Forklift.ino").read_text(encoding="utf-8")


def test_chapter_6_commands_exist():
    """CP-F9: every console command chapter 6 names is one the firmware knows."""
    commands = _commands()
    used = set()
    for span in re.findall(r"`([^`\n]+)`", CH[6]):
        m = re.fullmatch(r"([a-z]+)((?: (?:-?\d+(?:\.\d+)?|on|off|pause|resume|take|stop))*)", span)
        if m and (m.group(2) or m.group(1) in commands):
            used.add(m.group(1))
    assert {"job", "service", "strim", "test", "fork", "drive", "status"} <= used
    assert used <= commands, used - commands


def test_chapter_6_messages_are_the_firmwares():
    """CP-F9: what chapter 6 says the robot prints is what the firmware prints."""
    for note in ("job finished: box set down", "paused: obstacle ahead (side laser); carries on 3 s after it clears",
                 "still blocked after 30 s: clear the way, then job resume", "no box found on the forks",
                 "the box slipped off while lifting"):
        assert f'"{note}"' in JOB_H and note in CH[6], note
    assert '"the driving phone left: job resume carries on"' in MAIN and         "the driving phone left: job resume carries on" in CH[6]
    assert '"stopped by a person"' in MAIN and "`Job: stopped by a person ...`" in CH[6]
    assert 'Serial.printf("Job: %s (step %s, %s)\\n"' in MAIN
    assert "`Job: job finished: box set down (step done, finished)`" in CH[6]
    assert '"JOB: approach up to %.0f cm, turn %.0f deg, drop %.0f cm. Enter stops; job pause / job take.\\n"' in MAIN
    jd = (const(CONFIG, "kJobApproachCm"), const(CONFIG, "kJobTurnDeg"), const(CONFIG, "kJobDropCm"))
    assert f"`JOB: approach up to {jd[0]:.0f} cm, turn {jd[1]:.0f} deg, drop {jd[2]:.0f} cm." in CH[6]
    assert f"`job {jd[0]:.0f} {jd[1]:.0f} {jd[2]:.0f}`" in CH[6]
    for msg in ("Job refused: the job needs the forklift pack (lift not found).",
                "Job refused: the robot is still moving: stop it first.", "Service mode: robot on its stand.",
                "Manual mode: phones and programs may drive again.", "STOP pressed on a phone"):
        assert msg in MAIN and msg in CH[6], msg
    assert '"service mode: phones may only watch and STOP"' in MODES_H
    assert "`Refused: service mode: phones may only watch and STOP.`" in CH[6]
    for line in ("1 HOME: finding the bottom switch", "Done: box moved, robot at x = ", "Forklift job stopped: "):
        assert line in FORKLIFT_INO, line
    assert "ends with `mode manual`" in CH[6] and '" | %.0f counts/turn | %s | mode %s\\n"' in MAIN
    for n in ("kCarryMm", "kCreepZoneMm"):
        assert f"{const(CONFIG, n):.0f}" in CH[6], n
    assert f"about {const(CONFIG, 'kCreepMps'):.2f} m/s" in CH[6]



OFFROAD = json.loads((ROOT / "sim" / "out" / "offroad_check.json").read_text(encoding="utf-8"))
OFFROAD_CAD = json.loads((ROOT / "cad" / "rover" / "out" / "offroad_checks.json").read_text(encoding="utf-8"))


def test_chapter_7_commands_and_messages_are_the_firmwares():
    """CP-O5: chapter 7's commands exist; its quoted messages are the firmware's own."""
    commands = _commands()
    used = set()
    for span in re.findall(r"`([^`\n]+)`", CH[7]):
        m = re.fullmatch(r"([a-z]+)((?: (?:-?\d+(?:\.\d+)?|fl|rl|fr|rr|on|off|std|offroad))*)", span)
        if m and m.group(1) not in ("fl", "rl", "fr", "rr") and (m.group(2) or m.group(1) in commands):
            used.add(m.group(1))
    assert {"service", "chassis", "zero", "cal", "test", "status", "drive", "go"} <= used
    assert used <= commands, used - commands
    assert '"Chassis: %s (%.0f mm wheels, %.0f rpm gearbox at 6 V, %.0f counts per wheel turn, top speed "' in MAIN
    assert ("`Chassis: offroad (100 mm wheels, 77 rpm gearbox at 6 V, 3432 counts per wheel turn, top speed "
            f"{OFFROAD['gearbox']['choice']['top_speed_mps']:.2f} m/s). Saved; run cal and test for the new wheels.`") in CH[7]
    assert 'Serial.printf("Tilt warning: %s.\\n", w);' in MAIN and "`Tilt warning: 20 deg, warning at 20.`" in CH[7]
    assert '"tilted %.0f deg: rollover guard (stop at %.0f deg)"' in MAIN and "rollover guard (stop at 30 deg)" in CH[7]
    assert 'Serial.printf("Wheel slip: %s.\\n", w);' in MAIN and "`Wheel slip: rear-left.`" in CH[7]
    assert "Refused: type service first (robot on its stand)." in CH[7]


def test_chapter_7_numbers_match_the_sums_and_the_cad():
    """CP-O5: every number chapter 7 takes from the sums or the CAD is the current one."""
    ms = OFFROAD["max_step_mm"]
    assert f"about **{ms['kerb_mu_0.8']['robot']:.0f} mm straight on**" in CH[7]
    assert f"({ms['soft_tread_mu_1.0']['robot']:.0f} mm with soft tread, {ms['grass_mu_0.6']['robot']:.0f} mm" in CH[7]
    assert f"{OFFROAD['loads']['required_stall_kgcm']} kg·cm" in CH[7]
    assert f"about {OFFROAD['tipping']['lowest_deg']:.1f} deg at the earliest" in CH[7]
    assert f"{OFFROAD_CAD['ground_clearance_mm']['lowest_body_part']} mm" in CH[7]
    assert f"+/-{OFFROAD_CAD['swing']['stop_deg']} deg on stop bolts" in CH[7]
    assert f"**{OFFROAD_CAD['stop_bolts']['below_deck_mm']:.0f} mm below the deck's underside**" in CH[7]
    assert f"about {OFFROAD_CAD['mass_g']['total'] / 1000:.2f} kg" in CH[7]
    assert f"{OFFROAD_CAD['pivot_above_axle_mm']:.0f} mm above the axle" in CH[7]
    lo, hi = (round(c * const(CONFIG, "kOffroadMotorRpmAt6V") / const(CONFIG, "kMotorRpmAt6V")) for c in (60, 140))
    assert f"about {lo}-{hi} rpm instead of 60-140" in CH[7]
    assert "measured, not promised" in CH[7]                          # D-026: the 40 mm kerb at an angle


STUCK = (ROOT / "firmware" / "lib" / "rover_core" / "src" / "rover_stuck.h").read_text(encoding="utf-8")


def test_chapter_7_keep_moving_messages_and_numbers_are_the_firmwares():
    """CP-T4: section 7.8 quotes the firmware's own messages and thresholds (CP-T1, CP-T2)."""
    sec = " ".join(CH[7].split("## 7.8 Keep moving")[1].split())
    for fmt, shown in [
        ('"Traction control %s%s\\n", g_traction_on ? "on" : "off"', "Traction control on: a wheel spinning faster"),
        ("\": a wheel spinning faster than its partner is slowed to the partner's speed.\"",
         "`Traction control on: a wheel spinning faster than its partner is slowed to the partner's speed.`"),
        ('"Stuck: %s. Try %d of %d: back %.0f cm%s.', "`Stuck: the wheels get power but do not turn. Try 1 of 3: back 10 cm, aim 20 deg left, carry on.`"),
        ('"Free again (try %d): carrying on.', "`Free again (try 2): carrying on.`"),
        ('"Stuck: help me (%s; %d tries did not free it).', "`Stuck: help me (the wheels get power but do not turn; 3 tries did not free it).`"),
        ('"Stuck: %s: wheels stopped. Drive another way (back off or turn).', "`Stuck: the wheels get power but do not turn: wheels stopped. Drive another way (back off or turn).`"),
        ('all_stop("Tipped over: set me back on my wheels")', "`STOP: Tipped over: set me back on my wheels`"),
        ('"Refused: tipped over: set me back on my wheels."', "`Refused: tipped over: set me back on my wheels.`"),
        ('"Back on its wheels: moves allowed again."', "`Back on its wheels: moves allowed again.`")]:
        assert fmt in MAIN, fmt
        assert shown in sec, shown
    for sign in ("the wheels get power but do not turn", "the wheels turn but the front laser shows no progress",
                 "the wheels turn but the gyro shows no turn"):
        assert f'"{sign}"' in STUCK and sign in sec
    nums = {"kTractionMargin": "15 %", "kTractionMinRpm": "+ 10 rpm", "kStallVolts": "3 V or more",
            "kStallRpm": "slower than 3 rpm", "kStallHoldS": "for 1 s", "kStuckLaserTravelM": "10 cm forward",
            "kStuckLaserMinM": "less than 4 cm", "kStuckTurnEncDeg": "30 deg", "kRecoverTries": "up to 3 times",
            "kRecoverBackCm": "back 10 cm", "kRecoverTurnDeg": "aim 20 deg", "kTippedDeg": "more than 60 deg",
            "kUprightDeg": "under 30 deg for 2 s"}
    vals = {"kTractionMargin": 0.15, "kTractionMinRpm": 10, "kStallVolts": 3, "kStallRpm": 3, "kStallHoldS": 1,
            "kStuckLaserTravelM": 0.10, "kStuckLaserMinM": 0.04, "kStuckTurnEncDeg": 30, "kRecoverTries": 3,
            "kRecoverBackCm": 10, "kRecoverTurnDeg": 20, "kTippedDeg": 60, "kUprightDeg": 30}
    for name, text in nums.items():
        assert const(CONFIG, name) == vals[name], name
        assert text in sec, text
    assert const(CONFIG, "kUprightHoldS") == 2
