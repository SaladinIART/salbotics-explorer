"""CP-V3 (D-042): the safety page (product/rover/E6_SAFETY.md) against its sources: the hazard ratings add up, the stop
timings are the firmware's, the e-stop's rating checks pass and match the page, and its parts and bench rows exist."""
import csv
import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
R = ROOT / "product" / "rover"
sys.path.insert(0, str(R))
import e6_estop as E  # noqa: E402

DOC = (R / "E6_SAFETY.md").read_text(encoding="utf-8")
SRC = ROOT / "firmware" / "lib" / "rover_core" / "src"


def fw_const(path, name):
    return float(re.search(rf"\b{name}\s*=\s*([\d.]+)", (SRC / path).read_text(encoding="utf-8")).group(1))


def hazard_rows():
    return [[c.strip() for c in line.strip("|").split("|")] for line in DOC.splitlines() if re.match(r"\| H\d+ \|", line)]


def test_every_hazard_is_rated_and_the_control_lowers_or_keeps_it():
    rows = hazard_rows()
    assert [r[0] for r in rows] == [f"H{i}" for i in range(1, len(rows) + 1)] and len(rows) >= 15
    for r in rows:
        s, l, before, control, s2, l2, after = int(r[3]), int(r[4]), int(r[5]), r[6], int(r[7]), int(r[8]), int(r[9])
        assert {s, l, s2, l2} <= {1, 2, 3} and before == s * l and after == s2 * l2 and after <= before, r[0]
        assert control and r[10], r[0]
        assert after <= 3, r[0]                                   # nothing left high (6-9) after its control


def test_h18_says_what_its_score_depends_on():
    """H18 is low only with the sensors and the owner's rule (2026-12-28), and outside Flat the firmware still only warns."""
    rules = (ROOT / "product/rover/manual_e6/teaching_rules.md").read_text(encoding="utf-8")
    assert "**H18 is 2 only with both controls:**" in DOC and "nothing in it keeps a learner in Flat" in DOC
    assert "**Learners drive only in Flat, at 0.25 m/s or less.**" in rules
    assert "**Only the supervisor drives in Slope, Rough or Kerb,**" in rules and "S5.10 to S5.13" in rules


def test_the_hazards_the_plan_names_are_there():
    text = " ".join(" ".join(r[1:3]) for r in hazard_rows()).lower()
    for words in ("wheels", "pinch", "knee", "bogie", "runaway", "tips", "battery fire", "short circuit",
                  "stored energy", "restart", "rolls away"):
        assert words in text, words


def test_stop_timings_are_the_firmwares():
    assert f"100 ms (kTimeoutMs)" in DOC and fw_const("drive_link.h", "kTimeoutMs") == 100
    assert f"200 ms (kLinkLostMs)" in DOC and fw_const("rover2.h", "kLinkLostMs") == 200
    assert f"300 ms (kRemoteHoldMs)" in DOC and fw_const("rover_config.h", "kRemoteHoldMs") == 300
    assert "tilt guard stops at 30 deg" in DOC and fw_const("rover_config.h", "kTiltStopDeg") == 30
    assert "tipped 60 deg" in DOC and fw_const("rover_config.h", "kTippedDeg") == 60
    assert "9.6 V" in DOC and fw_const("drive_core.h", "kPackLowV") == 9.6
    assert "wheel stall 0.5 s" in DOC and fw_const("drive_link.h", "wheel_stall_ms") == 500


def test_robot_numbers_are_the_sums():
    size = json.loads((ROOT / "sim" / "out" / "rover2_check.json").read_text(encoding="utf-8"))
    cad = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
    top = size["drive"]["wheel_rpm_at_top_speed"] * math.pi * fw_const("rover2.h", "kWheelD") / 60
    assert f"up to {top:.2f} m/s" in DOC and f"{size['drive']['wheel_rpm_at_top_speed']} rpm" in DOC
    assert f"tipping needs {size['tipping']['lowest_deg']} deg" in DOC
    assert f"{cad['mass']['total_g'] / 1000:.2f} kg" in DOC
    assert f"{cad['knee_lift']['actuator']['force_max_n']} N worst" in DOC


def test_estop_checks_pass_are_current_and_match_the_page():
    built = E.build()
    saved = json.loads((R / "e6_estop.json").read_text(encoding="utf-8"))
    assert saved == json.loads(json.dumps(built)), "run python product/rover/e6_estop.py"
    assert built["checks"]["all_ok"]
    for row in built["checks"]["rows"]:
        line = next(l for l in DOC.splitlines() if l.startswith(f"| {row['check']}"))
        cells = [c.strip() for c in line.strip("|").split("|")]
        assert float(cells[1].split()[0]) == row["have"], row["check"]
        assert abs(float(cells[2].split()[0]) - row["need"]) < 0.01, row["check"]
    assert f"{built['checks']['coil_current_a']['both']} A" in DOC


def test_estop_is_fail_safe_by_its_circuit():
    # The hold-in is K2's own contact fed through the e-stop, never K1's switched side (held up by the bulk capacitors)
    c = E.__doc__
    assert "node A -- K2 NO contact -- node B" in c and "F2 1 A -- E-stop NC -- node A" in c
    assert "87" not in c.split("\n\n")[1].replace("30-87", "")
    assert "node A -- K2 NO contact -- node B" in DOC


def test_estop_parts_are_in_the_parts_list_and_on_the_bench():
    names = {r[0] for r in csv.reader((R / "rover2_bom.csv").open(encoding="utf-8"))}
    assert {p[0] for p in E.PARTS} <= names
    stages = (R / "BENCH_2A_STAGES.md").read_text(encoding="utf-8")
    for sid in ("S8.8", "S8.9", "S8.10", "S8.11", "S8.12"):
        assert f"| {sid} |" in stages and sid in DOC, sid


def test_handed_on_items_are_in_the_plan():
    plan = (R / "PLAN.md").read_text(encoding="utf-8")
    assert "### CP-V3a:" in plan
    v8 = plan[plan.index("### CP-V8:"):plan.index("### CP-V9:")]
    for words in ("watchdog", "reset", "PCA9685", "opposite"):
        assert words in v8, words


def test_estop_is_drawn_reachable_and_cabled():
    # CP-V3a (D-042): drawn, clear of every part, a hand's room above it over all poses, in the harness and the list
    chk = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
    parts = set(chk["mass"]["by_part_g"])
    assert {"estop", "reset_button", "relay_k1", "relay_k2"} <= parts
    assert chk["checks"]["estop_reach_clear"] and chk["checks"]["electronics_no_clash"]
    assert chk["checks"]["battery_tray_lifts_out"] and chk["sensors"]["estop_reach"]["hit_count"] == 0
    io = json.loads((R / "e6_io_list.json").read_text(encoding="utf-8"))
    row = next(r for r in io["counts"] if r["what"] == "hardware e-stop")
    assert row["cad"] == 1 and row["harness"] == 1


# D-043 asks 1.65 (the rule is 1.5). D-052 (owner, 2026-12-29): the rear arm pivot 1.60, after the steering clamps' 58 g
PAIR_MARGIN = {"rear": 1.60}


def test_d043_headroom_on_the_bolt_and_the_arm_pivot_bearings():
    # CP-V3b (D-043): titanium bogie bolt (non-magnetic: the angle sensor's magnet is on it), 61905 at 4.6 kN
    p = json.loads((ROOT / "sim" / "out" / "rover2_pivot.json").read_text(encoding="utf-8"))
    allow = p["rules"]["bogie_bolt_allow_mpa"] if "rules" in p else None
    src = (ROOT / "sim" / "rover2_pivot.py").read_text(encoding="utf-8")
    assert "titanium grade 5" in src and "(415.0," in src
    neck = p["bogie_bolt"]["11 mm neck, inner end"]["stress_mpa"]
    assert neck <= 0.9 * 415.0
    for hub in ("rear", "front"):
        ms = [v["margin"] for v in p["bearings"][hub].values() if isinstance(v, dict) and "margin" in v]
        assert ms and min(ms) >= PAIR_MARGIN.get(hub, 1.65), hub


def test_d043_knuckle_and_every_bearing_pair():
    # CP-V3c (D-043): 7 mm knuckle at most 0.90 mm; bogie 6201 and kingpin 608 pairs spaced 1 mm wider, 1.65 or more
    fea = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_fea.json").read_text(encoding="utf-8"))
    assert fea["parts"]["knuckle"]["u_max_mm"] <= 0.90 and fea["parts"]["knuckle"]["stress_ok"]
    p = json.loads((ROOT / "sim" / "out" / "rover2_pivot.json").read_text(encoding="utf-8"))
    for hub in ("rear", "front", "bogie", "kingpin"):
        ms = [v["margin"] for v in p["bearings"][hub].values() if isinstance(v, dict) and "margin" in v]
        assert ms and min(ms) >= PAIR_MARGIN.get(hub, 1.65), hub
