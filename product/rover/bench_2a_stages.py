"""The staged bench plan of Explorer 6 (CP-H5, D-038): every part proven on the bench before it goes in the robot.

Imported by bench_sheets.py (BENCH_2A_STAGES.md), bench_kit.py (which tool or rig each step uses) and bench_results.py
(pass / fail of the measured values). Expected values come from the sums; each names its label.
A measured step has lo / hi (the pass range) and a unit; the others are looked at, yes or no.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "sim"))
import bench_owner as OW  # noqa: E402

H = json.loads((HERE / "e6_harness.json").read_text(encoding="utf-8"))
SIZE = json.loads((ROOT / "sim" / "out" / "rover2_check.json").read_text(encoding="utf-8"))
CON = json.loads((ROOT / "sim" / "out" / "rover2_contact.json").read_text(encoding="utf-8"))
CAD = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
RU = {k: v["value"] for k, v in H["rules"].items()}
KIND = {k: v["source"].split(":")[0] for k, v in H["rules"].items()}

STALL_A, I0_A, STALL_KGCM, CPR = 5.5, 0.2, 27.0, 4480        # Pololu 37D 70:1, 12 V table (Supplier-published)
R_OHM = 12.0 / STALL_A
LIMIT_A = RU["motor_peak_a"]
KGCM_PER_A = STALL_KGCM / (STALL_A - I0_A)
LIMIT_KGCM = round((LIMIT_A - I0_A) * KGCM_PER_A, 1)
ARM_MM = 200.0                                                # Design: torque arm (bench_kit.py)
LIMIT_KG = round(LIMIT_KGCM / (ARM_MM / 10), 2)
SLOPE_KGCM, SLOPE_A = SIZE["drive"]["choice"]["slope_kgcm"], RU["motor_slope_a"]
WHEEL_R = SIZE["geometry"]["wheel_d_mm"] / 20.0               # cm
BRAKE_KG = round(SLOPE_KGCM / WHEEL_R, 2)
MASS = CAD["mass"]["total_g"] / 1000
WHEEL_G = CAD["inputs"]["wheel_mass_g"]["value"] if "wheel_mass_g" in CAD["inputs"] else 170.0
DAMP = CON["dampers"]
US_DEG, STROKE_S = 11.1, 6.25                                 # what the firmware assumes; the steps judge the readings against these
ACT = CAD["knee_lift"]["actuator"]

SUPPLY = ("Bench supply: the owner's 36 V current-limited unit (Owner). It must give 12 V at 5 A for stage 2. Set the "
          "limit with the output off, then switch on.")


def st(i, what, how, tools, expect, label, rule, unit=None, lo=None, hi=None, feed=""):
    return {"id": i, "what": what, "how": how, "tools": tools, "expect": expect, "label": label, "rule": rule, "unit": unit,
            "lo": lo, "hi": hi, "feed": feed}


def harness_steps():
    out = []
    for n, c in enumerate((c for c in H["cables"] if c["plug"]), 1):
        out.append(st(f"S6.{n}", f"Cable {c['tag']} ({len(c['cores'])} wires, {c['plug']} plug)",
                      "every pin end to end, then each pin to every other pin and to the body; again on one wire while a helper "
                      "turns the arm, knee, bogie and steering to both stops", ["multimeter"],
                      "end to end under 1 ohm; everything else open", "Design", "no open, no short, in any pose"))
    n = len(out)
    for c in (c for c in H["cables"] if not c["plug"]):
        n += 1
        out.append(st(f"S6.{n}", f"Board cable {c['tag']} ({len(c['cores'])} wires)", "every wire end to end and to its neighbours",
                      ["multimeter"], "end to end under 1 ohm; neighbours open", "Design", "no open, no short"))
    out.append(st(f"S6.{n + 1}", "Wrong plugs", "try each kind of inline plug in every other kind's receptacle by hand, unpowered", ["none"],
                  "no two kinds mate (keyed by circuit count)", "Design", "none latches"))
    return out


def stages():
    S = []
    S.append((1, "Drive board alone", "USB, then 12 V at a 0.3 A limit", [
        st("S1.1", "No shorts", "unpowered: J1 +/-, 3.3 V and 5 V to ground", ["multimeter"], "over 100 ohm each", "Assumption",
           "no short"),
        st("S1.2", "Flash over USB", "BOOTSEL + RESET, copy rover2_drive.uf2", ["USB cable"], "the board restarts; its LED blinks once a "
           "second", "Design", "LED blinks"),
        st("S1.3", "3.3 V rail", "on USB power, at U3", ["multimeter"], "3.3 V", "Supplier-published (AP2112K)", "3.2 to 3.4 V", "V", 3.2, 3.4),
        st("S1.4", "Current at 12 V", "12 V at J1, limit 0.3 A, nothing else plugged in", ["bench supply"], "under 0.1 A", "Assumption",
           "under 0.1 A, limit light off", "A", 0.0, 0.1),
        st("S1.5", "Outputs braked", "every M1A to M2B pin of J6-J9 to ground, before any command", ["multimeter"], "0 V (10 k pull-downs)",
           "Design", "all under 0.1 V", "V", -0.1, 0.1),
        st("S1.6", "Link", "plug the brain's J18, type `status`", ["USB cable"], "`drive board answering`", "Design", "answers"),
        st("S1.7", "Watchdog", "unplug J18 with the LED in sight", ["none"], "`drive board NOT answering`; outputs stay at 0 V", "Design",
           "outputs stay braked"),
        st("S1.8", "Pack voltage reading", "`status` against the meter at J1", ["bench supply", "multimeter"], "12.0 V", "Design",
           "within 0.2 V of the meter (give the difference)", "V", -0.2, 0.2)]))
    S.append((2, "One motor and its driver", "12 V, limit 3.5 A (5 A supply)", [
        st("S2.1", "Lead colours", "meter: motor pair about 2 ohm; encoder supply pair not a short", ["multimeter"],
           f"motor about {R_OHM:.1f} ohm", "Calculated", "as the cable list", "ohm", 1.5, 4.0),
        st("S2.2", "Direction", "`motor rl 20` forward, wheel off the bench; `status` six-wheel counts", ["bench supply"], "forward as the arrow; encoder counts up",
           "Design", "both agree"),
        st("S2.3", "Counts a turn", "`zero`, ten wheel turns by hand, `status` shows that wheel's count since zero, divide by 10; another gearbox: `cal <wheel> 10` saves it", ["none"],
           f"{CPR}", "Supplier-published (64 CPR x 70:1)", "within 2 %", "counts", CPR * 0.98, CPR * 1.02, "counts a turn"),
        st("S2.4", "Stall current at 12 V", "motor straight on the supply at 6 V, limit 3.5 A, shaft held by the torque arm, 0.5 s; clamp "
           "meter reading x 2", ["bench supply", "clamp meter", "torque arm"], f"{STALL_A} A ({STALL_A / 2} A at 6 V)", "Supplier-published",
           "within 20 % (give the doubled value)", "A", STALL_A * 0.8, STALL_A * 1.2, "motor current at a load"),
        st("S2.5", "No-load current", "through its MDD3A, full speed", ["clamp meter"], f"{I0_A} A", "Supplier-published", "under 0.4 A", "A",
           0.0, 0.4),
        st("S2.6", "Firmware current limit", "stalled on the torque arm by the board's own command, 2 s", ["clamp meter", "torque arm"],
           f"{LIMIT_A} A", "Calculated", "2.4 to 3.5 A", "A", 2.4, 3.5),
        st("S2.7", "Torque at the limit", f"as S2.6: the {ARM_MM:.0f} mm arm presses the kitchen scale", ["torque arm", "kitchen scale"],
           f"{LIMIT_KG} kg on the scale ({LIMIT_KGCM} kg.cm)", "Calculated", "within 25 %", "kg", round(LIMIT_KG * 0.75, 3),
           round(LIMIT_KG * 1.25, 3)),
        st("S2.8", "Heat, 5 minutes on the slope load", f"a strap over the wheel, luggage scale reading {BRAKE_KG} kg (its pull less the slack "
           f"side), turning slowly; then the IR thermometer", ["luggage scale", "IR thermometer", "clamp meter"],
           f"about {SLOPE_A} A ({SLOPE_KGCM} kg.cm)", "Calculated", "motor can under 60 C (Assumption)", "C", 0.0, 60.0),
        st("S2.9", "Driver heat", "the MDD3A chip at the end of S2.8", ["IR thermometer"], "warm", "Assumption", "under 70 C", "C", 0.0, 70.0)]))
    S.append((3, "Servo and 6 V supply", "12 V, limit 3.5 A", [
        st("S3.1", "BEC no load", "before any servo", ["multimeter"], "6.0 V", "Supplier-published (to be bought)", "5.8 to 6.2 V", "V", 5.8, 6.2),
        st("S3.2", "Centre and range", "`vel 0.01 0` (straight), then the corner's two ends: `vel 0 0.01`, and `drive 20 -60 2000` (`fl`, `rl`) or "
           "`drive 20 60 2000` (`fr`, `rr`); angle gauge on the horn", ["angle gauge"],
           "0; front 60 one way, 46 the other; rear 57 and 43 deg", "Owner (D-047), Simulated", "each end within 10 %, no buzzing"),
        st("S3.3", "Scale", "the pulse change between S3.2's two ends (front 1179 us, rear 1105 us) over the angle turned (deg), before any `cscale`; `cscale <corner> <us/deg>` saves it", ["angle gauge"], f"{US_DEG} us a deg",
           "Assumption", "within 10 %", "us/deg", US_DEG * 0.9, US_DEG * 1.1, "servo scale"),
        st("S3.4", "Stall current (under 1 s)", "hold the horn by a 100 mm bar; clamp meter on the 6 V lead", ["clamp meter"],
           f"{RU['servo_stall_a']} A", "Assumption", "under the plug's 5 A and 3 A a servo", "A", 0.0, 3.0),
        st("S3.5", "BEC under load", "S3.4 with the meter on 6 V", ["multimeter", "clamp meter"], "over 5.0 V", "Assumption", "over 5.0 V", "V",
           5.0, 6.2)]))
    S.append((4, "Knee actuator", "12 V, limit 1.5 A", [
        st("S4.1", "Lead colours and pot", "meter, against Actuonix's sheet: the pot's ends do not change as it moves, the wiper does",
           ["multimeter"], "as the cable list", "Supplier-published (documents disagree)", "agrees"),
        st("S4.2", "Full stroke, no load", "stopwatch, 50 mm out", ["none"], f"{STROKE_S} s (8 mm/s)", "Supplier-published", "within 15 %", "s",
           STROKE_S * 0.85, STROKE_S * 1.15, "stroke time (`kstroke`)"),
        st("S4.3", "Stroke length", "rule, eye to eye, in and out", ["none"], "50 mm (118 to 168)", "Supplier-published", "49 to 51 mm", "mm", 49.0, 51.0),
        st("S4.4", "Current at the end stop", "clamp meter, under 1 s", ["clamp meter"], f"{RU['knee_stall_a']} A", "Assumption", "under 1.0 A", "A",
           0.0, 1.0),
        st("S4.5", "Push", "push down on the luggage-scale hook or a platform, 12 V", ["luggage scale"],
           f"{ACT['force_rated_n']:.0f} N rated, {ACT['force_max_n']} N needed at most", "Supplier-published / Calculated",
           "over the need x 1.3", "N", round(ACT["force_max_n"] * 1.3, 1), 400.0)]))
    S.append((5, "Sensors", "USB power", [
        st("S5.1", "Three angle sensors", "`status` with each on its own plug (J19, J20, J21)", ["USB cable"], "all answer", "Design", "no fault"),
        st("S5.2", "Angle scale", "turn a magnet 90 deg on the angle gauge", ["angle gauge"], "90 deg", "Supplier-published", "88 to 92", "deg", 88.0,
           92.0),
        st("S5.3", "Magnet gap", "feeler or 1 mm card between magnet and chip", ["none"], "about 1 mm", "Design", "0.5 to 1.5 mm", "mm", 0.5, 1.5),
        st("S5.4", "Pack current reading", "`izero` with nothing running, then 1 A through a load at J1: `status` against the clamp meter", ["bench supply", "clamp meter"], "1.0 A",
           "Design", "difference under 0.1 A (give the difference)", "A", -0.1, 0.1),
        # E6_GAPS A6: the lasers and the IMU (E6_COMMISSIONING.md sections 7 and 11)
        st("S5.5", "Laser distance", "`laser` shows all three; a flat white card square to each laser in turn, 300 mm from it by the ruler",
           ["none"], "300 mm", "Design", "each within 10 % (give the worst one)", "mm", 270.0, 330.0),
        st("S5.6", "Lasers in the right plugs", "`laser`; a hand 40 mm in front of one laser at a time, the others clear", ["none"],
           "only that laser's own name reads near", "Design", "front-left, front and front-right each right"),
        st("S5.7", "Dead laser", "robot still, unplug one laser at the brain carrier (its J15, J16 or J17); then power off, plug it in, power on", ["none"],
           "`STOP: ... laser not answering` with its name, in under 1 s", "Design", "so, for each of the three"),
        st("S5.8", "IMU turn direction", "`pose`, turn the robot or the carrier 90 deg to the left by hand, flat on the bench; `pose` again", ["none"],
           "the heading grows by 90 deg", "Design", "plus 80 to 100 deg (a minus: the IMU is fitted the other way up)", "deg", 80.0, 100.0),
        st("S5.9", "IMU tilt", "after `level`: tip the nose up 10 deg by the angle gauge, read `status`", ["angle gauge"], "tilt 10 deg",
           "Design", "8 to 12 deg", "deg", 8.0, 12.0),
        st("S5.10", "v1.1: four floor sensors start", "all four on the hub, `grid on`, restart; wait 10 s, `grid` twice, 10 s apart. Then press only the "
           "brain's RST button and do it again", ["USB cable"], "4 of 4 found, 15 pictures/s each, lasers still reading, both times", "Supplier-published / Design",
           "4 of 4 and 13 or more, both times", "1/s", 13.0, 16.0),
        st("S5.11", "v1.1: picture the right way round", "a hand 200 mm in front of the top left quarter of the front-left sensor's view (as the "
           "sensor looks), then `grid show fl`; the same for `grid show fr`, `grid show rl` and `grid show rr`", ["USB cable"], "the small numbers are at the top left", "Supplier-published (lens) / Assumption (carrier)",
           "so, for all four; otherwise set kQuarterTurns in rover_grid.h"),
        st("S5.12", "v1.1: where daylight begins", "`grid show fl` in a lit room, then at a sunny window; note the light value both times", ["USB cable"],
           "under 7, then over 10", "Assumption", "the two are clearly apart; set kSunKcps in rover_grid.h between them"),
        st("S5.13", "v1.1: difficult floors", "the sensor in its bracket at its height, over the floors it will meet: black, shiny, tiles, carpet, wet; `grid` for "
           "1 min each", ["none"], "floor, all the time", "Design (only dark grey is simulated)", "no edge, no low thing; a floor that fails is off limits")]))
    S.append((6, "Harness, in the robot, unpowered", "packs out", harness_steps()))
    idle = round(0.1 + 4 * 0.01 + 4 * 0.05, 2)
    S.append((7, "First power-up of the robot", "bench supply in J1, 12 V, limit 2 A, wheels in the air, a hand on the switch", [
        st("S7.1", "Idle", "supply on, no command", ["bench supply"], f"about {idle} A", "Assumption", "under 0.5 A", "A", 0.0, 0.5),
        st("S7.2", "Self-test", "`service`, then `test`", ["bench supply"], "12 of 12 checks", "Design", "12 of 12"),
        st("S7.3", "All six at speed", "`wstep 60 3000`", ["bench supply"], f"under {6 * I0_A + idle:.1f} A after the start", "Calculated",
           "under 2 A, no limit light", "A", 0.0, 2.0),
        st("S7.4", "Steering", "`vel 0.01 0` (straight), `drive 20 -60 2000` (left), `drive 20 60 2000` (right)", ["angle gauge"],
           "0, and 60 deg at the front corner inside the turn", "Owner (D-028)", "no rubbing, no "
           "cable pulled"),
        st("S7.5", "Knees", "`kpot` calibration (manual 2.3), then `knee drive`, `knee up`, `knee down`, and a "
           "J29 plug pulled during a move", ["bench supply"], "each knee to its target within 1 %; the pulled plug "
           "stops both", "Design", "no fault, then kKneeFault"),
        st("S7.7", "Tilt stop, and its direction", "a second person holds the body nose up past 30 deg, hands clear of the wheels; type `vel 0.1 0` "
           "once, then `vel -0.1 0` once", ["angle gauge"], "a STOP at 30 deg; then the wheels stay still for forward and turn briefly for "
           "backward", "Owner (D-045)", "so (the other way round: the IMU faces backwards)"),
        st("S7.6", "Stop", "unplug J18 while the wheels turn", ["none"], "brakes within 0.1 s", "Design", "brakes")]))
    S.append((8, "On the pack, then the whole robot", "3S pack charged, the 20 A switch in reach", [
        st("S8.1", "Mass", "the finished robot hung from the luggage scale", ["luggage scale"], f"{MASS:.2f} kg", "Calculated (CAD)", "within 10 %", "kg",
           round(MASS * 0.9, 3), round(MASS * 1.1, 3), "robot mass"),
        st("S8.2", "Wheel mass", "one wheel with its hub", ["kitchen scale"], f"{WHEEL_G:.0f} g", "Supplier-published", "within 20 %", "g", WHEEL_G * 0.8,
           WHEEL_G * 1.2, "wheel mass"),
        st("S8.3", "Damper rate", "hang a known weight on the bogie's front wheel, film the drop: torque (N.m) over speed (rad/s)",
           ["kitchen scale", "phone camera"], f"{DAMP['chosen_nms_rad']} N.m.s/rad (useful {DAMP['c_min_nms_rad']} or more to "
           f"{DAMP['c_max_nms_rad']})", "Calculated", "within a factor of 2", "N.m.s/rad", DAMP["chosen_nms_rad"] / 2, DAMP["chosen_nms_rad"] * 2,
           "damper rate"),
        st("S8.4", "Pack voltage", "at J1, charged", ["multimeter"], "12.6 V", "Supplier-published", "12.2 to 12.6 V", "V", 12.2, 12.65),
        st("S8.5", "Switch and fuse", "switch off under power: motors dead, brain alive", ["none"], "brain stays on", "Design", "so"),
        st("S8.6", "Wheel loads", "kitchen scale under each wheel in turn, the other five on the load blocks", ["kitchen scale", "wheel-load blocks"],
           f"{CON['cases']['flat']['loads_n'][0] / 9.81:.2f} kg a wheel", "Calculated", "each within 20 % of the mean"),
        st("S8.7", "The whole-robot checks", "`BENCH_2A.md`, top to bottom", ["kerb block", "ramp", "IR thermometer", "angle gauge"],
           "as that sheet", "Calculated", "every row"),
        # CP-V3 (D-042): the e-stop and the safe state with the power cut (E6_SAFETY.md)
        st("S8.8", "E-stop cuts", "wheels in the air, `wstep 30 2000`, press the e-stop", ["none"],
           "wheels lose power at once, brain stays on, `status` shows the pack under 5 V", "Design",
           "so; repeat as the daily e-stop check"),
        st("S8.9", "No restart", "twist the e-stop out at once, then wait 10 s", ["none"],
           "nothing restarts until RESET", "Design", "so"),
        st("S8.10", "Reset", "press RESET with the phone still sending forward", ["none"],
           "power back; the wheels stay still until `reset` (CP-V8)", "Design", "so"),
        st("S8.11", "Knees hold unpowered", "body on fully raised knees, press the e-stop, wait 1 min; ruler at "
           "the pivots", ["none"], "no drop (the L16 lead screw holds; it must hold 144 N, the CP-V10 worst case "
           "rolling back off the kerb)", "Assumption",
           "under 1 mm drop", "mm", 0.0, 1.0),
        st("S8.12", "Coast and roll", "catch rope tied to the rear, slack 0.6 m; on the ramp at the Slope setup's "
           "angle: release from rest (e-stop pressed), mark where it is after 1 s (video); then from the top at the "
           "Slope speed 0.25 m/s down, press the e-stop, mark 0.5 s later; tape on the ramp",
           ["ramp"], "it rolls: 410 mm in 1 s from rest; 227 mm in 0.5 s from 0.25 m/s (gearbox drag x0.5 to x2: "
           "142 to 544 mm in 1 s)", "Calculated (MuJoCo, CP-V10 E6_SIM_CHECKS)",
           "from rest, within 50 % of 410 mm (give mm)", "mm", 205.0, 615.0)]))
    return S


def steps():
    return {s["id"]: s for _, _, _, rows in stages() for s in rows}


def sheet():
    L = ["# Bench stages: rover 2A, part by part (CP-H5)", "",
         "Generated by `product/rover/bench_sheets.py` from the sums; do not edit by hand. Put each measured value in "
         "`bench_2a_results.json` (one entry per step), then run `python product/rover/bench_results.py`: it marks pass or fail and lists what "
         "feeds back into the sums.", "",
         f"- {SUPPLY}",
         "- **Gate:** no stage starts until every row of the stage before it has passed. A failed row stops the stage.",
         "- Wheels off the ground until stage 8. Safety glasses for stalls. Packs on charge are never left alone.",
         "- The tools and rigs are in `E6_BENCH_KIT.md`.", ""]
    for n, title, power, rows in stages():
        L += [f"## Stage {n}: {title}", "", f"Power: {power}.", "",
              "| Step | Check | How | Tools | Expected (label) | Measured | Pass when | Feeds |", "|---|---|---|---|---|---|---|---|"]
        for r in rows:
            L.append(f"| {r['id']} | {r['what']} | {r['how']} | {', '.join(r['tools'])} | {r['expect']} ({r['label']}) | | {r['rule']} | {r['feed']} |")
        L += ["", f"**Gate {n}: all {len(rows)} rows passed. Date, by: ____________**", ""]
    return "\n".join(L)
