"""Wiring manual and cable list for the robot with the carrier PCB (CP-P10, D-023).

    python product/rover/wiring.py
Writes product/rover/WIRING.md (the wiring manual) and product/rover/cables.csv (one row per wire, for making the
pre-made cable set). Plugs and pin names come from pcb/carrier.py, positions from pcb/layout.py and the body CAD
geometry, so the manual cannot drift from the board. Owner (CP-P10 grill): the cables come pre-made and labelled;
crimping is an optional lesson.
Cable lengths: Calculated along the route in the CAD (edges, through the deck's cable hole) + 60 mm slack, rounded
up to 50 mm. Wire colours and the motor's and sensors' own pin orders are Assumptions: read the label on your part.
"""
import csv
import io
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE / "pcb"))
sys.path.insert(0, str(ROOT / "cad" / "rover"))
import carrier as C  # noqa: E402
import features as FT  # noqa: E402
import layout as L  # noqa: E402

DOC = HERE / "WIRING.md"
CSV = HERE / "cables.csv"
G = FT.geometry()
SPEC = FT.SPEC
Z_DECK_TOP = G["zd"] + G["t"]
Z_CARRIER = Z_DECK_TOP + SPEC["two_deck"]["board_standoff_mm"] + 1.6
Z_HOLE_TOP = Z_CARRIER + 8.0            # cables bend over the carrier's hole edge
SLACK_MM = 60.0
LASER = json.loads((ROOT / "cad" / "rover" / "out" / "laser_checks.json").read_text(encoding="utf-8"))["beams"]
FORK = json.loads((ROOT / "cad" / "rover" / "out" / "forklift_checks.json").read_text(encoding="utf-8"))
LINE_HEADER = json.loads((ROOT / "cad" / "rover" / "out" / "line_pack_checks.json").read_text(encoding="utf-8"))[
    "ads1115_header_mm"]
# The PACK ribbon goes down the right side of the front flange: the FYP Pro laser bracket covers the deck front at
# y +/-34 and the forklift mast the flange face at y +/-32 (the line bracket reaches y +/-42), so it runs at y -46.
PACK_SIDE_Y = -46.0


def plug(ref):
    """Where a carrier plug sits (robot mm, on the carrier's top)."""
    x, y, _rot, _ = L.PLACE[ref]
    return (x, y, Z_CARRIER)


def mdd3a(side, part):
    """Left (MD1, y > 0) or right MDD3A: its screw terminals (front edge) or input pins (rear edge)."""
    mx, my, _, _ = L.MDD3A_MOUNTS["MD1" if side == "L" else "MD2"]
    z = Z_CARRIER + SPEC["two_deck"]["mdd3a_standoff_mm"] + 1.6
    if part == "terminals":
        return (mx + L.MDD3A_SIZE[0] / 2 - 4.0, my, z + 5.0)
    return (mx - L.MDD3A_SIZE[0] / 2 + 3.3, my, z + 8.5)


def motor_end(wheel):
    """Cable exit of a motor: its encoder end, inside the body under the deck."""
    sx = 1 if wheel[0] == "F" else -1
    sy = 1 if wheel[1] == "L" else -1
    return (sx * G["axle_x"], sy * (G["y_up_in"] - SPEC["drive"]["motor_length_with_encoder_mm"]), G["axle_z"])


HOLE_LOW = (0.0, 0.0, G["zp"] + 20.0)    # under the deck's cable hole, between the decks
HOLE_TOP = (0.0, 0.0, Z_HOLE_TOP)
BMS = (-27.5, 46.0, G["zp"] + 4.0)
SWITCH = (-G["hx"] + G["t"] + 7.5, -40.0, 37.0)
SWITCH_C = (-G["hx"] + G["t"] + 7.5, SPEC["control_battery"]["switch_y_mm"], 37.0)   # D-025 control switch
BMS_C = (SPEC["control_battery"]["bms_xy_mm"][0] + 22.5, SPEC["control_battery"]["bms_xy_mm"][1] + 8.0,
         G["zp"] + 4.0)                                                                 # control protection board
IMU = (sum(SPEC["imu_mount"]["holes_x_mm"]) / 2, SPEC["imu_mount"]["holes_y_mm"] - 6.0,
       G["zp"] + SPEC["imu_mount"]["standoff_mm"] + 1.6)        # board centre (moved under the carrier, D-025)


def laser(name):
    o = LASER[name]["origin"]
    return (o[0], o[1], o[2])


def route_mm(points):
    """Cables run along edges: x, y and z moves add up (Manhattan)."""
    return sum(abs(a[i] - b[i]) for a, b in zip(points, points[1:]) for i in range(3))


def cut_length(points):
    return int(math.ceil((route_mm(points) + SLACK_MM) / 50.0) * 50)


STEER = json.loads((ROOT / "cad" / "rover" / "out" / "steering_checks.json").read_text(encoding="utf-8"))
# Steering bogie cable path (cad/rover/build_steering.py: CABLE_HOLE 22 mm toward the body from the kingpin, bogie
# plate underside z 59, arm top z 71): up through the bogie plate and the bearing, along the arm, over the deck.
BOGIE_HOLE_X = STEER["kingpin_x_mm"] + 22.0
Z_ARM_TOP = 71.0
SWING_LOOP_MM = 100.0                    # slack loop for the bogie's +/-90 deg twist (Assumption)


def bogie_motor_end(side):
    """Encoder end of a rear motor on the bogie (bogie straight): same y as on the base, at the kingpin's x."""
    sy = 1 if side == "L" else -1
    return (STEER["kingpin_x_mm"], sy * (G["y_up_in"] - SPEC["drive"]["motor_length_with_encoder_mm"]), G["axle_z"])


def forklift_cables():
    """Cables the forklift pack brings (D-024): longer rear motor cables through the bogie, the servo supply and the
    servo board's I2C lead. Same format as cables(); lengths add the swing loop where a cable crosses the bearing."""
    out = []

    def add(tag, what, a_desc, a_plug, b_desc, b_plug, awg, wires, route, loop=0.0, note="", branch=None):
        def cut(r):
            return int(math.ceil((route_mm(r) + SLACK_MM + loop) / 50.0) * 50)
        out.append({"tag": tag, "what": what, "a_ref": a_desc.split()[0], "a_desc": a_desc, "a_plug": a_plug,
                    "b_desc": b_desc, "b_plug": b_plug, "awg": awg, "wires": wires,
                    "length_mm": max(cut(route), cut(branch)) if branch else cut(route), "note": note,
                    "routes": [list(route)] + ([list(branch)] if branch else [])})

    over = [(BOGIE_HOLE_X, 0.0, G["axle_z"] + 20.0), (BOGIE_HOLE_X, 0.0, Z_ARM_TOP + 4.0),
            (-G["hx"], 0.0, Z_ARM_TOP + 4.0)]
    for code, drv, ch, enc in C.WHEELS:
        if code[0] != "R":
            continue
        side = code[1]
        trunk = [bogie_motor_end(side)] + over
        add(f"MOT-{code}-FK", f"{code} motor on the steering bogie (forklift pack; replaces MOT-{code})",
            f"{enc} JST-XH 4P + 2 ferrules ({'left' if side == 'L' else 'right'} MDD3A {ch}A / {ch}B)",
            "JST-XH 4P housing + 2 ferrules 0.5 mm2", f"{code} motor's 6-pin plug", "JST-PH 2.0 6P (Assumption)", 24,
            [("GND", "black", "GND", "GND"), ("3V3", "blue", "3V3", "3V3 (encoder VCC)"), ("A", "yellow", "A", "C1"),
             ("B", "green", "B", "C2"), (f"{ch}A", "red", f"MDD3A {ch}A", "M1"), (f"{ch}B", "white", f"MDD3A {ch}B", "M2")],
            trunk + [plug(enc)], SWING_LOOP_MM,
            "Up through the bogie plate's 16 mm hole and the bearing's centre, along the arm, over the deck's rear "
            "edge. Leave the loop above the bearing slack: the bogie turns it +/-90 deg.",
            branch=trunk + [mdd3a(side, "terminals")])
    module = (-160.0, -25.0, Z_ARM_TOP + 6.0)                 # 6 V module on the arm (build_steering.py BOARDS)
    board = (-160.0, 25.0, Z_ARM_TOP + 6.0)                   # PCA9685 on the arm
    add("SRV-PWR", "fused battery to the 6 V servo module (forklift pack)", "J19 screw terminal (SERVO)",
        "ferrules, 0.5 mm2", "6 V module IN+ / IN-", "solder or screw terminal (module's own pads)", 20,
        [("SRV+", "red", "SRV+", "IN+"), ("GND", "black", "GND", "IN-")],
        [plug("J19"), (-G["hx"], 22.5, Z_CARRIER + 6.0), (-G["hx"], -25.0, Z_ARM_TOP + 6.0), module],
        note="Set the module to 6.0 V with a meter BEFORE connecting the servo board.")
    add("SRV-6V", "6 V module to the servo board's V+ terminal (forklift pack)", "6 V module OUT+ / OUT-",
        "solder or screw terminal", "PCA9685 V+ / GND screw terminal", "ferrules, 0.5 mm2", 20,
        [("6V", "red", "OUT+", "V+"), ("GND", "black", "OUT-", "GND")],
        [module, board], note="Servo power only: the board's logic VCC comes from the I2C lead (3.3 V).")
    add("I2C-SRV", "I2C lead to the servo board (forklift pack)", "J14 JST-XH 4P", "JST-XH 4P housing",
        "PCA9685 header (GND OE SCL SDA VCC V+ ...: Assumption, read yours)", "Dupont 1x6 female housing", 26,
        [("GND", "black", "GND", "GND"), ("3V3", "red", "3V3", "VCC"), ("SDA", "blue", "SDA", "SDA"),
         ("SCL", "yellow", "SCL", "SCL")],
        [plug("J14"), (-G["hx"], 4.0, Z_CARRIER + 6.0), (-G["hx"], 25.0, Z_ARM_TOP + 6.0), board],
        note="OE stays unconnected (the board pulls it low: outputs on). VCC is 3.3 V logic; never 6 V here.")
    return out


# Plugs with no cable in the base set: the forklift pack brings its own (D-024 steering)
PACK_PLUGS = {"J14": "forklift pack: PCA9685 servo board (I2C, 0x40)",
              "J19": "forklift pack: fused battery to its 6 V servo module"}


def fork_laser_lead_mm():
    """FYP Pro + forklift: the front laser sits on the fork carriage, so the forklift pack brings a longer LAS-F.
    Route at full lift: over the deck's front edge beside the mast, down beside the carriage's edge, across its front
    face to the sensor, plus a loop as long as the lift travel."""
    fl = FORK["fork_laser"]
    o = fl["beam"]["high"]["origin_mm"]
    y = -(fl["carriage_half_width_mm"] + 3.0)
    route = [plug("J17"), (G["hx"], y, Z_DECK_TOP), (FORK["geometry"]["car_face"] + G["t"], y, o[2]), tuple(o)]
    return int(math.ceil((route_mm(route) + FORK["lift_mm"] + SLACK_MM) / 50.0) * 50)


# Each cable: tag (printed on both ends), what, end A (on the carrier unless noted), end B, wire gauge, and wires as
# (signal, colour, pin name at end A, pin at end B). For carrier plugs, the pin names are carrier.py's.
MOTOR_PINS = "M1, GND, C1, C2, 3V3, M2 (as printed on the JGA25-370 encoder board: Assumption, read yours)"


def cables():
    out = []

    def add(tag, what, a_ref, a_desc, a_plug, b_desc, b_plug, awg, wires, route, note="", branch=None):
        """branch: a second route (split cables): the cut length covers the longer leg."""
        length = max(cut_length(route), cut_length(branch)) if branch else cut_length(route)
        out.append({"tag": tag, "what": what, "a_ref": a_ref, "a_desc": a_desc, "a_plug": a_plug,
                    "b_desc": b_desc, "b_plug": b_plug, "awg": awg, "wires": wires,
                    "length_mm": length, "note": note,
                    "routes": [list(route)] + ([list(branch)] if branch else [])})   # drawn by the landing page

    add("BAT", "battery to the carrier", "J1", "J1 battery plug (right edge)", "XT30 female",
        "protection board P+ / P-", "solder or screw terminal (board's own pads)", 18,
        [("BAT+", "red", "BAT+", "P+"), ("BAT-", "black", "BAT-", "P-")],
        [BMS, HOLE_LOW, HOLE_TOP, (plug("J1")[0], -L.BOARD["y1"] + 0.0 - 5.0, Z_CARRIER)])
    add("SW", "power switch", "J2", "J2 switch terminal", "ferrules, 0.75 mm2", "rocker switch (rear flange)",
        "6.3 mm female spade crimps (insulated)", 18,
        [("BAT_FUSED", "red", "IN", "switch terminal 1"), ("VMOT_SW", "red, white tag", "OUT", "switch terminal 2")],
        [SWITCH, HOLE_LOW, HOLE_TOP, plug("J2")], "Switch must be rated 10 A DC or more.")
    # D-025: the control pack (holder and protection board placed in CP-B3, switch in the rear flange at y +40)
    add("CTRL", "control pack to the carrier, through the control switch", "J20", "J20 control pack terminal",
        "ferrules, 0.75 mm2", "control protection board P- and the control switch (rear flange)",
        "solder (board's own pads) / 6.3 mm female spade crimps", 18,
        [("CTRL_IN", "red", "VIN", "control switch terminal 2"), ("GND", "black", "GND", "control protection board P-")],
        [BMS_C, SWITCH_C, HOLE_LOW, HOLE_TOP, plug("J20")],
        "The switch sits in the + lead: protection board P+ to switch terminal 1 (a short red wire in the same "
        "harness), switch terminal 2 to J20 VIN.")
    for side, ref in (("L", "J3"), ("R", "J4")):
        add(f"PWR-{side}", f"{'left' if side == 'L' else 'right'} MDD3A power", ref, f"{ref} driver supply",
            "ferrules, 0.75 mm2", f"{'left' if side == 'L' else 'right'} MDD3A VB+ / VB- terminals",
            "ferrules, 0.75 mm2", 18, [("VB+", "red", "VB+", "VB+"), ("VB-", "black", "VB-", "VB-")],
            [plug(ref), mdd3a(side, "terminals")])
    for side, ref in (("L", "J5"), ("R", "J6")):
        colours = {"M1A": "orange (red tag)", "M1B": "yellow", "5VO": "not fitted", "GND": "black", "M2A": "green",
                   "M2B": "blue"}
        add(f"SIG-{side}", f"{'left' if side == 'L' else 'right'} MDD3A control", ref, f"{ref} JST-XH 6P",
            "JST-XH 6P housing", f"{'left' if side == 'L' else 'right'} MDD3A input pins (M1A M1B 5VO GND M2A M2B)",
            "Dupont 1x6 female housing", 26,
            [(p, colours[p], p, p) for p in C.MDD3A if p != "5VO"],
            [plug(ref), mdd3a(side, "pins")],
            "Position 3 (5VO) stays empty. The M1A end has a red tag: a cable turned round at the MDD3A would put "
            "its 5 V output on ground.")
    for code, drv, ch, enc in C.WHEELS:
        side = "L" if drv == "J5" else "R"
        trunk = [motor_end(code), HOLE_LOW, HOLE_TOP]
        add(f"MOT-{code}", f"{code} motor: encoder to the carrier, power to the MDD3A", enc,
            f"{enc} JST-XH 4P (encoder) + 2 ferrules ({'left' if side == 'L' else 'right'} MDD3A {ch}A / {ch}B)",
            "JST-XH 4P housing + 2 ferrules 0.5 mm2", f"{code} motor's 6-pin plug", "JST-PH 2.0 6P (Assumption)",
            24,
            [("GND", "black", "GND", "GND"), ("3V3", "blue", "3V3", "3V3 (encoder VCC)"), ("A", "yellow", "A", "C1"),
             ("B", "green", "B", "C2"), (f"{ch}A", "red", f"MDD3A {ch}A", "M1"),
             (f"{ch}B", "white", f"MDD3A {ch}B", "M2")],
            trunk + [plug(enc)],
            f"Split cable (encoder leg {cut_length(trunk + [plug(enc)])} mm, motor power leg "
            f"{cut_length(trunk + [mdd3a(side, 'terminals')])} mm): 4 encoder wires to {enc}, 2 motor wires to the {'left' if side == 'L' else 'right'} "
            f"MDD3A's {ch}A / {ch}B terminals. Motor pins: {MOTOR_PINS}. Right-side motors use the same cable; the "
            "firmware reverses them.",
            branch=trunk + [mdd3a(side, "terminals")])
    add("IMU", "IMU (FYP Pro)", "J13", "J13 JST-XH 4P", "JST-XH 4P housing", "GY-521 header (VCC GND SCL SDA ...)",
        "Dupont 1x4 female housing on the first 4 pins", 26,
        [("GND", "black", "GND", "GND"), ("3V3", "red", "3V3", "VCC"), ("SDA", "blue", "SDA", "SDA"),
         ("SCL", "yellow", "SCL", "SCL")],
        [IMU, HOLE_LOW, HOLE_TOP, plug("J13")], "The wire order changes between the ends (SCL and SDA swap places).")
    for name, ref, cad in (("FL", "J15", "front-left"), ("FR", "J16", "front-right"), ("F", "J17", "front")):
        add(f"LAS-{name}", f"laser sensor {cad} (FYP Pro)", ref, f"{ref} JST-XH 5P", "JST-XH 5P housing",
            "VL53L0X header (VIN GND SCL SDA GPIO1 XSHUT: Assumption, read yours)",
            "Dupont 1x6 female housing (GPIO1 position empty)", 26,
            [("GND", "black", "GND", "GND"), ("3V3", "red", "3V3", "VIN"), ("SDA", "blue", "SDA", "SDA"),
             ("SCL", "yellow", "SCL", "SCL"), ("XSHUT", "white", "XSHUT", "XSHUT")],
            [plug(ref), laser(cad)])
    add("PACK", "pack header to a pack (line follower, forklift)", "J18", "J18 box header 2x6", "IDC 2x6 socket",
        "the pack's own board", "per pack (chapter 4 for the line pack)", 28,
        [(p, "ribbon", p, "see the pack") for p in dict.fromkeys(C.PACK)],
        [plug("J18"), (G["hx"], PACK_SIDE_Y, Z_DECK_TOP), (G["hx"] + 3.0, PACK_SIDE_Y, LINE_HEADER[2] + 6.0),
         (LINE_HEADER[0] + 1.0, LINE_HEADER[1], LINE_HEADER[2] + 6.0), tuple(LINE_HEADER)],
        "12-way flat ribbon; the red stripe marks pin 1. It runs over the deck's right side and down the right side "
        "of the front flange, beside the laser bracket and the forklift mast (never under or behind them).")
    return out


# ---------------------------------------------------------------- outputs
def csv_text():
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(["tag", "length_mm", "awg", "signal", "colour", "end_a", "end_a_pin", "end_b", "end_b_pin"])
    for c in cables():
        for sig, col, pa, pb in c["wires"]:
            w.writerow([c["tag"], c["length_mm"], c["awg"], sig, col, c["a_desc"], pa, c["b_desc"], pb])
    return buf.getvalue()


POWER_DIAGRAM = """```
Two identical packs (D-025): the motor pack drives the wheels, the control pack the brain and sensors.

MOTOR PACK
2 x 18650 --> protection --[BAT]--> J1 --> F1 10 A fuse --> J2 --[SW]--> motor switch --[SW]--> J2
 (holder)       board                     (carrier PCB)                 (rear flange, y -40)
                                                                                    |
               R11 0.01 ohm shunt (U3 INA219 reads it, I2C 0x41) <------------------+
                 |
               motor bus VMOT on the carrier
                 |-- J3 --[PWR-L]--> left MDD3A VB+/VB-  --> FL, RL motors (MOT-FL, MOT-RL power wires)
                 |-- J4 --[PWR-R]--> right MDD3A VB+/VB- --> FR, RR motors (MOT-FR, MOT-RR power wires)
                 |-- F2 1.1 A PTC --> pack header VBAT (forklift lift)
                 |-- F3 1.1 A PTC --> J19 (forklift servo module)

CONTROL PACK
2 x 18650 --> protection --[CTRL, +]--> control switch --[CTRL]--> J20 --> F4 1.1 A PTC --> VCTRL
 (holder)       board  --[CTRL, -]-------------------------------> J20    (rear flange, y +40)
                 VCTRL |-- U2 5 V regulator (5.2 V) --> D1 --> 5 V rail: ESP32 5V pin, buzzer, pack header
                       |-- R1/R2 divider --> GPIO 1 (control pack volts)
               ESP32 3.3 V --> encoders, IMU, laser sensors, U3, I2C pull-ups (never 5 V on these)

One ground plane joins both packs' minus leads (the MDD3As join signal and motor ground inside anyway).
```"""


def markdown():
    cs = cables()
    L_ = ["# Wiring manual: robot with the carrier PCB (CP-P10, D-023)", "",
          "Generated by `product/rover/wiring.py` from the schematic (`pcb/carrier.py`), the board layout "
          "(`pcb/layout.py`) and the body CAD; do not edit by hand. **Concept: nobody has wired one yet.** "
          "CP-9 (first build) checks every length and pin order.", "",
          "The cables come **pre-made and labelled** in the kit (owner, CP-P10): every cable carries its tag "
          "(`MOT-FL`, `LAS-F` ...) at both ends and every carrier plug has the same name printed next to it. "
          "Plug, screw down, done. Crimping is an optional lesson (last section).", "",
          "**Rules:** battery switch off and the cells out while you wire. JST-XH plugs only go in one way: never "
          "force them. Screw terminals: push the ferrule in fully, tighten, tug the wire.", "",
          "## 1. Power path", "", POWER_DIAGRAM, "",
          "- The **fuse** protects the wires: it melts before a short can heat them (10 A, above the 8.2 A all "
          "4 motors draw when stalled).",
          "- The **motor switch** carries the full motor current, so it is a 10 A DC part on 18 AWG wire. The "
          "**control switch** carries under 1 A (the same rocker; 18 AWG so one wire reel does both).",
          "- **Why two packs (D-025):** a stalled motor pulls a shared pack down far enough to reset the ESP32 in "
          "the last fifth to third of the pack (`sim/power_split.py`); with its own pack the controllers never see "
          "it. Charge all 4 cells together; the motor pack runs out first (about 5.5-8 h against 9-13 h).",
          "- Motor current goes from the MDD3A screw terminals straight to the motors: it never crosses the PCB. "
          "The MDD3As' supply (VB+/VB-) does, on 6 mm wide copper.",
          "- Encoders and sensors run on 3.3 V from the ESP32 board, because its pins are damaged by 5 V.", "",
          "## 2. Carrier plug map", "",
          "Robot frame: x forward, y left. The carrier sits on the deck's rear half; the round hole over the deck's "
          "cable hole is where every cable from below comes up.", "",
          "| Plug | Type | Pins (1 to n) | Cable | Where on the carrier (x, y mm) |", "|---|---|---|---|---|"]
    by_ref = {c["a_ref"]: c["tag"] for c in cs}
    for ref, (value, _fp, pins, note) in C.PARTS.items():
        if not ref.startswith("J") or ref in ("J7", "J8"):
            continue
        x, y, _, _ = L.PLACE[ref]
        cable = f"`{by_ref[ref]}`" if ref in by_ref else PACK_PLUGS.get(ref, "-")
        L_.append(f"| {ref} | {value} | {', '.join(pins)} | {cable} | {x:.0f}, {y:.0f} |")
    L_ += ["| J7, J8 | 1x22 sockets | ESP32-S3-DevKitC-1 | (plugs in, USB to the robot's left) | -32, 0 |",
           "", "## 3. Cable list", "",
           "| Tag | Cable | Carrier end | Other end | AWG | Length (mm) |", "|---|---|---|---|---:|---:|"]
    for c in cs:
        L_.append(f"| `{c['tag']}` | {c['what']} | {c['a_desc']}: {c['a_plug']} | {c['b_desc']}: {c['b_plug']} | "
                  f"{c['awg']} | {c['length_mm']} |")
    L_ += ["", f"{len(cs)} cables. Lengths: Calculated along the CAD route + {SLACK_MM:.0f} mm slack. Every wire, "
           "with colours and pins at both ends: [`cables.csv`](cables.csv).", "", "### Wire by wire", ""]
    for c in cs:
        L_ += [f"**`{c['tag']}`** {c['what']} ({c['length_mm']} mm, {c['awg']} AWG)" +
               (f". {c['note']}" if c["note"] else ""), "",
               "| Signal | Colour | Carrier end | Other end |", "|---|---|---|---|"]
        for sig, col, pa, pb in c["wires"]:
            L_.append(f"| {sig} | {col} | {pa} | {pb} |")
        L_.append("")
    fk = forklift_cables()
    L_ += ["### Forklift pack cables (D-024 steering)", "",
           "The forklift pack brings these. Its rear motor cables replace `MOT-RL` and `MOT-RR` (the rear motors move "
           "onto the steering bogie); the servo's own lead goes into the servo board's channel 0. The front laser's "
           f"longer `LAS-F` ({fork_laser_lead_mm()} mm) is listed in step 5 below.", "",
           "| Tag | Cable | One end | Other end | AWG | Length (mm) |", "|---|---|---|---|---:|---:|"]
    for c in fk:
        L_.append(f"| `{c['tag']}` | {c['what']} | {c['a_desc']}: {c['a_plug']} | {c['b_desc']}: {c['b_plug']} | "
                  f"{c['awg']} | {c['length_mm']} |")
    L_ += ["", f"Lengths: Calculated along the CAD route + {SLACK_MM:.0f} mm slack, + {SWING_LOOP_MM:.0f} mm for the "
           "bogie's swing where a cable crosses the bearing.", ""]
    for c in fk:
        L_ += [f"**`{c['tag']}`** ({c['length_mm']} mm, {c['awg']} AWG). {c['note']}", "",
               "| Signal | Colour | One end | Other end |", "|---|---|---|---|"]
        for sig, col, pa, pb in c["wires"]:
            L_.append(f"| {sig} | {col} | {pa} | {pb} |")
        L_.append("")
    L_ += ["## 4. Order of wiring (with the assembly steps)", "",
           "1. **Before the deck (end of step 4):** plug `MOT-FL`, `MOT-RL`, `MOT-FR`, `MOT-RR` into the motors, "
           "`IMU` into the IMU (FYP Pro), `BAT` onto the protection board and `SW` onto the switch. Feed every free "
           "end up through the bottom plate's centre and keep them together with a cable tie: they go up through "
           "the deck's cable hole in step 5.",
           "2. **Step 5:** thread the bundle through the deck's cable hole while you lower the deck.",
           "3. **Step 7:** thread it through the carrier's round hole while you lower the carrier.",
           "4. **Step 8, plugs:** `MOT-*` encoder plugs into J9-J12 (the tag says which), `IMU` into J13, `BAT` into "
           "J1, `SW` ferrules into J2, `PWR-L`/`PWR-R` from J3/J4 to the MDD3As' VB+/VB-, `SIG-L`/`SIG-R` from J5/J6 "
           "to the MDD3As' input pins (red tag on M1A), motor power ferrules into the MDD3A terminals (FL: left "
           "M1A/M1B, RL: left M2A/M2B, FR: right M1A/M1B, RR: right M2A/M2B).",
           "5. **FYP Pro:** `LAS-FL`, `LAS-F`, `LAS-FR` from J15, J17, J16 to the laser sensors on the bracket. "
           "With the forklift pack, the front sensor moves onto the fork carriage (the mast blocks it on the "
           f"bracket): use the pack's longer `LAS-F` ({fork_laser_lead_mm()} mm, beside the mast, with a loop for the "
           "lift) and tie it so the forks cannot pinch it.",
           "6. Tie the bundle so nothing touches a wheel or rubs on a sharp edge.", "",
           "## 5. Checks", "",
           "**Before the cells go in (multimeter, switch off):**", "",
           "| # | Measure | Expected | If not |", "|---:|---|---|---|",
           "| 1 | every cable tag against the plug name next to it | all match | swap the plugs |",
           "| 2 | resistance J3 VB+ to VB- | climbs above 1 kΩ within a few seconds (the 470 µF capacitor charging) | "
           "a short: find it before going on |",
           "| 3 | continuity J1 BAT+ (cable end) to J2 IN | under 1 Ω (through the 10 A fuse) | fuse missing or blown |",
           "| 4 | continuity MDD3A GND pin to J1 BAT- | under 1 Ω | `SIG-*` cable not seated |",
           "| 5 | MDD3A 5VO pin to GND (cable plugged) | not 0 Ω | `SIG-*` cable turned round at the MDD3A: "
           "turn it (red tag on M1A) |", "",
           "**Power-up, one check at a time:** chapter 2, section 2.5. It sets the 5 V regulator to 5.2 V before the "
           "ESP32 goes into its sockets.", "",
           "**After power-up:** the self-test (`test`, chapter 3) checks every motor and encoder pair: a swapped "
           "motor or encoder plug shows up as a named fault.", "",
           "## 6. Optional lesson: crimp a JST-XH cable", "",
           "One spare cable kit (wire, 2 housings, pins) is enough to learn it. Tools: a JST-style crimper (the "
           "kind for 2.5 mm pitch pins) and a wire stripper.", "",
           "1. Strip 2 mm. The bare wire must not reach past the pin's wire barrel.",
           "2. Crimp the wire barrel and the insulation barrel in one squeeze. Tug test: the pin must not come off.",
           "3. Push the pin into the housing until it clicks, latch side up. Tug again.",
           "4. Check every wire end to end with the multimeter's beeper before it goes near the robot.", "",
           "Why it matters: a crimp that only grips the insulation works on the bench and fails when the motor "
           "shakes it. That is the most common wiring fault in student robots.", ""]
    return "\n".join(L_)


def main():
    DOC.write_text(markdown(), encoding="utf-8", newline="\n")
    CSV.write_text(csv_text(), encoding="utf-8", newline="\n")
    print(f"wrote {DOC.name}, {CSV.name}: {len(cables())} cables")


if __name__ == "__main__":
    main()
