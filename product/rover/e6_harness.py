"""CP-H1 (D-038): Explorer 6's cables, from the drive board's connectors (pcb/drive.py) to each device.

    python product/rover/e6_harness.py     # writes e6_harness.json and prints a summary

A device outside the tray has one outside cable (device plug, along its arm, through the pivot tube, to a keyed inline
plug on the bracket inside the tray, D-039) and an inside tail (receptacle to the boards) with the same pin map. Wire
colours follow the device's own leads where it has them. Lengths and routes are CP-H3. Concept: nobody has wired one yet.
"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE / "pcb"))
import drive as D  # noqa: E402

OUT = HERE / "e6_harness.json"
SIZE = json.loads((ROOT / "sim" / "out" / "rover2_check.json").read_text(encoding="utf-8"))

sys.path.insert(0, str(ROOT / "sim"))
import bench_owner as OW  # noqa: E402

_STALL = OW.measured("stall_current_a")                      # CP-H7
STALL_A, NOLOAD_A, STALL_KGCM = _STALL[0] if _STALL else 5.5, 0.2, 27.0   # Pololu 37D 70:1 at 12 V
SLOPE_A = round(NOLOAD_A + (STALL_A - NOLOAD_A) * SIZE["drive"]["choice"]["slope_kgcm"] / STALL_KGCM, 2)

RULES = {
    "motor_peak_a": (3.0, "Calculated: the drive board's firmware limit per motor (DRIVE_BOARD.md section 6)"),
    "motor_slope_a": (SLOPE_A, "Calculated: the 20 deg slope torque on Pololu's 12 V table (" + (f"{STALL_A} A stall: {_STALL[1]}" if _STALL else
                      "5.5 A stall") + ", 0.2 A no-load, 27 kg.cm stall: Supplier-published)"),
    "servo_stall_a": (2.5, "Assumption: MG996R stall current at 6 V; measure at bench stage 3"),
    "knee_stall_a": (1.0, "Assumption: upper bound for one L16 12 V; measure at bench stage 4"),
    "wire_limit_a": ({"26": 1.0, "24": 2.0, "20": 7.0, "18": 10.0, "14": 25.0},
                     "Design: the most this harness puts through silicone wire of each AWG in short runs; confirm with "
                     "the seller's table"),
    "plug_rated_a": (5.0, "Supplier-published: Molex PS-43650 rev N2 (read 2026-12-01): UL 5 A a contact for the 43640 plug, and "
                          "5 A wire to wire at 20 AWG, 6 circuits, all powered, 30 C rise (reference values; the single-row "
                          "specification, taken for the two-row motor plug too: Assumption)"),
    "plug_rated_24awg_a": (4.0, "Supplier-published: the same table, 24 AWG, 6 circuits"),
    "plug_wire_od_mm": ({"20": 1.85, "24": 1.85, "26": 1.27}, "Supplier-published: PS-43650 section 4.2, largest insulation"),
    "wire_od_mm": ({"20": 1.8, "24": 1.6, "26": 1.5}, "Assumption: usual silicone wire; measure the bought wire. 26 AWG silicone "
                   "is too fat for the 26-30 AWG contact, so the arm cables' signal wires are 24 AWG (D-038 said 26)"),
    "plug_mates": (30, "Supplier-published: PS-43650 section 4.6"),
    "plug_envelope_mm": ("3 x (columns - 1) + 4 wide, 8.5 (one row) or 12 (two rows) off the plate, 42 long",
                         "Assumption: pitch 3.0 (Supplier-published); RS lists 9.85 x 9.65 and 9.85 x 11.56 for the 6-way "
                         "housings (search listing); check Molex's drawings before printing the bracket"),
    "cable_bundle": (1.2, "Assumption: diameter = 1.2 x root-sum-square of what is in it, + 0.5 mm sleeve on a cable"),
    "bore_mm": (18.0, "Design (D-039): the hole in the grommet at each end of the pivot tube"),
}

COLOUR_SRC = {
    "motor": "Assumption: Pololu's 6-wire encoder lead colours (their product page refused the read, 2026-11-28): check "
             "each wire with a meter before power",
    "servo": "Assumption: the usual MG996R lead colours",
    "knee": "Supplier-published: Actuonix L16 datasheet, option P (read through a search summary, 2026-11-28; Actuonix's "
            "own documents disagree): check with a meter before power",
    "other": "Design: this harness's own colours",
}

WHEELS = D.WHEEL                                             # RL, ML, FL, RR, MR, FR = J10..J15
SHORT = ["RL", "ML", "FL", "RR", "MR", "FR"]
SERVOS = ["RL", "FL", "RR", "FR"]                            # J23..J26
MDD3A_WALL = {1: "L", 2: "L", 3: "R", 4: "R"}                # CAD: mdd3a_1, 2 on the +y (left) wall, 3, 4 right

# CP-P3 (D-039): each arm cable runs unbroken through its pivot tube and ends in a keyed inline plug on a printed bracket
# between the battery tray and the side wall; a short tail runs on to the boards. Molex Micro-Fit 3.0, the circuit count and
# rows are the key: no two kinds share a housing. The cable carries the plug (pin contacts), the tail the receptacle (socket
# contacts: no live pin is bare when a plug is out). Crimped after the cable is through the tube.
PLUGS = {                                                     # kind: (circuits, rows, plug housing, receptacle housing)
    "MOT": (6, 2, "43020-0601", "43025-0600"), "SRV": (3, 1, "43640-0301", "43645-0300"),
    "KNEE": (5, 1, "43640-0501", "43645-0500"), "ANG": (4, 1, "43640-0401", "43645-0400"),
}
PLUG_KIND = {"MOT": "wheel motor and encoder", "SRV": "steering servo", "KNEE": "knee actuator", "ANG": "angle sensor"}
PLUG_L = 42.0                                                 # mated pair with the start of its wires
BRACKET = {                                                   # left side, robot frame (mm); the right is its mirror image
    "x_mm": [-98.0, -68.0], "y_mm": [60.0, 64.0], "z_top_mm": 238.0, "foot_y_mm": 86.0, "foot_t_mm": 3.0,
    "foot_x_mm": [-100.0, -66.0], "screws_xy_mm": [[-94.0, 80.5], [-72.0, 80.5]],
    "plug_x_mm": [-97.0, -97.0 + PLUG_L], "rows_z_mm": [177.8, 190.8, 205.4, 223.2],
    "slots_z_mm": [171.4, 184.2, 197.2, 213.6, 232.7], "slot_h_mm": 2.0, "slot_w_mm": 5.0,
    "tie_x_mm": {"in": -91.0, "out": -83.0}, "groove_mm": 1.6,
    "source": "Design (CP-P3): printed PETG, clear of the battery lift path; cable ties (4 mm) hold each receptacle, the plug "
              "half latches off it; ties pass in grooves behind the other face's plugs",
}
SITES = {                                                     # tag without its side letter: (face, row)
    "MOT-R": ("out", 0), "MOT-M": ("out", 1), "MOT-F": ("out", 2),
    "SRV-R": ("in", 0), "SRV-F": ("in", 1), "ANG-BOG-": ("in", 2), "KNEE-": ("in", 3),
}


def plug_size(kind):
    """Envelope of a mated pair: across (along z, the circuits) and off the plate (along y), mm."""
    n, rows, _, _ = PLUGS[kind]
    return 3.0 * (n // rows - 1) + 4.0, 12.0 if rows == 2 else 8.5


def site(tag, side):
    face, row = SITES[tag[:-1]]
    w, h = plug_size(tag.split("-")[0])
    y0, y1 = BRACKET["y_mm"]
    y = [y1, y1 + h] if face == "out" else [y0 - h, y0]
    z = BRACKET["rows_z_mm"][row]
    if side == "R":
        y = [-y[1], -y[0]]
    return {"face": face, "row": row + 1, "x_mm": BRACKET["plug_x_mm"], "y_mm": y,
            "z_mm": [round(z - w / 2, 2), round(z + w / 2, 2)]}


def core(signal, awg, colour, to, amps=None):
    """One wire. 'to': where it ends inside the tray (a drive board pin 'J10.GND', a driver terminal, or 'capped')."""
    c = {"signal": signal, "awg": awg, "colour": colour, "to": to}
    if amps is not None:
        c["peak_a"] = amps
    return c


def motor_cable(m):
    tag = SHORT[m]
    driver, ch = m // 2 + 1, m % 2 + 1
    amps = RULES["motor_peak_a"][0]
    return {"tag": f"MOT-{tag}", "device": f"{WHEELS[m]} gearmotor with encoder (Pololu 37D 70:1)", "side": "L" if m < 3
            else "R", "plug": "MOT", "device_end": "the motor's 6-way 2.54 mm lead (Assumption: check the part)",
            "colour_source": COLOUR_SRC["motor"], "driver": driver,
            "cores": [core("M+", "20", "red", f"MDD3A{driver}.OUT{ch}A", amps),
                      core("M-", "20", "black", f"MDD3A{driver}.OUT{ch}B", amps),
                      core("ENC GND", "24", "green", f"J{10 + m}.GND"),
                      core("ENC 5V", "24", "blue", f"J{10 + m}.5V", 0.01),
                      core("ENC A", "24", "yellow", f"J{10 + m}.A"),
                      core("ENC B", "24", "white", f"J{10 + m}.B")]}


def servo_cable(s):
    amps = RULES["servo_stall_a"][0]
    j = f"J{23 + s}"
    where = ["rear-left", "front-left", "rear-right", "front-right"][s]
    return {"tag": f"SRV-{SERVOS[s]}", "device": f"{where} steering servo (MG996R)", "side": SERVOS[s][1],
            "plug": "SRV", "device_end": "3-way servo plug", "colour_source": COLOUR_SRC["servo"],
            "cores": [core("GND", "20", "brown", f"{j}.GND", amps), core("6V", "20", "red", f"{j}.V+", amps),
                      core("SIG", "24", "orange", f"{j}.SIG")]}


def knee_cable(side):
    amps = RULES["knee_stall_a"][0]
    ch, j = (1, "J29") if side == "L" else (2, "J30")              # D-041: own driver channel, pot on the board
    return {"tag": f"KNEE-{side}", "device": f"{'left' if side == 'L' else 'right'} knee actuator (Actuonix "
            "L16-50-150-12-P)", "side": side, "plug": "KNEE", "device_end": "the actuator's own 5-wire lead",
            "colour_source": COLOUR_SRC["knee"], "driver": 4,
            "cores": [core("M+", "20", "red", f"MDD3A4.OUT{ch}A", amps), core("M-", "20", "black", f"MDD3A4.OUT{ch}B", amps),
                      core("POT -", "24", "orange", f"{j}.GND"), core("POT wiper", "24", "purple", f"{j}.WIPER"),
                      core("POT +", "24", "yellow", f"{j}.3V3", 0.01)],
            "note": f"D-041: each knee has its own MDD3A 4 channel (this one M{ch}) and its pot is read on the drive "
                    f"board's {j}. The pot wires share the actuator's lead with the motor wires: the board's series "
                    "resistors limit the current if they touch."}


def angle_cable(tag, mux, what, side, plug):
    g = "24" if plug else "26"                               # the balance bar's cable has no inline plug
    j = f"J{19 + mux}"
    return {"tag": tag, "device": f"{what} angle sensor (AS5600 module)", "side": side, "plug": plug,
            "device_end": "4-way plug at the sensor module", "colour_source": COLOUR_SRC["other"],
            "cores": [core("GND", g, "black", f"{j}.GND"), core("3V3", g, "red", f"{j}.3V3", 0.01),
                      core("SDA", g, "green", f"{j}.SDA"), core("SCL", g, "yellow", f"{j}.SCL")]}


def inside(tag, device, cores, note=""):
    c = {"tag": tag, "device": device, "side": None, "plug": None, "cores": cores, "colour_source": COLOUR_SRC["other"]}
    if note:
        c["note"] = note
    return c


def cables():
    out = [motor_cable(m) for m in range(6)] + [servo_cable(s) for s in range(4)] + [knee_cable("L"), knee_cable("R")]
    out.append(angle_cable("ANG-BOG-L", 1, "left bogie", "L", "ANG"))
    out.append(angle_cable("ANG-BOG-R", 2, "right bogie", "R", "ANG"))
    d = angle_cable("ANG-DIFF", 0, "balance-bar", None, None)
    d["note"] = "On the deck: runs inside through the deck's cable window; unplugged at the sensor to lift the deck off."
    out.append(d)
    motor_a = RULES["motor_peak_a"][0]
    for k in range(1, 5):
        amps = 2 * (motor_a if k < 4 else RULES["knee_stall_a"][0])
        gauge = "18" if amps > RULES["wire_limit_a"][0]["20"] * 0.8 else "20"
        out.append(inside(f"PWR-MD{k}", f"motor driver {k} supply",
                          [core("VB+", gauge, "red", f"J{1 + k}.VB+", amps),
                           core("VB-", gauge, "black", f"J{1 + k}.VB-", amps)],
                          f"to MDD3A {k} VB+ / VB- screw terminals"))
        pins = [("M1A", "orange"), ("M1B", "yellow"), ("GND", "black"), ("M2A", "green"), ("M2B", "blue")]   # D-041: M2 on all 4
        out.append(inside(f"SIG-MD{k}", f"motor driver {k} inputs",
                          [core(p, "26", col, f"J{5 + k}.{p}") for p, col in pins],
                          f"to MDD3A {k}'s input pins; the 5VO position stays empty; red tag on the M1A end"))
    out.append(inside("BAT", "motor pack (3S2P) through the 20 A DC switch on the rear wall and relay K1",
                      [core("BAT+", "14", "red", "J1.BAT+", 20.0), core("BAT-", "14", "black", "J1.BAT-", 20.0)],
                      "XT60 at the board; the switch, then K1 (in at socket 30, out at 87: 6.3 mm receptacles), sit "
                      "in the + lead after the pack's protection board (D-042)"))
    # CP-V3a (D-042, e6_estop.py): the e-stop's coil circuit. Short jumpers on the relay sockets (not listed): K2's
    # coil + and contact out to K1's 86 (node B); K2's coil - to K1's 85.
    out.append(inside("ESTOP", "e-stop (NC block) on the deck to the relays",
                      [core("FEED", "24", "red", "K1.30", 0.2), core("NODE-A", "24", "orange", "K2.A", 0.2)],
                      "FEED: a piggy-back spade on K1's 30 with F2 (1 A blade fuse) inline beside it; NODE-A to K2's "
                      "contact common; ring or fork terminals at the e-stop's block"))
    out.append(inside("RESET", "RESET button in the rear wall to the hold-in relay K2",
                      [core("A", "24", "orange", "K2.A", 0.2), core("B", "24", "violet", "K2.B", 0.2)],
                      "A beside NODE-A on K2's common; B to K2's coil + (node B); solder at the button"))
    out.append(inside("RELAY-GND", "the relays' coil return to the drive board's GND",
                      [core("GND", "24", "black", "J28.GND", 0.2)],
                      "from K1's 85 (with K2's coil - jumpered to it) to J28's GND screw, in one twin ferrule with BEC-IN's "
                      "GND (every drive board GND pin is in use)"))
    out.append(inside("BEC-IN", "6 V 5 A BEC input",
                      [core("VOUT", "20", "red", "J28.VOUT", 3.0), core("GND", "20", "black", "J28.GND", 3.0)]))
    out.append(inside("BEC-OUT", "6 V 5 A BEC output",
                      [core("6V", "20", "red", "J27.6V", 5.0), core("GND", "20", "black", "J27.GND", 5.0)]))
    out.append(inside("LINK", "link to the brain board's J18 (2 x 6 header)",
                      [core("5V", "26", "red", "J18.5V", 0.2), core("GND", "26", "black", "J18.GND", 0.2),
                       core("brain TX (GPIO 41, brain pin 9)", "26", "green", "J18.B_TX"),
                       core("brain RX (GPIO 42, brain pin 10)", "26", "white", "J18.B_RX")],
                      "brain end: pin 5 (5 V), pin 3 (GND), pin 9, pin 10"))
    ctrl = inside("CTRL", "control pack (2S) through the control switch to the brain board's J20",
                  [core("VIN", "20", "red", "brain.J20.VIN", 0.6), core("GND", "20", "black", "brain.J20.GND", 0.6)],
                  "the switch sits in the + lead; not a drive board cable")
    out.append(ctrl)
    # CP-V2b (D-041): the IMU on the floor and the three lasers on the front-wall bracket, to the brain carrier's plugs
    out.append(inside("IMU", "IMU (GY-521) on the floor to the brain board's J13",
                      [core(s, "26", c, f"brain.J13.{s}", 0.01 if s == "3V3" else None) for s, c in I2C_CORES],
                      "Dupont 4-way at the IMU's header (VCC GND SCL SDA: read the board), JST-XH 4P at J13"))
    for tag, j, what in (("LAS-FL", "J15", "front-left"), ("LAS-FR", "J16", "front-right"), ("LAS-F", "J17", "front")):
        out.append(inside(tag, f"{what} laser (VL53L0X) on the front-wall bracket to the brain board's {j}",
                          [core(s, "26", c, f"brain.{j}.{s}", 0.02 if s == "3V3" else None)
                           for s, c in I2C_CORES + [("XSHUT", "white")]],
                          "Dupont 6-way at the sensor's header (VIN GND SCL SDA GPIO1 XSHUT: Assumption, read yours; "
                          "GPIO1 empty), JST-XH 5P at the brain board"))
    # CP-N6 (D-048): the four floor sensors (VL53L5CX) to their hub (TCA9548A) on the floor, the hub to the brain board
    for n, ch, what in (("FL", 0, "front-left"), ("FR", 1, "front-right"), ("RL", 2, "rear-left"), ("RR", 3, "rear-right")):
        out.append(inside(f"FLR-{n}", f"{what} floor sensor (VL53L5CX), through the end wall, to the hub's channel {ch}",
                          [core("GND", "26", "black", f"hub.CH{ch}.GND", 0.15), core("5V", "26", "red", f"hub.CH{ch}.5V", 0.15),
                           core("SDA", "26", "green", f"hub.CH{ch}.SDA"), core("SCL", "26", "yellow", f"hub.CH{ch}.SCL")],
                          "to the carrier's VIN GND SDA SCL (its own 3.3 V regulator: Assumption, read yours). 5 V and GND of "
                          "all four meet in two 5-way lever connectors beside the hub"))
    out.append(inside("FLR-BUS", "floor sensor hub (TCA9548A, address 0x71) to the brain board's J14",
                      [core(s, "26", c, f"brain.J14.{s}", 0.01 if s == "3V3" else None) for s, c in I2C_CORES],
                      "JST-XH 4P at J14; A0 bridged to 3V3 on the hub"))
    out.append(inside("FLR-5V", "5 V for the four floor sensors, from the brain board's J18 to the lever connectors",
                      [core("5V", "24", "red", "brain.J18.5V", 0.6), core("GND", "24", "black", "brain.J18.GND", 0.6)],
                      "brain end: pin 5 (5 V), in one crimp with LINK's, and pin 4 (GND). Not from 3V3: four sensors take 0.6 A "
                      "at most, too much for the ESP32 board's regulator. F4 on the brain board must be 1.85 A (E6_GRID_SENSOR.md)"))
    return out


I2C_CORES = [("GND", "black"), ("3V3", "red"), ("SDA", "green"), ("SCL", "yellow")]


SPARE = {**{p: "no connection on the board" for p in D.NO_CONNECT if p.startswith("J")},
         **{f"J16.{n}": "bench only: USB flashing and bench power" for n in ("VBUS", "D-", "D+", "GND")},
         **{f"J17.{n}": "bench only: SWD debug" for n in ("SWCLK", "GND", "SWDIO")}}

GAPS = [
    "Harness prices in the parts list are all Assumptions: no listing opened.",
    "Bend radii, cable against cable and the tails' exact paths are not checked (CP-H3 routes are straight between clips).",
    "Same-kind plugs (motors, servos) still fit each other: tags, and the wheel self-test finds a swap. Try every wrong pair of "
    "kinds by hand on the bought parts (keying by circuit count is Design until then).",
    "Contacts crimped with the SN-28B pin crimper: Assumption; pull-test one of each size (PS-43650: 57.8 N at 20 AWG, 22.2 N at "
    "24 AWG) or buy Molex pre-crimped leads.",
    "The harness mass (E6_WIRING.md's total) rests on assumed wire, plug and sleeve masses: weigh the made harness.",
]


def cable_od(c):
    od = RULES["wire_od_mm"][0]
    return RULES["cable_bundle"][0] * sum(od[w["awg"]] ** 2 for w in c["cores"]) ** 0.5 + 0.5


def build():
    cs = cables()
    outside = [c for c in cs if c["plug"]]
    plugs = {s: [{"tag": c["tag"], "kind": c["plug"], "pins": len(c["cores"]), "rows": PLUGS[c["plug"]][1],
                  "plug": PLUGS[c["plug"]][2], "receptacle": PLUGS[c["plug"]][3], "site": site(c["tag"], s),
                  "pin_map": [{"pin": i + 1, "signal": w["signal"]} for i, w in enumerate(c["cores"])]}
                 for c in outside if c["side"] == s] for s in ("L", "R")}
    limits = RULES["wire_limit_a"][0]
    over_wire = [f"{c['tag']} {w['signal']}" for c in cs for w in c["cores"] if w.get("peak_a", 0) > limits[w["awg"]]]
    od, od_max = RULES["wire_od_mm"][0], RULES["plug_wire_od_mm"][0]
    rated = {"20": RULES["plug_rated_a"][0], "24": RULES["plug_rated_24awg_a"][0]}
    bundle = {s: round(RULES["cable_bundle"][0] * sum(cable_od(c) ** 2 for c in outside if c["side"] == s) ** 0.5, 1)
              for s in ("L", "R")}
    crossing = [c["tag"] for c in cs if c.get("driver") and MDD3A_WALL[c["driver"]] != c["side"]]
    used = {w["to"] for c in cs for w in c["cores"] if w["to"].startswith("J")}
    board = {f"{ref}.{pin}" for ref, p in D.PARTS.items() if ref.startswith("J") for pin in p[2]}
    return {
        "_label": "Generated by product/rover/e6_harness.py from pcb/drive.py. Concept: nobody has wired one yet.",
        "rules": {k: {"value": v, "source": s} for k, (v, s) in RULES.items()},
        "cables": cs,
        "plug_kinds": {k: {"for": PLUG_KIND[k], "circuits": v[0], "rows": v[1], "plug": v[2], "receptacle": v[3],
                           "source": "Supplier-published: Molex series numbers (PS-43650, distributor listings); Assumption: the "
                                     "exact part numbers, confirm when ordering"} for k, v in PLUGS.items()},
        "plugs": plugs,
        "bracket": BRACKET,
        "drive_board_spares": dict(sorted(SPARE.items())),
        "checks": {
            "unaccounted_board_pins": sorted(board - used - set(SPARE)),
            "unknown_board_pins": sorted(used - board),
            "cores_over_wire_limit": over_wire,
            "plug_peak_a": max(w.get("peak_a", 0) for c in outside for w in c["cores"]),
            "plug_peak_within_rating": all(w.get("peak_a", 0) <= rated[w["awg"]] for c in outside for w in c["cores"]),
            "plug_wires_fit_contacts": all(od[w["awg"]] <= od_max[w["awg"]] for c in outside for w in c["cores"]),
            "plug_kinds_differ": len({v[:2] for v in PLUGS.values()}) == len(PLUGS),
            "plug_count": {s: len(v) for s, v in plugs.items()},
            "cable_od_mm": {k: round(max(cable_od(c) for c in outside if c["plug"] == k), 1) for k in PLUGS},
            "bundle_mm": bundle,
            "bundle_passes_bore": max(bundle.values()) <= RULES["bore_mm"][0],
            "inside_cables_crossing_to_the_other_wall": crossing,
        },
        "open_items": GAPS,
    }


def main():
    h = build()
    OUT.write_text(json.dumps(h, indent=1) + "\n", encoding="utf-8")
    outside = [c for c in h["cables"] if c["plug"]]
    print(f"wrote {OUT.name}: {len(h['cables'])} cables ({len(outside)} through the pivot tubes)")
    print(json.dumps(h["checks"], indent=1))


if __name__ == "__main__":
    main()
