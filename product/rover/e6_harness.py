"""CP-H1 (D-038): Explorer 6's cables, from the drive board's connectors (pcb/drive.py) to each device.

    python product/rover/e6_harness.py     # writes e6_harness.json and prints a summary

A device outside the tray has one outside cable (device plug to wall plug) and an inside tail (wall socket to the
boards) with the same pin map. Wire colours follow the device's own leads where it has them. Lengths and routes are
CP-H2 / CP-H3. Concept: nobody has wired one yet.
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

STALL_A, NOLOAD_A, STALL_KGCM = 5.5, 0.2, 27.0               # Pololu 37D 70:1 at 12 V
SLOPE_A = round(NOLOAD_A + (STALL_A - NOLOAD_A) * SIZE["drive"]["choice"]["slope_kgcm"] / STALL_KGCM, 2)

RULES = {
    "motor_peak_a": (3.0, "Calculated: the drive board's firmware limit per motor (DRIVE_BOARD.md section 6)"),
    "motor_slope_a": (SLOPE_A, "Calculated: the 20 deg slope torque on Pololu's 12 V table (5.5 A stall, 0.2 A no-load, "
                               "27 kg.cm stall: Supplier-published)"),
    "servo_stall_a": (2.5, "Assumption: MG996R stall current at 6 V; measure at bench stage 3"),
    "knee_stall_a": (1.0, "Assumption: upper bound for one L16 12 V; measure at bench stage 4"),
    "wire_limit_a": ({"26": 1.0, "20": 7.0, "18": 10.0, "14": 25.0},
                     "Design: the most this harness puts through silicone wire of each AWG in short runs; confirm with "
                     "the seller's table"),
    "gx12_listed_a": ([3.0, 5.0], "Supplier-published: marketplace listings read 2026-11-28 give 3 A or 5 A and none a "
                                  "per-contact figure; no maker's datasheet found"),
    "gx12_buy_a": (5.0, "Design: buy only a GX12 whose seller states 5 A or more"),
    "gx12_cutout_mm": (12.0, "Supplier-published: listings give a 12 mm panel hole (CP-H2: check the part's drawing)"),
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

# CP-H2 (D-038 amended): every GX12 wall plug sits in the tray's FRONT END wall (the side walls are covered by the arms,
# cad/rover/gx12_sites.py). Design: three staggered rows; 26 mm across, 13 mm offset, so the 22 mm flanges (Assumption)
# keep 3 mm apart; flanges flat on the wall between the floor bend tangent and the deck (z 169..245); inside, every
# hole clears the boards by >= 5 mm (gx12_sites.py check). Robot frame: y + = left.
GX12_ROWS = {"A": 191.0, "B": 212.5, "C": 234.0}
GX12_SITES = {                                                # tag: (row, y mm)
    "SW-HOME": ("A", 0.0),
    "MOT-FL": ("A", 26.0), "MOT-ML": ("A", 52.0), "MOT-RL": ("A", 78.0),
    "SRV-FL": ("B", 13.0), "SRV-RL": ("B", 39.0), "KNEE-L": ("B", 65.0), "ANG-BOG-L": ("C", 26.0),
    "MOT-FR": ("A", -26.0), "MOT-MR": ("A", -52.0), "MOT-RR": ("A", -78.0),
    "SRV-FR": ("B", -13.0), "SRV-RR": ("B", -39.0), "KNEE-R": ("B", -65.0), "ANG-BOG-R": ("C", -26.0),
}
GX12_SPARE_SITES = [("C", y) for y in (0.0, 52.0, -52.0, 78.0, -78.0)]   # not drilled: room for later plugs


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
            else "R", "wall": "GX12", "device_end": "the motor's 6-way 2.54 mm lead (Assumption: check the part)",
            "colour_source": COLOUR_SRC["motor"], "driver": driver,
            "cores": [core("M+", "20", "red", f"MDD3A{driver}.OUT{ch}A", amps),
                      core("M-", "20", "black", f"MDD3A{driver}.OUT{ch}B", amps),
                      core("ENC GND", "26", "green", f"J{10 + m}.GND"),
                      core("ENC 5V", "26", "blue", f"J{10 + m}.5V", 0.01),
                      core("ENC A", "26", "yellow", f"J{10 + m}.A"),
                      core("ENC B", "26", "white", f"J{10 + m}.B")]}


def servo_cable(s):
    amps = RULES["servo_stall_a"][0]
    j = f"J{23 + s}"
    where = ["rear-left", "front-left", "rear-right", "front-right"][s]
    return {"tag": f"SRV-{SERVOS[s]}", "device": f"{where} steering servo (MG996R)", "side": SERVOS[s][1],
            "wall": "GX12", "device_end": "3-way servo plug", "colour_source": COLOUR_SRC["servo"],
            "cores": [core("GND", "20", "brown", f"{j}.GND", amps), core("6V", "20", "red", f"{j}.V+", amps),
                      core("SIG", "26", "orange", f"{j}.SIG")]}


def knee_cable(side):
    amps = RULES["knee_stall_a"][0]
    return {"tag": f"KNEE-{side}", "device": f"{'left' if side == 'L' else 'right'} knee actuator (Actuonix "
            "L16-50-150-12-P)", "side": side, "wall": "GX12", "device_end": "the actuator's own 5-wire lead",
            "colour_source": COLOUR_SRC["knee"], "driver": 4,
            "cores": [core("M+", "20", "red", "MDD3A4.OUT1A", amps), core("M-", "20", "black", "MDD3A4.OUT1B", amps),
                      core("POT -", "26", "orange", "capped"), core("POT wiper", "26", "purple", "capped"),
                      core("POT +", "26", "yellow", "capped")],
            "note": "Both knees are in parallel on MDD3A 4 M1. This board has no pot input: the 3 pot wires come through "
                    "the wall and are capped and labelled inside, for the board revision (D-029)."}


def angle_cable(tag, mux, what, side, wall):
    j = f"J{19 + mux}"
    return {"tag": tag, "device": f"{what} angle sensor (AS5600 module)", "side": side, "wall": wall,
            "device_end": "4-way plug at the sensor module", "colour_source": COLOUR_SRC["other"],
            "cores": [core("GND", "26", "black", f"{j}.GND"), core("3V3", "26", "red", f"{j}.3V3", 0.01),
                      core("SDA", "26", "green", f"{j}.SDA"), core("SCL", "26", "yellow", f"{j}.SCL")]}


def inside(tag, device, cores, note=""):
    c = {"tag": tag, "device": device, "side": None, "wall": None, "cores": cores, "colour_source": COLOUR_SRC["other"]}
    if note:
        c["note"] = note
    return c


def cables():
    out = [motor_cable(m) for m in range(6)] + [servo_cable(s) for s in range(4)] + [knee_cable("L"), knee_cable("R")]
    out.append(angle_cable("ANG-BOG-L", 1, "left bogie", "L", "GX12"))
    out.append(angle_cable("ANG-BOG-R", 2, "right bogie", "R", "GX12"))
    home = {"tag": "SW-HOME", "device": "knee home switch (closed = knees fully down)", "side": "L", "wall": "GX12",
            "device_end": "2-way plug at the switch", "colour_source": COLOUR_SRC["other"],
            "cores": [core("SW", "26", "white", "J22.SW"), core("GND", "26", "black", "J22.GND")],
            "note": "The CAD has no knee home switch yet: CP-H3 needs its place."}
    out.append(home)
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
        pins = [("M1A", "orange"), ("M1B", "yellow"), ("GND", "black")]
        if k < 4:
            pins += [("M2A", "green"), ("M2B", "blue")]
        out.append(inside(f"SIG-MD{k}", f"motor driver {k} inputs",
                          [core(p, "26", col, f"J{5 + k}.{p}") for p, col in pins],
                          f"to MDD3A {k}'s input pins; the 5VO position stays empty; red tag on the M1A end"))
    out.append(inside("BAT", "motor pack (3S2P) through the 20 A DC switch on the rear wall",
                      [core("BAT+", "14", "red", "J1.BAT+", 20.0), core("BAT-", "14", "black", "J1.BAT-", 20.0)],
                      "XT60 at the board; the switch sits in the + lead after the pack's protection board"))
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
    return out


SPARE = {**{p: "no connection on the board" for p in D.NO_CONNECT if p.startswith("J")},
         "J9.M2A": "tied to ground on the board (MDD3A 4 M2 spare)",
         "J9.M2B": "tied to ground on the board (MDD3A 4 M2 spare)",
         **{f"J16.{n}": "bench only: USB flashing and bench power" for n in ("VBUS", "D-", "D+", "GND")},
         **{f"J17.{n}": "bench only: SWD debug" for n in ("SWCLK", "GND", "SWDIO")}}

GAPS = [
    "Parts list: 3 Cytron MDD3A, the drive board drives 4 (3 for wheels, 1 for the knees): CP-H4 order lines.",
    "Parts list: no 6 V 5 A BEC, 20 A DC motor switch, control switch, XT60 pair or knee home switch line: CP-H4.",
    "CAD: no knee home switch drawn: CP-H3 places it.",
    "D-038 expected about 12 wall connectors; the devices need 15 (8 left, 7 right): CP-H2 must fit them.",
]


def build():
    cs = cables()
    walls = {s: [{"tag": c["tag"], "pins": len(c["cores"]),
                  "site": {"wall": "front end", "row": GX12_SITES[c["tag"]][0],
                           "y_mm": GX12_SITES[c["tag"]][1], "z_mm": GX12_ROWS[GX12_SITES[c["tag"]][0]],
                           "source": "Design (CP-H2)"},
                  "pin_map": [{"pin": i + 1, "signal": w["signal"]} for i, w in enumerate(c["cores"])]}
                 for c in cs if c["wall"] == "GX12" and c["side"] == s] for s in ("L", "R")}
    limits = RULES["wire_limit_a"][0]
    over_wire = [f"{c['tag']} {w['signal']}" for c in cs for w in c["cores"] if w.get("peak_a", 0) > limits[w["awg"]]]
    wall_a = [w.get("peak_a", 0) for c in cs if c["wall"] == "GX12" for w in c["cores"]]
    crossing = [c["tag"] for c in cs if c.get("driver") and MDD3A_WALL[c["driver"]] != c["side"]]
    pts = [(y, GX12_ROWS[r]) for r, y in GX12_SITES.values()] + [(y, GX12_ROWS[r]) for r, y in GX12_SPARE_SITES]
    pitch = min(((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5 for i, a in enumerate(pts) for b in pts[i + 1:])
    used = {w["to"] for c in cs for w in c["cores"] if w["to"].startswith("J")}
    board = {f"{ref}.{pin}" for ref, p in D.PARTS.items() if ref.startswith("J") for pin in p[2]}
    return {
        "_label": "Generated by product/rover/e6_harness.py from pcb/drive.py. Concept: nobody has wired one yet.",
        "rules": {k: {"value": v, "source": s} for k, (v, s) in RULES.items()},
        "cables": cs,
        "walls": walls,
        "front_wall": {"rows_z_mm": GX12_ROWS, "hole_d_mm": 12.5, "flange_d_mm": 22.0,
                       "spare_sites": [{"row": r, "y_mm": y, "z_mm": GX12_ROWS[r]} for r, y in GX12_SPARE_SITES],
                       "source": "Design (CP-H2): hole 12.5 = the listed 12 mm cut-out plus laser clearance (12.0 would be read as a reamed hole); flange Assumption (measure the part)"},
        "drive_board_spares": dict(sorted(SPARE.items())),
        "checks": {
            "unaccounted_board_pins": sorted(board - used - set(SPARE)),
            "unknown_board_pins": sorted(used - board),
            "cores_over_wire_limit": over_wire,
            "wall_peak_a": max(wall_a),
            "wall_peak_within_buy_rule": max(wall_a) <= RULES["gx12_buy_a"][0],
            "wall_motor_slope_within_worst_listing": RULES["motor_slope_a"][0] <= min(RULES["gx12_listed_a"][0]),
            "wall_count": {s: len(v) for s, v in walls.items()},
            "front_wall_min_pitch_mm": round(pitch, 2),
            "front_wall_flanges_3mm_apart": pitch >= 22.0 + 3.0,
            "inside_cables_crossing_to_the_other_wall": crossing,
        },
        "open_items": GAPS,
    }


def main():
    h = build()
    OUT.write_text(json.dumps(h, indent=1) + "\n", encoding="utf-8")
    outside = [c for c in h["cables"] if c["wall"]]
    print(f"wrote {OUT.name}: {len(h['cables'])} cables ({len(outside)} through the walls)")
    print(json.dumps(h["checks"], indent=1))


if __name__ == "__main__":
    main()
