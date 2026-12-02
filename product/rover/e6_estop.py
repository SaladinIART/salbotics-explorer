"""Explorer 6 hardware e-stop circuit and its rating checks (CP-V3, D-042). Writes `e6_estop.json`.

The e-stop cuts the motor pack; the brain and the drive board's logic stay on (control pack, D-025). PLC view: a
control relay with a hold-in (seal-in) contact, like a motor starter, switching a power contactor.

    pack + -- main switch (20 A DC) -- K1 contact 30-87 -- XT60 -- drive board J1 (F1 20 A fuse, motor bus)
    pack + -- main switch -- F2 1 A -- E-stop NC -- node A
    node A -- RESET (NO, momentary) -- node B          node A -- K2 NO contact -- node B   (hold-in)
    node B -- K2 coil -- GND        node B -- K1 coil (86-85) -- GND        a 1N4007 across each coil

Pressing the e-stop opens node A: both coils drop, K1 cuts the motor bus. Twisting the e-stop out closes node A again,
but K2's own contact is open and RESET is not pressed, so nothing comes back: restart needs a deliberate RESET. The
hold-in is K2's contact, fed from the supply side through the e-stop; a hold-in on K1's load side (87) would be held
live by the drive board's bulk capacitors and could re-close K1 if the e-stop were twisted out quickly. A broken coil
wire, a blown F2 or a flat pack also drops K1 (fail-safe). K1 welding shut is not seen by anything: the daily e-stop
check in E6_SAFETY.md finds it.

The brain senses "motor power off" from the drive board's INA219 (pack_mv in the Status frame): no new pin (D-042).
"""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / "e6_estop.json"
BOARD = json.loads((HERE / "drive_board.json").read_text(encoding="utf-8"))

# Every number labelled. Part values are typical of the class; confirm each on the bought part's datasheet.
PACK_V = (9.0, 12.6, "Design (drive_board.json: 3S2P Li-ion, 9.0-12.6 V)")
PACK_LOW_V = (9.6, "Design (drive_core.h kPackLowV: 3.2 V a cell; the brain stops under it)")
FUSE_A = (20.0, "Design (drive board F1, the 3S2P pack's 20 A limit)")
WORST_MOTOR_A = (18.0, "Calculated (all six wheels held at the 3 A firmware limit, DRIVE_BOARD.md)")
K1 = {"part": "12 V automotive relay, ISO mini 5-pin, 40 A make contact (30-87), with a socket",
      "contact_a": (40.0, "Assumption: typical rating at 14 V DC resistive; confirm"),
      "coil_ohm": (85.0, "Assumption: typical 80-90 ohm"),
      "must_operate_v": (8.0, "Assumption: typical 'must operate' at 20 C; confirm"),
      "release_ms": (20.0, "Assumption: typical under 10 ms bare, about twice that with a diode across the coil")}
K2 = {"part": "12 V cube relay, 1 changeover contact, about 10 A (control relay for the hold-in), with a socket",
      "contact_a": (10.0, "Assumption: typical; it carries only the coil currents"),
      "coil_ohm": (400.0, "Assumption: typical 0.36 W 12 V cube relay"),
      "must_operate_v": (9.0, "Assumption: typical 75 % of 12 V; confirm")}
ESTOP = {"part": "22 mm latching mushroom e-stop, 30 mm head, twist to release, 1 NC contact block (red head, yellow ring)",
         "contact_a_dc": (1.0, "Assumption: a 22 mm contact block at 24 V DC, inductive (DC-13 class); confirm"),
         "release": "twist to release (latching)"}
RESET = {"part": "12 mm momentary push button, 1 NO, flush (green or black)",
         "contact_a_dc": (0.5, "Assumption: small panel button at 12 V DC; confirm")}
F2_A = (1.0, "Design: inline blade fuse in the coil feed; protects the 24 AWG control wires")
DIODES = "1N4007 across each coil (cathode to +): limits the coil's switch-off spike at the e-stop contact"
HUMAN_RELEASE_S = (0.5, "Assumption: the quickest twist-out of a pressed e-stop")
SENSE_MV = (5000, "Design (D-042): pack_mv under this = motor power off (e-stop, main switch, fuse or flat pack)")

PARTS = [  # name, quantity, price RM each, where, label, note (for the parts list)
    ("E-stop: 22 mm latching mushroom, 30 mm head, with 1 NC block", 1, 15.00, "local electrical or online listing", "Assumption",
     "CP-V3 (D-042): fixed deck, rear; price not seen"),
    ("RESET push button 12 mm, momentary NO, flush", 1, 3.00, "local electrical or online listing", "Assumption",
     "CP-V3 (D-042): rear wall beside the motor switch; price not seen"),
    ("Relay 12 V 40 A automotive (ISO mini) with socket", 1, 8.00, "local auto shop", "Assumption",
     "CP-V3 (D-042): K1, in the motor pack + lead; price not seen"),
    ("Relay 12 V cube, 1 changeover, with socket", 1, 5.00, "local electronics shop or online", "Assumption",
     "CP-V3 (D-042): K2, the hold-in; price not seen"),
    ("Inline blade fuse holder with 1 A fuse, 1N4007 diodes (2)", 1, 4.00, "local auto or electronics shop", "Assumption",
     "CP-V3 (D-042): coil feed fuse and coil diodes; price not seen"),
]


def checks():
    vmax = PACK_V[1]
    i_k1 = vmax / K1["coil_ohm"][0]
    i_k2 = vmax / K2["coil_ohm"][0]
    i_coils = i_k1 + i_k2
    rows = [
        ("K1 contact against the main fuse", K1["contact_a"][0], ">=", FUSE_A[0], "A",
         "the fuse opens before the contact is overloaded"),
        ("K1 contact against all six wheels at their limit", K1["contact_a"][0], ">=", WORST_MOTOR_A[0], "A",
         "worst steady current through the contact"),
        ("E-stop contact against both coils", ESTOP["contact_a_dc"][0], ">=", round(i_coils, 3), "A",
         "the e-stop breaks only the coil current, not the motor current"),
        ("RESET contact against both coils", RESET["contact_a_dc"][0], ">=", round(i_coils, 3), "A",
         "RESET carries the coils only while held"),
        ("K2 contact against both coils", K2["contact_a"][0], ">=", round(i_coils, 3), "A", "the hold-in contact"),
        ("F2 against both coils", F2_A[0], ">=", round(i_coils * 2, 3), "A", "fuse at least twice the coil current"),
        ("K1 picks up at the pack-low cut-off", PACK_LOW_V[0], ">=", K1["must_operate_v"][0], "V",
         "RESET works while the pack is usable; below it power stays off (the safe side)"),
        ("K2 picks up at the pack-low cut-off", PACK_LOW_V[0], ">=", K2["must_operate_v"][0], "V",
         "the hold-in latches while the pack is usable; once latched it holds far lower (release about 1-2 V)"),
    ]
    out = []
    for what, have, op, need, unit, why in rows:
        out.append({"check": what, "have": have, "need": need, "unit": unit, "ok": have >= need, "why": why})
    return {"coil_current_a": {"K1": round(i_k1, 3), "K2": round(i_k2, 3), "both": round(i_coils, 3),
                               "label": "Calculated (pack at 12.6 V over the Assumption coil resistances)"},
            "rows": out, "all_ok": all(r["ok"] for r in out)}


def build():
    assert BOARD["power"]["motor_pack"]["what"].startswith("3S2P"), "the pack this circuit is rated for"
    return {"_comment": "Generated by product/rover/e6_estop.py (CP-V3, D-042); do not edit by hand.",
            "circuit": __doc__.split("\n\n")[1].strip(), "K1": K1, "K2": K2, "estop": ESTOP, "reset": RESET,
            "f2_a": F2_A, "diodes": DIODES, "pack_v": PACK_V, "fuse_a": FUSE_A, "worst_motor_a": WORST_MOTOR_A,
            "sense_mv": SENSE_MV, "pack_low_v": PACK_LOW_V, "human_release_s": HUMAN_RELEASE_S,
            "places": {"estop": "fixed deck, rear (not the battery hatch)", "reset": "rear wall, beside the motor switch",
                       "relays": "inside the tray, near the motor switch", "cad": "drawn (CP-V3a): e-stop x -118 y -75, RESET y -83 z 225"},
            "parts": [dict(zip(("name", "qty", "rm_each", "where", "label", "note"), p)) for p in PARTS],
            "checks": checks()}


def main():
    d = build()
    OUT.write_text(json.dumps(d, indent=1, ensure_ascii=False) + "\n", encoding="utf-8", newline="\n")
    c = d["checks"]
    print("e-stop checks", "pass" if c["all_ok"] else "FAIL", c["coil_current_a"])
    for r in c["rows"]:
        print(f"  {'ok ' if r['ok'] else 'BAD'} {r['check']}: {r['have']} >= {r['need']} {r['unit']}")


if __name__ == "__main__":
    main()
