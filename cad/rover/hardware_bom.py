"""Costs here are ESTIMATED (supplier list prices on the dated row, assumed rates; see NOTICE.md).

Hardware list per joint for the two-deck rover body, CP-R3 of product/rover/PLAN.md (D-022).

    python cad/rover/hardware_bom.py
Reads cad/rover/out/hardware_joints.json (written by build_rover.py: every modelled joint with its stage and
hardware). Adds the joints not modelled yet (ALLOWANCE, Assumption), groups the joints by type, adds spares and
prices, and writes:
    cad/rover/out/hardware_bom.json   totals used by the tests and the parts list
    product/rover/HARDWARE.md         fastener table per joint, standoffs with prices, assembly order for the manual
"""
from __future__ import annotations

import json
import math
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
JOINTS = HERE / "out" / "hardware_joints.json"

STAGES = {1: "Brackets on the bottom plate", 2: "Motors on the brackets", 3: "Wheels",
          4: "Battery, power parts and IMU on the bottom plate", 5: "Columns and top deck",
          6: "MDD3A standoffs on the carrier PCB (on the bench)", 7: "Carrier PCB on the deck",
          8: "Plug-in boards: ESP32, MDD3As, 5 V regulator", 9: "FYP Pro laser sensor bracket on the deck"}

# (regex on joint id, joint type, how it goes together)
TYPES = [
    (r"^foot_", "Bracket foot to bottom plate",
     "Bolt up from under the plate (flat + spring washer under the head), nut on top of the foot (flat + spring "
     "washer). Tighten before the motor goes on: the motor hides these nuts."),
    (r"^motorscrew_", "Motor face to bracket upright",
     "Bolt from the outside of the upright through the slot into the motor's face thread (flat + spring washer "
     "under the head). Slots let the screws float +/-1.4 mm."),
    (r"^imu_", "IMU on 5 mm standoffs (bottom plate)",
     "Standoff stud down through the plate (one grid hole, one slot), nut under the plate (flat + spring "
     "washer); IMU board on top, bolt into the standoff (flat + spring washer)."),
    (r"^column_", "Deck column, 40 mm standoff",
     "Standoff stud down through the plate, nut under the plate (flat + spring washer); deck on top, bolt into "
     "the standoff (flat + spring washer)."),
    (r"^mdd3a_", "MDD3A standoff, 10 mm (on the carrier PCB)",
     "On the bench, before the carrier goes on the robot: standoff stud down through the carrier, nut under "
     "it (flat + spring washer). The MDD3A's bolts (flat + spring washer) go in at stage 8."),
    (r"^carrier_", "Carrier PCB on 6 mm standoffs (on the deck)",
     "Standoff stud down through the deck grid hole, nut under the deck (flat + spring washer); carrier on top, "
     "bolt into the standoff (flat + spring washer). The front-left and rear-left bolts sit under the MDD3As: "
     "fit them before the MDD3As."),
]

# Joints not in the CAD yet: counted so the parts list is complete (Assumption until CP-9)
ALLOWANCES = [
    {"type": "Battery holder to bottom plate (not in CAD)", "stage": 4, "n": 2,
     "items": {"M3 hex bolt x 8 mm": 1, "M3 hex nut": 1, "M3 flat washer": 1, "M3 spring washer": 1},
     "how": "Bolt up from under the plate, nut inside the holder between the cells. Holder hole positions not "
            "seen yet: check at CP-9 (Assumption)."},
    {"type": "Laser sensor bracket to the deck (FYP Pro; in laser CAD, simplified)", "stage": 9, "n": 3,
     "items": {"M3 hex bolt x 10 mm": 1, "M3 hex nut": 1, "M3 flat washer": 2, "M3 spring washer": 2},
     "how": "Bolt down through the bracket and deck grid holes (80, -20 / 0 / 20), nut under the deck."},
    {"type": "Laser sensor to bracket tab (FYP Pro, not in CAD)", "stage": 9, "n": 6,
     "items": {"M3 hex bolt x 10 mm": 1, "M3 hex nut": 1, "M3 flat washer": 1, "M3 spring washer": 1},
     "how": "2 per sensor through the board and the tab slot, nut inside the tab. If the sensor's holes are "
            "2.2 mm, use M2 x 10 instead (Assumption: measure the board)."},
]
NO_HARDWARE = ["Battery protection board: double-sided foam tape on the plate, wires tied to grid holes.",
               "5 V regulator (LM2596 module): soldered on its 4 pin legs into the carrier PCB.",
               "ESP32-S3-DevKitC-1: pushes into the carrier's two 1x22 sockets, USB to the robot's left.",
               "Power switch: snaps into the 19 x 13 mm cut-out in the rear flange.",
               "Wheels: push onto the hex couplers; couplers clamp the motor shaft with their own set screws."]

# Prices (RM, seen 9 Nov 2026 in the owner's Chrome on Shopee)
BOLT_SET = {"item": "800 pcs stainless hex bolt, nut, spring + flat washer set M3-M6", "rm": 38.01, "pieces": 800,
            "seller": "Shopee maomao23.my", "ships_from": "Pulau Pinang", "evidence": "Supplier-published"}
STANDOFF = {"item": "M3 brass male-female hex standoff", "rm_each": 2.44, "rm_low": 0.35, "min_qty": 2,
            "seller": "Shopee (Screw, Bolts & Nuts Skru -VIRAL DIY)", "ships_from": "Malaysia",
            "evidence": "Assumption: listing shows [removed] by length; per-length price not read (captcha), "
                        "so every length is budgeted at the top price"}


def spares(n: int) -> int:
    """Spares: 10 % rounded up, at least 2 of each part (students drop screws)."""
    return max(2, math.ceil(0.10 * n))


def joint_type(joint_id: str):
    for rx, name, how in TYPES:
        if re.search(rx, joint_id):
            return name, how
    raise ValueError(f"no joint type for {joint_id}")


def build(joints=None) -> dict:
    joints = joints if joints is not None else json.loads(JOINTS.read_text(encoding="utf-8"))
    groups = {}
    for j in joints:
        name, how = joint_type(j["joint"])
        key = (name, j["stage"], tuple(sorted(j["items"].items())))
        g = groups.setdefault(key, {"type": name, "stage": j["stage"], "n": 0, "items": dict(j["items"]),
                                    "how": how, "in_cad": True})
        g["n"] += 1
    rows = sorted(groups.values(), key=lambda g: (g["stage"], g["type"]))
    rows += [dict(a, in_cad=False) for a in ALLOWANCES]
    rows.sort(key=lambda g: g["stage"])
    totals, cad_totals = {}, {}
    for r in rows:
        for k, q in r["items"].items():
            totals[k] = totals.get(k, 0) + q * r["n"]
            if r["in_cad"]:
                cad_totals[k] = cad_totals.get(k, 0) + q * r["n"]
    order = {k: {"need": v, "spare": spares(v), "buy": v + spares(v)} for k, v in sorted(totals.items())}
    standoffs = {}
    for k, v in order.items():
        m = re.match(r"M3 brass standoff (\d+) mm", k)
        if m:
            buy = max(v["buy"], STANDOFF["min_qty"])
            buy += buy % STANDOFF["min_qty"]                     # whole multiples of the minimum order
            standoffs[int(m.group(1))] = {"need": v["need"], "buy": buy,
                                          "rm_each": STANDOFF["rm_each"], "rm": round(buy * STANDOFF["rm_each"], 2)}
    pieces_from_set = sum(v["buy"] for k, v in order.items() if "standoff" not in k)
    bolts = {k: v for k, v in order.items() if k.startswith("M3 hex bolt")}
    return {
        "rows": rows, "totals": totals, "cad_totals": cad_totals, "order": order, "standoffs": standoffs,
        "standoff_rm": round(sum(s["rm"] for s in standoffs.values()), 2),
        "bolt_set_rm": BOLT_SET["rm"], "pieces_from_set": pieces_from_set,
        "rm_per_set_piece": round(BOLT_SET["rm"] / BOLT_SET["pieces"], 4),
        "kit_hardware_rm_estimate": round(sum(v["need"] for k, v in order.items() if "standoff" not in k)
                                          * BOLT_SET["rm"] / BOLT_SET["pieces"]
                                          + sum(s["need"] for s in standoffs.values()) * STANDOFF["rm_each"], 2),
        "bolt_lengths_needed": sorted({int(re.search(r"x (\d+) mm", k).group(1)) for k in bolts}),
    }


def items_text(items: dict) -> str:
    short = {"M3 flat washer": "flat washer", "M3 spring washer": "spring washer", "M3 hex nut": "nut"}
    parts = []
    for k in sorted(items, key=lambda k: (0 if "bolt" in k else 1 if "standoff" in k else 2, k)):
        name = short.get(k, k.replace("M3 hex bolt x ", "M3 x ").replace("M3 brass standoff ", "standoff "))
        parts.append(f"{items[k]} {name}")
    return ", ".join(parts)


def write_md(res, path):
    L = ["# Rover base: hardware per joint and assembly order (CP-R3, D-022; carrier PCB and sensors CP-P5)", "",
         "Generated by `cad/rover/hardware_bom.py` from the CAD joints (`cad/rover/out/hardware_joints.json`). "
         "Do not edit by hand: change the CAD or the script and run it again.", "",
         "Everything is M3. One 5.5 mm spanner (or nut driver) fits every bolt head and nut; a second 5.5 mm "
         "spanner holds the nut. A 5 mm spanner fits the brass standoffs.", "",
         "## Fastener table per joint", "",
         "| Stage | Joint | Joints | Hardware per joint | In CAD |", "|---:|---|---:|---|---|"]
    for r in res["rows"]:
        L.append(f"| {r['stage']} | {r['type']} | {r['n']} | {items_text(r['items'])} | "
                 f"{'yes' if r['in_cad'] else 'no (Assumption)'} |")
    L += ["", "## Totals per robot", "",
          "Spares: 10 % rounded up, at least 2 of each.", "",
          "| Part | Needed | Spares | Buy |", "|---|---:|---:|---:|"]
    for k, v in res["order"].items():
        L.append(f"| {k} | {v['need']} | {v['spare']} | {v['buy']} |")
    L += ["", "## Standoffs and prices", "",
          "| Standoff | Needed | Buy | RM each | RM |", "|---|---:|---:|---:|---:|"]
    for ln, s in sorted(res["standoffs"].items()):
        L.append(f"| M3 brass male-female hex, {ln} mm | {s['need']} | {s['buy']} | {s['rm_each']:.2f} | "
                 f"{s['rm']:.2f} |")
    L.append(f"| **Total** | | | | **{res['standoff_rm']:.2f}** |")
    L += ["", f"Seller: {STANDOFF['seller']}, minimum order {STANDOFF['min_qty']} per length. "
          f"{STANDOFF['evidence']}. The cheapest length is RM {STANDOFF['rm_low']:.2f}, so this line may come in "
          "lower.", "",
          f"Bolts, nuts and washers: one {BOLT_SET['item']} at RM {BOLT_SET['rm']:.2f} "
          f"({BOLT_SET['seller']}, {BOLT_SET['ships_from']}, {BOLT_SET['evidence']}). This robot uses "
          f"{res['pieces_from_set']} pieces of it including spares. Bolt lengths needed: "
          f"{', '.join(f'M3 x {b}' for b in res['bolt_lengths_needed'])}. The listing does not say how many M3 "
          "of each length are in the set (Assumption): count them on arrival and top up M3 x 8 at a local "
          "hardware shop if short.", "",
          f"Kit cost estimate (for pricing later, not the prototype budget): set pieces at RM "
          f"{res['rm_per_set_piece']:.3f} each plus standoffs at the top price is about RM "
          f"{res['kit_hardware_rm_estimate']:.2f} of hardware per robot, without spares.", "",
          "## Parts with no hardware", ""]
    L += [f"- {n}" for n in NO_HARDWARE]
    L += ["", "## Assembly order (for the manual, CP-8)", "",
          "The order matters: each stage leaves spanner room for the next (checked in the CAD with 5 mm "
          "clearance around every nut).", ""]
    for st, name in STAGES.items():
        rows = [r for r in res["rows"] if r["stage"] == st]
        L.append(f"{st}. **{name}.**")
        for r in rows:
            L.append(f"   - {r['type']} (x{r['n']}): {r['how']}")
        if st == 3:
            L.append("   - Push each wheel onto its hex coupler; tighten the coupler set screws on the motor "
                     "shaft's flat.")
    L += ["", "Lesson hooks for the manual: why a spring washer (vibration from the motors), why a flat washer "
          "(spreads the load on the 3.2 mm hole), why nuts go on before the motor hides them (assembly order), "
          "and how deep a bolt must go into a standoff (at least 4 mm of the 6 mm thread; the CAD's worst is "
          "4.7 mm).", ""]
    Path(path).write_text("\n".join(L), encoding="utf-8")


def main():
    res = build()
    (HERE / "out" / "hardware_bom.json").write_text(
        json.dumps({k: v for k, v in res.items() if k != "rows"}, indent=1), encoding="utf-8")
    write_md(res, ROOT / "product" / "rover" / "HARDWARE.md")
    print(json.dumps({k: res[k] for k in ("order", "standoffs", "standoff_rm", "pieces_from_set",
                                          "kit_hardware_rm_estimate", "bolt_lengths_needed")}, indent=1))


if __name__ == "__main__":
    main()
