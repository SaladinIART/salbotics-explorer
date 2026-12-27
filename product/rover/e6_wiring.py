"""CP-H4 (D-038): the Explorer 6 harness as files to build and buy from.

    python product/rover/e6_wiring.py   -> e6_cables.csv, E6_WIRING.md, the wiring lines of rover2_bom.csv, and the
                                           cable table of manual_e6/03_wiring.md

Reads e6_harness.json (pins, plugs) and cad/rover/out/e6_routes.json (cut lengths). Concept: nobody has wired one yet.
"""
from __future__ import annotations

import csv
import io
import json
import math
import re
from collections import defaultdict
from pathlib import Path

from e6_estop import PARTS as ESTOP_PARTS

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
H = json.loads((HERE / "e6_harness.json").read_text(encoding="utf-8"))
RT = json.loads((ROOT / "cad" / "rover" / "out" / "e6_routes.json").read_text(encoding="utf-8"))
CSV_OUT, MD_OUT = HERE / "e6_cables.csv", HERE / "E6_WIRING.md"
BOM, MANUAL = HERE / "rover2_bom.csv", HERE / "manual_e6" / "03_wiring.md"

SPARE = 1.15                                                  # Design: wire bought over the cut lengths
# copper area mm2 and outside diameter mm per AWG (copper: the AWG standard; outside: Assumption, usual silicone wire)
WIRE = {"14": (2.08, 3.5), "18": (0.823, 2.3), "20": (0.518, 1.8), "24": (0.205, 1.6), "26": (0.129, 1.5)}
MASS = {"plug_pair_g": (3.0, "Assumption: a Micro-Fit pair with contacts"), "bracket_g": (12.1, "Calculated: 9.5 cm3 of PETG at "
        "1.27 g/cm3, solid"), "sleeve_g_m": (3.0, "Assumption: braided sleeve"), "ends_g": (25.0, "Assumption: JST-XH plugs, XT60, "
        "ferrules, heat-shrink, ties")}
PRICE = {  # item: (RM, evidence, source, url, note)
    "wire14": (9.0, "Assumption", "price not seen"), "wire18": (4.0, "Assumption", "price not seen"),
    "wire20": (3.0, "Assumption", "price not seen"), "wire24": (2.0, "Assumption", "price not seen"),
    "wire26": (1.8, "Assumption", "price not seen")}
DATE = "2026-12-02"


def wire_g_m(awg):
    cu, od = WIRE[awg]
    return cu * 8.96 + (math.pi / 4 * od * od - cu * 1.25) * 1.2   # strands fill 80 %; silicone 1.2 g/cm3 (Assumption)


def pieces():
    """Every wire to cut: one row a core a piece (arm cable, plug tail or board cable)."""
    out = []
    for c in H["cables"]:
        t = c["tag"]
        if c["plug"]:
            cut = RT["cables"][t]["cut_mm"]
            for i, w in enumerate(c["cores"], 1):
                out.append({"cable": t, "piece": "arm cable", "pin": i, "signal": w["signal"], "awg": w["awg"], "colour": w["colour"],
                            "cut_mm": cut, "from": c["device_end"].split(" (")[0], "to": f"inline plug pin {i}"})
            for i, w in enumerate(c["cores"], 1):
                end = w["to"]
                out.append({"cable": t, "piece": "tail", "pin": i, "signal": w["signal"], "awg": w["awg"], "colour": w["colour"],
                            "cut_mm": RT["tails_cut_mm"][t][end.split(".")[0]], "from": f"inline receptacle pin {i}", "to": end})
        else:
            for i, w in enumerate(c["cores"], 1):
                out.append({"cable": t, "piece": "board cable", "pin": i, "signal": w["signal"], "awg": w["awg"],
                            "colour": w["colour"], "cut_mm": RT["board_cables_cut_mm"][t], "from": far_end(c), "to": w["to"]})
    return out


def far_end(c):
    t = c["tag"]
    if t.startswith(("PWR-MD", "SIG-MD")):
        return f"motor driver {t[-1]}"
    return {"BAT": "motor pack, through its switch and K1", "CTRL": "control pack, through its switch", "LINK": "brain J18",
            "BEC-IN": "6 V supply input", "BEC-OUT": "6 V supply output", "ANG-DIFF": "balance-bar sensor",
            "IMU": "IMU (GY-521) header", "LAS-F": "front laser header", "LAS-FL": "front-left laser header",
            "LAS-FR": "front-right laser header", "ESTOP": "e-stop contact block (deck)",
            "FLR-BUS": "floor sensor hub, bus side", "FLR-5V": "lever connectors beside the hub",
            "FLR-FL": "front-left floor sensor", "FLR-FR": "front-right floor sensor", "FLR-RL": "rear-left floor sensor",
            "FLR-RR": "rear-right floor sensor", "RESET": "RESET button (rear wall)", "RELAY-GND": "relay K1 socket, 85"}[t]


def totals(ps):
    by = defaultdict(float)
    for p in ps:
        by[(p["awg"], p["colour"])] += p["cut_mm"] / 1000.0
    return by


def mass(ps):
    wire = sum(p["cut_mm"] / 1000.0 * wire_g_m(p["awg"]) for p in ps)
    arm_m = sum(c["cut_mm"] for c in RT["cables"].values()) / 1000.0
    n = sum(len(v) for v in H["plugs"].values())
    r = {"wires_g": wire, "plugs_g": n * MASS["plug_pair_g"][0], "brackets_g": 2 * MASS["bracket_g"][0],
         "sleeve_g": arm_m * MASS["sleeve_g_m"][0], "ends_g": MASS["ends_g"][0]}
    r = {k: round(v) for k, v in r.items()}
    r["total_g"] = sum(r.values())
    return r


def csv_text(ps):
    f = io.StringIO()
    w = csv.DictWriter(f, fieldnames=list(ps[0]), lineterminator="\n")
    w.writeheader()
    w.writerows(ps)
    return f.getvalue()


def metres(ps):
    by = totals(ps)
    return {a: math.ceil(sum(v for (g, _), v in by.items() if g == a) * SPARE) for a in sorted({g for g, _ in by}, key=int)}


def bom_lines(ps):
    m = metres(ps)
    arm = math.ceil(sum(c["cut_mm"] for c in RT["cables"].values()) / 1000.0 * SPARE)
    n = {k: sum(1 for v in H["plugs"].values() for p in v if p["kind"] == k) for k in H["plug_kinds"]}
    contacts = sum(p["pins"] for v in H["plugs"].values() for p in v)
    L = []

    def add(item, group, qty, rm, src, origin, note, ev="Assumption", url=""):
        L.append([item, group, qty, f"{rm:.2f}", src, origin, DATE, ev, note, url])
    for a, q in m.items():
        cols = ", ".join(sorted({c for (g, c) in totals(ps) if g == a}))
        add(f"Silicone wire {a} AWG, metres ({cols})", "harness", q, PRICE[f"wire{a}"][0], "local or online hobby listing", "Malaysia",
            "CP-H4: cut lengths of e6_cables.csv + 15 %; price a metre not seen")
    add("Inline plugs, Micro-Fit 3.0: pairs of plug and receptacle housings (" + ", ".join(
        f"{q} x {H['plug_kinds'][k]['circuits']}-way" for k, q in n.items()) + ")", "harness", sum(n.values()), 4.00,
        "distributor listing", "Malaysia", "CP-H4: housings as e6_harness.json; price not seen; exact part numbers to confirm")
    add("Micro-Fit 3.0 contacts, pin and socket pairs, 20-24 AWG (10 % spare)", "harness", math.ceil(contacts * 1.1), 0.80,
        "distributor listing", "Malaysia", "CP-H4: Molex 43030 / 43031 class; price not seen")
    add("Braided sleeve 4-8 mm, metres", "harness", arm, 1.50, "local or online hobby listing", "Malaysia", "CP-H4: the arm cables; price not seen")
    add("Heat-shrink assortment", "harness", 1, 15.00, "local or online hobby listing", "Malaysia", "CP-H4; price not seen")
    add("JST-XH 2.54 mm 2P-6P set (housings, contacts)", "harness", 2, 15.24, "Lazada JST-XH set seller (China), as bom.csv", "China (online)",
        "CP-H4: board ends; bom.csv's listed price of 2026-11-13, carried over (Assumption here)")
    add("Cable ties 2.5 and 4 mm, adhesive clips, P-clips", "harness", 1, 20.00, "local hardware shop", "Malaysia", "CP-H4; price not seen")
    add("Plug brackets, printed PETG (2)", "harness", 1, 5.00, "own print", "Malaysia", "CP-P3: about 24 g of PETG")
    add("XT60 pair and 14 AWG pack lead ends", "harness", 1, 8.00, "local or online hobby listing", "Malaysia", "CP-H4; price not seen")
    add("DC switch 20 A (motor pack) and mini rocker switch (control pack)", "harness", 1, 20.00, "local auto or hobby shop", "Malaysia",
        "CP-H4: check the DC rating; price not seen")
    add("6 V 5 A BEC (servo supply)", "harness", 1, 35.00, "local or online hobby listing", "Malaysia", "CP-H4; price not seen")
    add("Laser sensor bracket, printed PETG", "harness", 1, 5.00, "own print", "Malaysia",
        "CP-V2b: about 30 g of PETG solid (Calculated in the CAD); the knee home switch it replaces in this list is gone (D-041)")
    add("Floor sensor, VL53L5CX on a narrow carrier (13 x 18 mm class, own 3.3 V regulator)", "harness", 4, 108.00, "online listings", "Malaysia",
        "CP-N6 (D-048): the dearer end of the RM 79 to 108 seen in search listings on 2026-12-27; width and regulator to confirm")
    add("Floor sensor hub, TCA9548A I2C switch board", "harness", 1, 15.00, "local or online hobby listing", "Malaysia",
        "CP-N6: four sensors share address 0x29; price not seen")
    add("Lever connectors 5-way (2), 8 mm wall grommets (4), PTC fuse 1.85 A hold for the brain board's F4", "harness", 1, 15.00,
        "local or online hobby listing", "Malaysia", "CP-N6: 5 V for the floor sensors; price not seen")
    add("Floor sensor brackets, printed PETG (2)", "harness", 1, 5.00, "own print", "Malaysia",
        "CP-N6: about 16 g of PETG solid (Calculated in the CAD)")
    for name, qty, rm, where, label, note in ESTOP_PARTS:            # CP-V3 (D-042): the e-stop circuit, e6_estop.py
        add(name, "harness", qty, rm, where, "Malaysia", note, label)
    return L


def write_bom(ps):
    t = BOM.read_text(encoding="utf-8")
    rows = list(csv.reader(io.StringIO(t)))
    head, body = rows[0], [r for r in rows[1:] if r[1] != "harness" and not r[0].startswith("Wiring, connectors")]
    at = next(i for i, r in enumerate(body) if r[0].startswith("Fasteners"))
    f = io.StringIO()
    q = csv.writer(f, lineterminator="\n", quoting=csv.QUOTE_MINIMAL)
    out = body[:at] + bom_lines(ps) + body[at:]
    f.write(",".join(head) + "\n")
    for r in out:
        f.write(f'"{r[0]}",' + ",".join(str(x) for x in r[1:4]) + f',"{r[4]}",{r[5]},{r[6]},{r[7]},"' + r[8].replace('"', "'") + f'",{r[9]}\n')
    BOM.write_text(f.getvalue(), encoding="utf-8")


def md(ps):
    m, ms = metres(ps), mass(ps)
    k = H["checks"]
    L = ["# Explorer 6: wiring (internal)", "",
         "Generated by `product/rover/e6_wiring.py` from `e6_harness.json` and `cad/rover/out/e6_routes.json`; do not edit by hand. "
         "Concept: nobody has wired one yet. Every wire is in `e6_cables.csv`.", "",
         f"- Routes: {RT['poses']} poses, worst gap to a moving part {RT['min_gap_mm']} mm (rule 3, Calculated); bogie stops "
         f"{RT['bogie_stops_deg'][0]:.0f} / +{RT['bogie_stops_deg'][1]:.0f} deg.",
         f"- Bundle at the pivot tube {k['bundle_mm']['L']} / {k['bundle_mm']['R']} mm in an 18 mm grommet hole (Calculated from assumed "
         "wire sizes).",
         f"- Harness about {ms['total_g']} g (Calculated on Assumptions: wires {ms['wires_g']}, plugs {ms['plugs_g']}, brackets "
         f"{ms['brackets_g']}, sleeve {ms['sleeve_g']}, ends {ms['ends_g']}).",
         "- Cut length = longest stretched length x 1.10 + one loop per joint (arm cables), or straight runs x 1.10 + 40 mm (inside); "
         "Design.", "", "## Cables", "",
         "| Cable | Goes to | Plug | Cut mm | Tail mm (longest) | Wires |", "|---|---|---|---|---|---|"]
    for c in H["cables"]:
        t = c["tag"]
        w = ", ".join(f"{n} x {a} AWG" for a, n in sorted({a: sum(x["awg"] == a for x in c["cores"]) for a in
                                                           {x["awg"] for x in c["cores"]}}.items()))
        if c["plug"]:
            kd = H["plug_kinds"][c["plug"]]
            L.append(f"| {t} | {c['device']} | {kd['circuits']}-way, {kd['rows']} row{'s' if kd['rows'] > 1 else ''} | "
                     f"{RT['cables'][t]['cut_mm']} | {max(RT['tails_cut_mm'][t].values())} | {w} |")
        else:
            L.append(f"| {t} | {c['device']} | none | {RT['board_cables_cut_mm'][t]} | - | {w} |")
    L += ["", "## Wire to buy (cut lengths + 15 %)", "", "| AWG | Metres | Colours (m cut) |", "|---|---|---|"]
    for a, q in m.items():
        cols = ", ".join(f"{c} {v:.1f}" for (g, c), v in sorted(totals(ps).items()) if g == a)
        L.append(f"| {a} | {q} | {cols} |")
    L += ["", "## Order of wiring", "",
          "1. Board cables first (PWR-MD, SIG-MD, BEC, LINK): the shelf covers the drive board's connectors.",
          "2. Plug tails: crimp the receptacle end, tie each receptacle to its bracket place, run the tail to the board, crimp or screw "
          "the board end. Do not fit a tail you have not buzzed out.",
          "3. Arm cables: solder or plug the device end, sleeve, then pull all of one side through the pivot tube, largest first (motors), "
          "sensors last. Crimp the inline plug after the pull.",
          "4. Tie the cables at the clip points (bolts of the arms) with the loops of the cut-length rule at the pivot, the bogie, the "
          "steering corners and the actuator. Turn every joint to both stops by hand before the last tie.",
          "5. Buzz out (below) before the first power.", "", "## Notes", "",
          "- 26 AWG silicone does not fit the 26-30 AWG contact (1.27 mm); arm cables and tails use 20 and 24 AWG only.",
          "- Pin contacts on the arm cable, sockets on the tail (the live side).",
          "- Crimp: wire barrel on bare copper, insulation barrel on insulation; pull-test one of each size: 57.8 N at 20 AWG, 22.2 N at 24 AWG "
          "(Supplier-published, PS-43650).",
          "- Solder only at the XT60, the switches and the packs; heat-shrink over each joint.",
          "- Check the motor, servo and knee lead colours with a meter: their colours are not confirmed.", "",
          "## Continuity list (robot unpowered, packs out)", "",
          "For each arm cable: every pin end to end (under 1 ohm, Design), every pin to every other pin and to the body (open). Repeat while "
          "a helper turns the arm, knee, bogie and steering to both stops.", "",
          "| Cable | Pin map (plug pin: signal -> board) |", "|---|---|"]
    for c in H["cables"]:
        L.append(f"| {c['tag']} | " + "; ".join(f"{i}: {w['signal']} ({w['awg']}, {w['colour']}) -> {w['to']}" for i, w in enumerate(c["cores"], 1)) + " |")
    L += ["", "## Open", ""] + [f"- {x}" for x in H["open_items"]] + [""]
    return "\n".join(L)


def manual_table():
    rows = ["| Cable | Arm cable cut | Plug |", "|---|---|---|"]
    names = [("MOT-R", "Rear wheel motor"), ("MOT-M", "Middle wheel motor"), ("MOT-F", "Front wheel motor"), ("SRV-R", "Rear steering servo"),
             ("SRV-F", "Front steering servo"), ("KNEE-", "Knee actuator"), ("ANG-BOG-", "Bogie angle sensor")]
    for p, n in names:
        t = p + "L"
        rows.append(f"| {n} | {RT['cables'][t]['cut_mm']} mm | {H['plug_kinds'][p.split('-')[0]]['circuits']}-way |")
    return "\n".join(rows)


def manual_text(old):
    a, b = "<!-- cable table -->\n", "<!-- end of cable table -->"
    return re.sub(re.escape(a) + ".*?" + re.escape(b), a + "\n" + manual_table() + "\n\n" + b, old, flags=re.S)


def main():
    ps = pieces()
    CSV_OUT.write_text(csv_text(ps), encoding="utf-8")
    MD_OUT.write_text(md(ps), encoding="utf-8")
    write_bom(ps)
    if MANUAL.exists():
        MANUAL.write_text(manual_text(MANUAL.read_text(encoding="utf-8")), encoding="utf-8")
    print(len(ps), "pieces", metres(ps), mass(ps))


if __name__ == "__main__":
    main()
