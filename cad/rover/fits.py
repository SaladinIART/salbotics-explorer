"""Explorer 6 fits and running-gap tolerance stacks (CP-E5a).

    python cad/rover/fits.py
Reads the labelled inputs in cad/rover/out/rover2_checks.json; writes cad/rover/out/rover2_fits.json and
product/rover/E6_FITS.md (an internal design page).

Owner decisions (CP-E5 grilling, 2026-11-19):
  1. The bearings run on ISO 7379 shoulder bolts (kingpins 8 x 20; bogie pivots: a turned 12 mm bolt) and 8 mm ground silver-steel
     stub shafts (h6) in the rocker blocks.
  2. Bearing seats 22H7 (reamed; 42H7 and 32H7 bored) with a low-strength bearing-retaining compound.
  3. CP-E5 is split: fits and stacks here (E5a); real bends and the laser files next (E5b).
"""
from __future__ import annotations

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
DOC = ROOT / "product" / "rover" / "E6_FITS.md"

# ISO 286-2 limit deviations, micrometres (Supplier-published: the standard's tables)
ISO286 = {
    ("H7", 16): (0, 18), ("K7", 16): (-12, 6), ("H7", 8): (0, 15), ("H7", 6): (0, 12), ("H7", 3): (0, 10),
    ("H8", 12): (0, 27), ("h6", 8): (-9, 0), ("g6", 8): (-14, -5), ("f9", 8): (-49, -13), ("m6", 3): (2, 8),
    ("h8", 4): (-18, 0), ("h9", 12): (-43, 0), ("H7", 42): (0, 25), ("H7", 22): (0, 21), ("H7", 32): (0, 25), ("H7", 10): (0, 15), ("h6", 10): (-9, 0), ("h6", 12): (-11, 0), ("H7", 25): (0, 21), ("h9", 25): (-52, 0),
}
# ISO 492 normal class (P0) rolling-bearing deviations, micrometres (Supplier-published)
BRG_BORE = (-8, 0)            # 8 mm bore
BRG_OD = (-9, 0)              # 22 mm outside diameter
BRG_WIDTH = (-120, 0)         # 7 mm width
PBRG_WIDTH = (-120, 0)        # 61905, 9 mm width (P0, 18 to 30 mm bore)
PBRG_BORE = (-10, 0)          # D-039: 61905, 25 mm bore (P0)
PBRG_OD = (-11, 0)            # 42 mm outside diameter (P0)
TOL = {
    "sheet_4mm": (0.15, "Assumption: 4 mm 5052 sheet thickness +/-0.15 (EN 485-4 class; ask the supplier)"),
    "sheet_2mm": (0.10, "Assumption: 2 mm 5052 sheet thickness +/-0.10 (EN 485-4 class; ask the supplier)"),
    "sheet_10mm": (0.30, "Assumption: 10 mm plate thickness +/-0.30 (ask the supplier)"),
    "bow": (0.5, "Assumption: the bent tray wall bows or leans outward up to 0.5 at the hub's edge: check with a feeler"),
    "bond_flush": (0.05, "Design: the pivot bearings bonded with the hub's face down on a flat plate: flush within 0.05"),
    "groove": (0.10, "Design: the circlip groove's position on the tube +/-0.10 (turned)"),
    "spacer": (0.05, "Assumption: turned or bought spacer length +/-0.05"),
    "shim": (0.01, "Supplier-published: DIN 988 shim thickness, about +/-0.01 on the thin sizes"),
    "flush": (0.03, "Assumption: a bearing's inner and outer ring faces flush within 0.03"),
    "shoulder_l": (0.25, "Supplier-published: ISO 7379 shoulder length +/-0.25"),
    "pin_eye": (0.05, "Assumption: the actuator / damper eye bore 4.25 +/-0.05 (Supplier drawing gives no tolerance)"),
    "gap_min": (0.2, "Design: a running gap must stay at least 0.2 mm in the worst case"),
}
T = {k: v[0] for k, v in TOL.items()}


def fit(name, hole, shaft, hole_dev, shaft_dev, use):
    """Clearance (+) / interference (-) in micrometres: min and max."""
    cmin = hole_dev[0] - shaft_dev[1]
    cmax = hole_dev[1] - shaft_dev[0]
    kind = "clearance" if cmin >= 0 else "interference" if cmax <= 0 else "transition"
    return {"fit": name, "hole": hole, "shaft": shaft, "clear_min_um": cmin, "clear_max_um": cmax, "kind": kind,
            "use": use}


def fits():
    F = []
    F.append(fit("Bearing OD in the corner head seat", "22H7 (reamed)", "22 bearing OD (608, P0)", ISO286[("H7", 22)], BRG_OD,
                 "6 corner heads x 2 bearings. With Loctite 641 (owner)."))
    F.append(fit("Pivot bearing OD in the arm hub", "42H7 (bored)", "42 bearing OD (61905, P0)", ISO286[("H7", 42)],
                 PBRG_OD, "D-039: 4 seats x 2 bearings, the rear and front arm hubs. With Loctite 641: the 61905 has "
                          "no flange, the compound and the inner-ring clamp hold it."))
    F.append(fit("Pivot bearing bore on the hollow shaft", "25 bearing bore (P0)", "25 x 2 6061-T6 tube "
                 "(Assumption: precision drawn, h9)", PBRG_BORE, ISO286[("h9", 25)],
                 "D-039: fixed tube, the outer ring turns; the spacers clamp the inner rings, so the clearance does "
                 "not let them creep. Measure the tube; Loctite 641 on the inner rings if it is loose."))
    F.append(fit("Bogie bearing OD in the hub rings", "32H7 (bored)", "32 bearing OD (6201, P0)", ISO286[("H7", 32)],
                 PBRG_OD, "CP-P1e: 2 seats x 2 bearings, against the bogie plate. With Loctite 641."))
    F.append(fit("Bogie bearing bore on the turned bolt", "12 bearing bore (P0)", "12h6 seat (turned)", BRG_BORE,
                 ISO286[("h6", 12)], "The bolt is fixed and the outer rings turn: the nut clamps the inner rings."))
    F.append(fit("Bogie bolt's spigot in the front arm", "10H7 (reamed)", "10h6 spigot (turned)", ISO286[("H7", 10)],
                 ISO286[("h6", 10)], "Locates the bogie on the front arm; the flange and the M10 nut hold it."))
    F.append(fit("Bearing bore on the shoulder bolt", "8 bearing bore (P0)", "8f9 shoulder (ISO 7379)", BRG_BORE,
                 ISO286[("f9", 8)], "Kingpins: the nut clamps the inner rings, so the clearance does "
                                    "not let them creep."))
    F.append(fit("Hollow shaft in the rocker block", "25H7 (bored with the bar in place)", "25 tube (h9)",
                 ISO286[("H7", 25)], ISO286[("h9", 25)], "D-039: slide fit, then the slit closes on it with the M3 "
                                                         "pinch bolt."))
    F.append(fit("Kingpin thread in its hole", "6H7 (reamed)", "M6 major diameter (6g: 5.794..5.974)",
                 ISO286[("H7", 6)], (-206, -26), "Locates the knuckle on the kingpin; clamped by the nut."))
    F.append(fit("Dowel in a match-reamed hole", "3H7", "3m6 (ISO 8734)", ISO286[("H7", 3)], ISO286[("m6", 3)],
                 "Transition: tapped home with a small hammer; comes out with a drift."))
    F.append(fit("Motor boss in the knuckle", "12H8 (reamed)", "12 boss (Assumption: h9)", ISO286[("H8", 12)],
                 ISO286[("h9", 12)], "Wheel toe and camber (CP-E3 J10). Pololu gives no boss tolerance: measure."))
    F.append(fit("Knee and damper pins in the eyes", "4.25 eye (Supplier drawing)", "4h8 pin", (200, 300),
                 ISO286[("h8", 4)], "Clevis pins with e-clips; the play is the eye's own (Supplier-published 4.25)."))
    return F


def stacks(I, piv):
    """Axial stacks: each running gap from its parts, nominal and worst case."""
    b, sb, st = I["bearing"]["value"], I["shoulder_bolt"]["value"], I["inner_stack"]["value"]
    B = b["B"]
    w = -BRG_WIDTH[0] / 1000.0
    out = []

    def add(name, parts, nom, worst, what_holds, fix=None):
        out.append({"gap": name, "parts": parts, "nominal_mm": round(nom, 3), "worst_mm": round(worst, 3),
                    "ok": worst >= T["gap_min"], "held_by": what_holds, "fix": fix})

    # 1, 2. the arm pivot (D-039, reopened): the gaps are the CAD's own (layout pivot_stack_y and the solids); the
    # spacers touch only the inner rings. The bearings are bonded flush with each hub's face on the hub-to-hub side, so
    # a hub plate stack thicker than its bearing pair stands out on the other side (the wall, or the circlip).
    pw = -PBRG_WIDTH[0] / 1000.0
    proud = T["sheet_10mm"] + T["sheet_4mm"] + 2 * pw
    add("Tray wall to the rear hub", f"inner spacer {piv['sp_wall']:g} on the tube, through the wall and doubler "
        f"({piv['wall_t']:g}); the hub may stand {proud:.2f} proud of its bearings here", piv["wall_gap"],
        piv["wall_gap"] - T["spacer"] - 2 * T["sheet_2mm"] - T["bow"] - T["flush"] - proud,
        "the first inner spacer, from the block's face")
    add("Rear hub to the front hub", f"inner spacer {piv['sp_hub']:g}; both hubs' rings bonded flush on this side",
        piv["hub_gap"], piv["hub_gap"] - T["spacer"] - 2 * T["flush"] - 2 * T["bond_flush"], "the hub spacer")
    slack = [0.0 - 4 * T["spacer"], 4 * pw + 4 * T["spacer"] + T["groove"]]
    out.append({"gap": "Pivot inner-ring stack under the circlip (play)", "parts": "spacers and four 61905 (each 0 .. "
                f"-{pw:g}) from the block to the circlip groove", "nominal_mm": 0.0,
                "worst_mm": [round(v, 3) for v in slack], "ok": True, "held_by": "a DIN 988 25 x 35 shim under the "
                "circlip, picked on assembly", "fix": "Fit the stack without a shim, measure the play under the "
                f"circlip (up to {slack[1]:.2f} mm) and shim it out: the inner rings must not creep. If the circlip "
                "does not go in, face the 1 mm outer spacer."})
    # 3. knuckle top to the lower 608's outer ring (the knuckle steers); the doubler above it stands 1 mm further off
    add("Knuckle top to the corner head's lower bearing", "inner spacer 2.0; ring faces flush",
        st["bottom"], st["bottom"] - T["spacer"] - T["flush"], "the 2.0 inner spacer")
    # 4. the damper's cap to the bogie plate: the bolt's collar sets the bearings, the plate stands inboard of them
    add("Damper cap to the bogie plate", "the bolt's flange to collar (28, turned); the plate 4 mm inboard of the bearings",
        4.0, 4.0 - T["spacer"] - T["sheet_4mm"] - T["bow"], "the turned bogie bolt")
    # 5. the bogie bearings in their two rings: how far the pair stands out of, or inside, the hub's outer face (fit-up)
    lo, hi = -2 * T["sheet_10mm"], 2 * T["sheet_10mm"] - 2 * w
    out.append({"gap": "Bogie bearing pair in its two 10 mm rings (fit-up)", "parts": "two 10 mm rings, two 10 mm bearings",
                "nominal_mm": 0.0, "worst_mm": [round(lo, 3), round(hi, 3)], "ok": True,
                "held_by": "the plate's shoulder and the retaining compound", "fix": "The sensor cap's base is relieved over "
                "the bearing; the thin nut clamps the inner rings on the collar whatever the rings' thickness."})
    # 6. the kingpin head: the inner stack must be clamped by the shoulder bolt
    stack = st["bottom"] + B + st["pair"] + B + st["kingpin_top"]
    out.append({"gap": "Kingpin inner stack under the shoulder-bolt head (clamp)", "parts": "2 + 7 + 3 + 7 + top "
                "shim vs the 20 mm shoulder", "nominal_mm": round(stack - sb["kingpin_l"], 3),
                "worst_mm": [round(stack - sb["kingpin_l"] - T["shoulder_l"] - 2 * w - T["spacer"], 3),
                             round(stack - sb["kingpin_l"] + T["shoulder_l"] + T["spacer"], 3)],
                "ok": True, "held_by": "the top shim, picked on assembly",
                "fix": "Fit without the top shim, measure how far the shoulder stands below the upper inner ring, "
                       "then shim so the head clamps the rings (the stack 0..0.3 longer than the shoulder)."})
    return out


GRIP = {                       # D-051: what turns the wheel: servo -> disc -> clamp -> bolt head -> bolt -> knuckle
    "servo_stall_nm": (1.08, "Supplier-published: MG996R 11 kg.cm at 6 V stall (Waveshare)"),
    "clamp_screw_nm": (1.0, "Design: M3, class 8.8, in 7 mm of aluminium thread"),
    "kingpin_nut_nm": (6.0, "Design (CP-P1f): thin M6 nut, class 04 or better, with threadlocker"),
    "friction": ((0.10, 0.15), "Assumption: steel on aluminium, dry to slightly oily"),
    "nut_factor": ((0.25, 0.20), "Assumption: tightening torque / (load x diameter), dry to oiled"),
    "margin_min": (1.5, "Design: the weakest grip holds at least 1.5 x the servo's stall"),
}
THIN_NUT_PROOF_N = (7600.0, "Supplier-published: ISO 898-2, class 04 thin nut, 380 MPa on 20.1 mm2")


def grips():
    """(name, low, high N.m): friction of one M3 on the 13 mm head (two sides), and of the M6 nut's clamp on both faces of the
    knuckle (the 2 mm spacer above, the washer below). Low = low friction with a high nut factor."""
    v = {k: x[0] for k, x in GRIP.items()}
    out = []
    for name, tq, d, arm in (("Steering clamp on the bolt's head", v["clamp_screw_nm"], 3.0, 2 * 13.0 / 2),
                             ("Steering bolt in the knuckle (M6 nut)", v["kingpin_nut_nm"], 6.0, (8.1 + 12) / 4 + (6.4 + 12) / 4)):
        out.append((name, *[round(mu * tq / (k * d) * arm, 2) for mu, k in zip(v["friction"], v["nut_factor"])]))
    return out


def main():
    chk = json.loads((HERE / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
    I = chk["inputs"]
    st = {r[0]: r[1:] for r in chk["layout_mm"]["pivot_stack_y"]}
    wall = st[next(k for k in st if k.startswith("tray wall"))]
    sp = sorted((v for k, v in st.items() if "spacer" in k and "circlip" not in k), key=lambda v: v[0])
    rear, front = st["two 61905 bearings, rear hub"], st["two 61905 bearings, front hub"]
    piv = {"sp_wall": sp[0][1] - sp[0][0], "sp_hub": sp[1][1] - sp[1][0], "wall_t": wall[1] - sp[0][0],
           "wall_gap": chk["static_gaps_mm"]["wall_to_rear_hub"],
           "hub_gap": chk["static_gaps_mm"]["rear_hub_to_front_hub"]}
    assert abs(rear[0] - wall[1] - piv["wall_gap"]) < 1e-6 and abs(front[0] - rear[1] - piv["hub_gap"]) < 1e-6
    F, S = fits(), stacks(I, piv)
    sg = chk["static_gaps_mm"]
    G = grips()
    stall, need = GRIP["servo_stall_nm"][0], GRIP["margin_min"][0]
    nut_n = GRIP["kingpin_nut_nm"][0] / (min(GRIP["nut_factor"][0]) * 0.006)
    checks = {
        "steering_grips_hold_the_servo": all(lo >= need * stall for _n, lo, _hi in G),
        "thin_nut_under_its_proof_load": nut_n <= 0.75 * THIN_NUT_PROOF_N[0],
        "bearing_seat_is_slide_fit": F[0]["clear_min_um"] >= 0,
        "running_gaps_worst_case_ok": all(s["ok"] for s in S),
        "kingpin_nut_clears_tyre": sg["kingpin_nut_to_tyre"] >= I["clear_min_mm"]["value"],
        "every_input_labelled": all(v[1].split(":")[0] in ("Assumption", "Supplier-published", "Design")
                                    for v in TOL.values()),
    }
    res = {"tolerances": TOL, "fits": F, "stacks": S, "static_gaps_mm": sg, "grips_nm": G, "checks": checks,
           "all_ok": all(checks.values())}
    (HERE / "out" / "rover2_fits.json").write_text(json.dumps(res, indent=1), encoding="utf-8")

    def tab(rows, head):
        return ("| " + " | ".join(head) + " |\n|" + "---|" * len(head) + "\n"
                + "".join("| " + " | ".join(str(c) for c in r) + " |\n" for r in rows))
    L = ["# Explorer 6: fits and running gaps",
         "",
         "Internal design page, written by `cad/rover/fits.py` (CP-E5a). Do not edit by hand.",
         "",
         "## Owner decisions",
         "",
         "1. The bearings run on ISO 7379 shoulder bolts (kingpins 8 x 20; the bogie pivots on a turned 12 mm bolt in 6201 bearings, D-039) and "
         "8 mm ground silver-steel stub shafts (h6); the arm pivot moved to a 25 x 2 mm hollow shaft on 61905 "
         "bearings (owner, D-039: the cables run through it).",
         "2. Bearing seats 22H7, reamed (the arm pivot 42H7 and the bogie 32H7, bored), with a low-strength bearing-retaining compound "
         "(Loctite 641).",
         "",
         "## Fits (Calculated from ISO 286 and ISO 492)",
         "",
         tab([(f["fit"], f["hole"], f["shaft"], f["clear_min_um"], f["clear_max_um"], f["kind"], f["use"]) for f in F],
             ["Fit", "Hole", "Shaft", "Min clear um", "Max clear um", "Kind", "Where and why"]),
         "## Running gaps and stacks (Calculated, worst case)",
         "",
         tab([(s["gap"], s["parts"], s["nominal_mm"], s["worst_mm"], "OK" if s["ok"] else "FAIL", s["held_by"])
              for s in S], ["Gap", "Made of", "Nominal mm", "Worst mm", "Result", "Held by"]),
         "Set on assembly:",
         "",
         *[f"- {s['gap']}: {s['fix']}" for s in S if s.get("fix")],
         "",
         "## What turns the wheel (D-051, Calculated)",
         "",
         "Servo, bought disc, clamp, the steering bolt's head, the bolt, the knuckle. The last two joints hold by friction only.",
         "",
         tab([(n, lo, hi, f"{lo / stall:.1f} x") for n, lo, hi in G],
             ["Joint", "Holds at least N.m", "At most N.m", "Lowest, against the servo's stall"]),
         *[f"- {k}: {v} ({lab})" for k, (v, lab) in GRIP.items()],
         f"- The nut pulls up to {nut_n:.0f} N; its proof load is {THIN_NUT_PROOF_N[0]:.0f} N ({THIN_NUT_PROOF_N[1]}).",
         "- Not tested on real parts. A paint mark across the nut and the knuckle shows if it has turned.",
         "- **Buy the disc and measure it before the clamp is made.** A disc 1 mm taller (5.5 mm, some listings) puts the clamp "
         "on the bearing's outer ring: then the clamp is made 1 mm shorter at its top.",
         "",
         "## Tolerances used",
         "",
         tab([(k, v, lab) for k, (v, lab) in TOL.items()], ["Item", "Value", "Label"]),
         "## Checks",
         "",
         tab([(k, "OK" if v else "FAIL") for k, v in checks.items()], ["Check", "Result"]),
         ]
    DOC.write_text("\n".join(L), encoding="utf-8")
    print(json.dumps({"checks": checks, "stacks": [(s["gap"], s["worst_mm"]) for s in S]}, indent=1))


if __name__ == "__main__":
    main()
