"""Explorer 6 fits and running-gap tolerance stacks (CP-E5a).

    python cad/rover/fits.py
Reads the labelled inputs in cad/rover/out/rover2_checks.json; writes cad/rover/out/rover2_fits.json and
product/rover/E6_FITS.md (an internal design page).

Owner decisions (CP-E5 grilling, 2026-11-19):
  1. The bearings run on ISO 7379 shoulder bolts (kingpins 8 x 12, bogie pivots 8 x 40) and 8 mm ground silver-steel
     stub shafts (h6) in the rocker blocks.
  2. Bearing seats 16H7 (reamed) with a low-strength bearing-retaining compound; the flanges take the side load.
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
    ("h8", 4): (-18, 0), ("h9", 12): (-43, 0), ("H7", 32): (0, 25), ("H7", 25): (0, 21), ("h9", 25): (-52, 0),
}
# ISO 492 normal class (P0) rolling-bearing deviations, micrometres (Supplier-published)
BRG_BORE = (-8, 0)            # 8 mm bore
BRG_OD = (-8, 0)              # 16 mm outside diameter
BRG_WIDTH = (-120, 0)         # 5 mm width
PBRG_BORE = (-10, 0)          # D-039: 6705ZZ, 25 mm bore (P0)
PBRG_OD = (-11, 0)            # 32 mm outside diameter (P0)
TOL = {
    "sheet_4mm": (0.15, "Assumption: 4 mm 5052 sheet thickness +/-0.15 (EN 485-4 class; ask the supplier)"),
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
    F.append(fit("Bearing OD in the arm seat", "16H7 (reamed)", "16 bearing OD (P0)", ISO286[("H7", 16)], BRG_OD,
                 "8 seats x 2 bearings: rear and front arms, bogies; 6 corner heads. With Loctite 641 (owner)."))
    F.append(fit("Pivot bearing OD in the arm hub", "32H7 (bored)", "32 bearing OD (6705ZZ, P0)", ISO286[("H7", 32)],
                 PBRG_OD, "D-039: 4 seats x 2 bearings, the rear and front arm hubs. With Loctite 641: the 6705 has "
                          "no flange, the compound and the inner-ring clamp hold it."))
    F.append(fit("Pivot bearing bore on the hollow shaft", "25 bearing bore (P0)", "25 x 2 6061-T6 tube "
                 "(Assumption: precision drawn, h9)", PBRG_BORE, ISO286[("h9", 25)],
                 "D-039: fixed tube, the outer ring turns; the spacers clamp the inner rings, so the clearance does "
                 "not let them creep. Measure the tube; Loctite 641 on the inner rings if it is loose."))
    F.append(fit("Bearing bore on the shoulder bolt", "8 bearing bore (P0)", "8f9 shoulder (ISO 7379)", BRG_BORE,
                 ISO286[("f9", 8)], "Kingpins and bogie pivots: the nut clamps the inner rings, so the clearance does "
                                    "not let them creep."))
    F.append(fit("Hollow shaft in the rocker block", "25H7 (bored with the bar in place)", "25 tube (h9)",
                 ISO286[("H7", 25)], ISO286[("h9", 25)], "D-039: slide fit, then the slit closes on it with the M3 "
                                                         "pinch bolt."))
    F.append(fit("Kingpin / bogie-pivot thread in its hole", "6H7 (reamed)", "M6 major diameter (6g: 5.794..5.974)",
                 ISO286[("H7", 6)], (-206, -26), "Locates the knuckle on the kingpin and the bogie pivot on the "
                                                  "front arm; clamped by the nut."))
    F.append(fit("Dowel in a match-reamed hole", "3H7", "3m6 (ISO 8734)", ISO286[("H7", 3)], ISO286[("m6", 3)],
                 "Transition: tapped home with a small hammer; comes out with a drift."))
    F.append(fit("Motor boss in the knuckle", "12H8 (reamed)", "12 boss (Assumption: h9)", ISO286[("H8", 12)],
                 ISO286[("h9", 12)], "Wheel toe and camber (CP-E3 J10). Pololu gives no boss tolerance: measure."))
    F.append(fit("Knee and damper pins in the eyes", "4.25 eye (Supplier drawing)", "4h8 pin", (200, 300),
                 ISO286[("h8", 4)], "Clevis pins with e-clips; the play is the eye's own (Supplier-published 4.25)."))
    return F


def stacks(I):
    """Axial stacks: each running gap from its parts, nominal and worst case."""
    b, sb, st = I["bearing"]["value"], I["shoulder_bolt"]["value"], I["inner_stack"]["value"]
    B, fl = b["B"], b["fl_t"]
    w = -BRG_WIDTH[0] / 1000.0
    out = []

    def add(name, parts, nom, worst, what_holds, fix=None):
        out.append({"gap": name, "parts": parts, "nominal_mm": round(nom, 3), "worst_mm": round(worst, 3),
                    "ok": worst >= T["gap_min"], "held_by": what_holds, "fix": fix})

    # 1. block face to the rear-arm bearing's flange (the outer ring turns): set by the inner spacer only
    # D-039: the arm pivot runs on 6705ZZ (no flange) on the 25 mm tube; the spacers touch only the inner rings
    add("Rocker block to the rear arm (6705 outer ring and plate face)", "inner spacer 2.0 on the tube; ring faces flush",
        2.0, 2.0 - T["spacer"] - T["flush"], "the 2.0 inner spacer (ring to ring only)")
    # 2. the knee: rear arm's outer face to the front arm's inner face (both turn, differently)
    add("Rear arm to front arm at the pivot (the 3 mm knee gap)", "inner spacer 3.0 on the tube; two ring faces flush",
        3.0, 3.0 - T["spacer"] - 2 * T["flush"], "the 3.0 inner spacer")
    # 3. knuckle top to the head's lower bearing flange (the knuckle steers)
    add("Knuckle top to the corner head's lower bearing flange", "inner spacer 0.9; ring faces flush",
        st["flange_side"], st["flange_side"] - T["spacer"] - T["flush"], "the 0.9 inner spacer")
    # 4. front arm to the bogie's inner bearing flange, across the band: the sleeve
    add("Front arm to the bogie's inner bearing flange", "sleeve 26.9 (turned)", 26.9, 26.9 - T["spacer"] - T["flush"],
        "the sleeve on the bogie pivot")
    # 5. a bearing pair in its two-plate seat: the inner rings' gap (fit-up, not running)
    nom = 2 * 4.0 - 2 * (B - fl)
    lo = 2 * (4.0 - T["sheet_4mm"]) - 2 * (B - fl)
    hi = 2 * (4.0 + T["sheet_4mm"]) - 2 * (B - fl - w)
    out.append({"gap": "Inner rings of a bearing pair in a 4 + 4 mm seat (fit-up)", "parts": "two 4 mm plates, two "
                "bearings", "nominal_mm": round(nom, 3), "worst_mm": [round(lo, 3), round(hi, 3)],
                "ok": True, "held_by": "a DIN 988 shim picked on assembly", "fix":
                f"Measure the plate pair: shim = pair - {2 * (B - fl):.1f} mm (0.1 .. 0.5). Below {2 * (B - fl):.1f} "
                "mm (thin plates) the upper flange stands off up to 0.1 mm; the retaining compound holds it, and the "
                "running gaps above do not change (they ride on the inner rings)."})
    # 6. the kingpin head: the inner stack must be clamped by the shoulder bolt
    stack = st["flange_side"] + B + st["pair_shim"] + B + st["kingpin_top"]
    out.append({"gap": "Kingpin inner stack under the shoulder-bolt head (clamp)", "parts": "0.9 + 5 + shim + 5 + top "
                "shim vs the 12 mm shoulder", "nominal_mm": round(stack - sb["kingpin_l"], 3),
                "worst_mm": [round(stack - sb["kingpin_l"] - T["shoulder_l"] - 2 * w - T["spacer"], 3),
                             round(stack - sb["kingpin_l"] + T["shoulder_l"] + T["spacer"], 3)],
                "ok": True, "held_by": "the top shim, picked on assembly",
                "fix": "Fit without the top shim, measure how far the shoulder stands below the upper inner ring, "
                       "then shim so the head clamps the rings (the stack 0..0.3 longer than the shoulder)."})
    return out


def main():
    chk = json.loads((HERE / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
    I = chk["inputs"]
    F, S = fits(), stacks(I)
    sg = chk["static_gaps_mm"]
    checks = {
        "bearing_seat_is_slide_fit": F[0]["clear_min_um"] >= 0,
        "running_gaps_worst_case_ok": all(s["ok"] for s in S),
        "kingpin_nut_clears_tyre": sg["kingpin_nut_to_tyre"] >= I["clear_min_mm"]["value"],
        "every_input_labelled": all(v[1].split(":")[0] in ("Assumption", "Supplier-published", "Design")
                                    for v in TOL.values()),
    }
    res = {"tolerances": TOL, "fits": F, "stacks": S, "static_gaps_mm": sg, "checks": checks,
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
         "1. The bearings run on ISO 7379 shoulder bolts (kingpins 8 x 12, bogie pivots 8 x 40, A2 by the magnet) and "
         "8 mm ground silver-steel stub shafts (h6); the arm pivot moved to a 25 x 2 mm hollow shaft on 6705ZZ "
         "bearings (owner, D-039: the cables run through it).",
         "2. Bearing seats 16H7, reamed (the arm pivot 32H7, bored), with a low-strength bearing-retaining compound "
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
