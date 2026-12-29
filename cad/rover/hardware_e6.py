"""Explorer 6 hardware list (CP-E4): every drawn bolt, nut, washer, dowel and e-clip, counted from the CAD, plus the
small parts that are not drawn, with spares and prices.

    python cad/rover/hardware_e6.py
Reads cad/rover/out/rover2_checks.json ("fasteners"); writes cad/rover/out/rover2_hardware.json and
product/rover/E6_HARDWARE.md (an internal design page). Prices are Assumptions (local hardware-shop retail per piece,
not seen yet); A2 stainless where a part sits within 30 mm of an angle-sensor magnet (steel would pull the field).
"""
from __future__ import annotations

import json
import math
import re
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
DOC = ROOT / "product" / "rover" / "E6_HARDWARE.md"

PRICE_RM = [  # (regex on the item, RM each): Assumption, local retail, zinc-plated 8.8 / A2 +50 %
    (r"ISO 7379", 8.00), (r"Turned bogie bolt", 80.00), (r"ISO 403[25] M10", 0.80), (r"DIN 471", 0.80), (r"Pivot spacer", 5.00), (r"grommet", 0.50), (r"ISO 4032 M6", 0.20), (r"ISO 4035 M6", 0.20), (r"spacers? 8\.1|sleeve", 1.50), (r"DIN 988", 15.00),
    (r"Loctite", 40.00), (r"M3 x", 0.20), (r"M4 x", 0.30), (r"M8 x", 1.50), (r"ISO 4032 M3|ISO 10511 M3", 0.10),
    (r"ISO 4032 M4|ISO 10511 M4", 0.15), (r"ISO 4032 M8|ISO 10511 M8", 0.50), (r"ISO 7089", 0.05),
    (r"ISO 8734", 0.60), (r"ISO 6799", 0.20), (r"rivnut", 0.40), (r"standoff", 0.50), (r"spacer", 0.20),
    (r"set screw|M2", 0.20), (r"thumb", 1.50), (r"heat-set insert", 0.30), (r"foam tape", 0.50), (r"Anti-seize", 15.00)]
PRICE_SOURCE = "Assumption: local hardware-shop retail per piece (not seen yet); A2 stainless +50 % (the titanium bogie bolt: RM 80 + 50 % = RM 120 each, D-043)"
SPARES = 0.10                     # Design: 10 % spares, at least 2 of each

NOT_DRAWN = [  # (item, qty per robot, where) -- Design / Assumption, listed so the kit is complete
    ("M3 rivnut, aluminium, flat head, grip to 2.5 mm (tray lips, 2 mm 5052; Assumption: pick the grip from the maker's table)", 12, "J20 deck screws"),
    ("M4 rivnut, aluminium, flat head, grip 0.5 to 2.5 mm (1.5 mm 5052 deck, hatch thumb screws; Assumption: pick the grip from the maker's table)", 2, "J21"),
    ("DIN 464 M4 x 10 knurled thumb screw", 2, "J21 (drawn as a button head)"),
    ("M3 set screw (hub, D-shaft)", 6, "J11, supplied with the hub (Assumption)"),
    ("M3 x 8 wheel retaining screw", 6, "J12, into the hub's end (Assumption)"),
    ("M2 x 6 screw (AS5600 board in its cap), A2", 4, "J18 / J19"),
    ("3 mm spacer M3 (middle-corner lock)", 4, "J09"),
    ("M3 F-F standoff 8 mm (drive board)", 4, "J24 (drawn)"),
    ("M3 F-F standoff 35 mm (shelf)", 4, "J25 (drawn)"),
    ("M3 F-F standoff 10 mm (brain carrier)", 4, "J25 (drawn)"),
    ("M3 F-F standoff 6 mm (motor drivers)", 16, "J26 (drawn)"),
    ("M3 F-F standoff 20 mm (servo plates)", 16, "J13 (drawn; 4 on each of 4 corners)"),
    ("Tray handle: clipped over the tray walls, no screws (Design)", 0, "J23"),
    ("Inner-ring spacers 8.1 x 12 x 2.0 and 4.0 (drawn; kingpins, 2 each; D-043: the 1.0 head shim now 0, DIN 988 on assembly)", 12, "CP-P1f stacks"),
    ("Inner-ring spacer 12.1 x 16 x 1.0 between the bogie 6201s (D-043)", 2, "J05"),
    ("Pivot spacer 25.1 x 28 x 6.0 (drawn; block to rear hub)", 2, "D-039, CP-P1b"),
    ("Pivot spacer 25.1 x 28 x 1.0 (drawn; hub to hub, circlip, between the front bearings)", 6, "D-039, CP-P1f"),
    ("DIN 988 25 x 35 shim set 0.1 / 0.2 / 0.3 / 0.5 (pivot circlip)", 1, "D-039, set on assembly"),
    ("Damper spacer, 4.5 mm, on the 4 mm rod inside the damper", 2, "CP-H3: bogie stop, front down"),
    ("Rubber grommet, 18 mm hole, for a 21 mm bore", 4, "D-039, pivot tube ends"),
    ("DIN 988 8 x 14 shim set 0.1 / 0.2 / 0.3 / 0.5 / 1.0 (kingpin heads)", 1, "CP-E5, set on assembly"),
    ("Loctite 641 bearing retainer, 10 ml", 1, "bearing seats (owner, CP-E5)"),
    ("Loctite 243 threadlocker, 10 ml", 1, "tapped aluminium, bogie pivot nuts"),
    ("M3 F-F standoff 5 mm, nylon (IMU)", 2, "J30 (drawn)"),
    ("M3 x 6 screw, nylon (IMU: 2 under the floor, 2 on the board)", 4, "J30"),
    ("M3 x 8 button head screw (laser bracket, through the front wall), A2", 2, "J31"),
    ("M3 heat-set insert, 5.7 long (laser bracket)", 2, "J31"),
    ("M2 x 6 self-tapping screw for plastics (laser boards on their seats)", 6, "J31"),
    ("M3 x 10 pan head screw and nut (relay sockets, through the floor), A2", 2, "J34"),
    ("Double-sided foam tape pad 20 x 20 (relay sockets against turning)", 2, "J34"),
    ("Anti-seize compound, 10 g (titanium bogie bolt's M10 thread, D-043)", 1, "J05"),
]


def price(item):
    for rx, p in PRICE_RM:
        if re.search(rx, item):
            return p
    raise KeyError(item)


def main():
    chk = json.loads((HERE / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
    rows = chk["fasteners"]["rows"]
    count, a2 = Counter(), Counter()
    for r in rows:
        k = 2 if r["side"] == "L+Rt" else 1
        items = [r["item"]] + ([r["nut"]] if r["nut"] else []) + [r["washer"]] * r["washers"]
        for it in items:
            if it is None:
                continue
            it = it.replace(" (A2)", "")
            if it.startswith("ISO 7089"):
                it = f"ISO 7089 {it.split()[-1]} washer"
            count[it] += k
            if r["a2"]:
                a2[it] += k
    lines = []
    for it in sorted(count):
        n = count[it]
        spare = 0 if "Turned" in it else max(2, math.ceil(n * SPARES))   # made to order: no spare
        p = price(it)
        n_a2 = a2.get(it, 0)
        cost = round((n + spare) * p + n_a2 * p * 0.5, 2)
        lines.append({"item": it, "qty": n, "of_which_a2": n_a2, "spares": spare, "unit_rm": p, "total_rm": cost})
    extra = []
    for it, n, where in NOT_DRAWN:
        if n == 0:
            extra.append({"item": it, "qty": 0, "where": where, "total_rm": 0.0})
            continue
        spare = 0 if n == 1 else max(2, math.ceil(n * SPARES))   # one kit or bottle: no spare
        p = price(it)
        extra.append({"item": it, "qty": n, "where": where, "spares": spare, "unit_rm": p,
                      "total_rm": round((n + spare) * p, 2)})
    total = round(sum(x["total_rm"] for x in lines + extra), 2)
    res = {"drawn": lines, "not_drawn": extra, "total_rm": total, "price_source": PRICE_SOURCE,
           "pieces_drawn": sum(x["qty"] for x in lines), "a2_pieces": sum(a2.values()),
           "lengths_ok": all(r["ok"] for r in rows), "clashes": chk["fasteners"]["clashes"]}
    (HERE / "out" / "rover2_hardware.json").write_text(json.dumps(res, indent=1), encoding="utf-8")

    def tab(rs, head, keys):
        s = "| " + " | ".join(head) + " |\n|" + "---|" * len(head) + "\n"
        return s + "".join("| " + " | ".join(str(r.get(k, "")) for k in keys) + " |\n" for r in rs)

    by_joint = {}
    for r in rows:
        by_joint.setdefault((r["joint"], r["what"], r["item"]), [0, r["engagement_mm"], r["stack_mm"], r["end"]])
        by_joint[(r["joint"], r["what"], r["item"])][0] += 2 if r["side"] == "L+Rt" else 1
    jt = [{"j": j, "w": w, "i": i, "n": v[0], "s": v[2], "e": v[3], "g": v[1] if v[1] is not None else "-"}
          for (j, w, i), v in sorted(by_joint.items())]
    L = ["# Explorer 6: hardware list",
         "",
         "Internal design page, written by `cad/rover/hardware_e6.py` from the CAD (CP-E4). Do not edit by hand.",
         "",
         f"Every bolt, nut, washer, dowel and e-clip below is drawn in the CAD in its hole: {res['pieces_drawn']} "
         f"pieces per robot, {res['a2_pieces']} of them A2 stainless (within 30 mm of an angle-sensor magnet). "
         f"Lengths are picked from the clamped stack (Calculated); the thread engagement rule is Design: at least "
         f"1.0 x d in 4 mm aluminium (threadlocker), 0.8 x d in board standoffs, 0.6 x d in the motor's steel face "
         f"(its holes are 3 mm deep; through the 6 mm knuckle its screws are M3 x 8 with no washer). Nuts on moving "
         f"joints are nylon-insert (ISO 10511).",
         "",
         f"Hardware total about RM {total:.2f} with 10 % spares ({PRICE_SOURCE}).",
         "",
         "## Bought list (drawn parts)",
         "",
         tab(lines, ["Item", "Qty", "Of which A2", "Spares", "RM each", "RM"],
             ["item", "qty", "of_which_a2", "spares", "unit_rm", "total_rm"]),
         "## Not drawn, but in the kit",
         "",
         tab(extra, ["Item", "Qty", "Where", "RM"], ["item", "qty", "where", "total_rm"]),
         "## Per joint (Calculated)",
         "",
         tab(jt, ["Joint", "What", "Item", "Qty", "Stack mm", "End", "Engagement mm"], ["j", "w", "i", "n", "s", "e", "g"]),
         ]
    DOC.write_text("\n".join(L), encoding="utf-8")
    bom = ROOT / "product" / "rover" / "rover2_bom.csv"         # the parts list's fastener line follows this total
    t = bom.read_text(encoding="utf-8")
    t2 = re.sub(r'^("Fasteners, dowels[^"]*",body,1,)[^,]+,', lambda m: f"{m.group(1)}{total:.2f},", t, flags=re.M)
    if t2 != t:
        bom.write_text(t2, encoding="utf-8")
    print(json.dumps({k: v for k, v in res.items() if k not in ("drawn", "not_drawn")}, indent=1))


if __name__ == "__main__":
    main()
