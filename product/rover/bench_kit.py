"""CP-H6 (D-038): the bench kit for the stages: what to buy, the rigs to make with their drawings, and who uses what.

    python product/rover/bench_kit.py   -> E6_BENCH_KIT.md, bench_rigs/*.dxf and *.png

One kit serves both robots. Nothing is bought here; prices are labelled. rover2_bom.py takes the total for its "tools,
test rigs and jigs" line and rover2_quote.py lists the kit in ORDER2.md.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT, MD = HERE / "bench_rigs", HERE / "E6_BENCH_KIT.md"
DATE = "2026-12-02"

BUY = [  # tool (the name the steps use), item, qty, RM, evidence, note
    ("multimeter", "Digital multimeter with continuity buzzer", 1, 40.0, "Assumption", "price not seen"),
    ("clamp meter", "DC clamp meter, 10 A range or lower, 0.01 A steps", 1, 120.0, "Assumption", "must say DC; price not seen"),
    ("IR thermometer", "Infrared thermometer to 150 C", 1, 45.0, "Assumption", "price not seen; tape a matt patch on shiny metal"),
    ("luggage scale", "Luggage scale 50 kg", 1, 20.0, "Assumption", "price not seen"),
    ("kitchen scale", "Kitchen scale 5 kg or more, 1 g, flat top", 1, 30.0, "Assumption", "price not seen"),
    ("angle gauge", "Digital angle gauge, magnetic, 0.1 deg", 1, 45.0, "Assumption", "price not seen"),
    ("soldering kit", "Soldering iron 60 W, stand, solder, wick", 1, 60.0, "Assumption", "price not seen"),
    ("heat-shrink", "Heat-shrink assortment and heat gun", 1, 60.0, "Assumption", "price not seen; the robot's own heat-shrink is in the parts list"),
    ("crimper", "SN-28B pin crimper", 1, 33.90, "Assumption", "bom.csv's Lazada listing of 2026-11-13 (Supplier-published there), carried over"),
    ("USB cable", "USB-C data cable", 1, 12.0, "Assumption", "price not seen"),
    ("safety glasses", "Safety glasses", 1, 10.0, "Assumption", "price not seen"),
    ("plywood", "Plywood 18 mm, 1220 x 2440, cut to size", 2, 110.0, "Assumption", "offcuts do; price not seen"),
    ("screws", "Wood screws 4 x 40, grip tape 50 mm x 5 m, strap 25 mm", 1, 40.0, "Assumption", "price not seen"),
]
OWNED = {"bench supply": "the owner's 36 V current-limited unit (Owner, the earlier test bed Phase A)", "phone camera": "the owner's phone (stopwatch, slow motion)",
         "none": "no tool"}

T = 18.0                                                      # plywood
KERB_H, KERB = 150.0, (800.0, 700.0)                          # Owner: the 150 mm kerb; Design: long enough for the robot to stand on
RAMP_L, RAMP_W, RAMP_DEG = 1200.0, 700.0, 20.0                # Owner (D-038): 1.2 m, 20 deg
ARM, ARM_W, ARM_T = 200.0, 40.0, 4.0                          # Design: 200 mm from the wheel hub's hex to the scale pad
HEX = 12.2                                                    # Design: the hub's 12 mm hex plus 0.2
BLOCK = (150.0, 120.0)

RIG_NAMES = {"kerb block": "kerb_block", "ramp": "ramp", "torque arm": "torque_arm", "wheel-load blocks": "wheel_load_block"}


def rect(w, h):
    return [(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)]


def rigs():
    """{rig: {panels: [(name, qty, outline, holes)], note}}; holes: (x, y, d)."""
    base, rise = RAMP_L * math.cos(math.radians(RAMP_DEG)), RAMP_L * math.sin(math.radians(RAMP_DEG))
    wall = KERB_H - T
    hx = [(20.0 + HEX / math.sqrt(3) * math.cos(math.radians(60 * k)), ARM_W / 2 + HEX / math.sqrt(3) * math.sin(math.radians(60 * k)))
          for k in range(6)]
    return {
        "kerb block": {"mat": "18 mm plywood", "panels": [
            ("top", 1, rect(*KERB), []), ("long side", 2, rect(KERB[0], wall), []), ("cross piece", 3, rect(KERB[1] - 2 * T, wall), [])],
            "note": f"{KERB_H:.0f} mm high: {T:.0f} mm top on {wall:.0f} mm walls. The front edge square, not rounded. Wedge it against a wall."},
        "ramp": {"mat": "18 mm plywood", "panels": [
            ("deck", 1, rect(RAMP_L, RAMP_W), []), ("side", 3, [(0.0, 0.0), (round(base, 1), 0.0), (round(base, 1), round(rise, 1))], []),
            ("back", 1, rect(RAMP_W, round(rise, 1)), [])],
            "note": f"{RAMP_DEG:.0f} deg: the sides rise {rise:.0f} mm over {base:.0f} mm, under a {RAMP_L:.0f} mm deck. Grip tape on the wheel "
                    "lines. Check with the angle gauge; chock it."},
        "torque arm": {"mat": "4 mm aluminium offcut", "panels": [
            ("arm", 1, rect(ARM + 40.0, ARM_W), [(20.0 + ARM, ARM_W / 2, 5.0)], hx)],
            "note": f"The wheel hub's 12 mm hex in the {HEX} mm hexagon; a 5 mm bolt, head down, {ARM:.0f} mm away presses the kitchen scale. "
                    "Clamp the motor; stand clear of the arm's swing."},
        "wheel-load blocks": {"mat": "18 mm plywood", "panels": [("block", 5, rect(*BLOCK), [])],
                              "note": "Five blocks packed to the kitchen scale's platform height (measure it), so all six wheels stand level."},
    }


class Dxf:
    def __init__(self):
        self.e = []

    def line(self, a, b):
        self.e += ["0", "LINE", "8", "CUT", "10", f"{a[0]:.3f}", "20", f"{a[1]:.3f}", "11", f"{b[0]:.3f}", "21", f"{b[1]:.3f}"]

    def poly(self, pts, dx):
        pts = [(x + dx, y) for x, y in pts]
        for a, b in zip(pts, pts[1:] + pts[:1]):
            self.line(a, b)

    def circle(self, x, y, d):
        self.e += ["0", "CIRCLE", "8", "CUT", "10", f"{x:.3f}", "20", f"{y:.3f}", "40", f"{d / 2:.3f}"]

    def text(self):
        return "\n".join(["0", "SECTION", "2", "ENTITIES", *self.e, "0", "ENDSEC", "0", "EOF"]) + "\n"


def dxf_text(r):
    d, x = Dxf(), 0.0
    for p in r["panels"]:
        _, _, pts, holes = p[:4]
        d.poly(pts, x)
        for hx, hy, dia in holes:
            d.circle(hx + x, hy, dia)
        if len(p) > 4:
            d.poly(p[4], x)
        x += max(q[0] for q in pts) + 50.0
    return d.text()


def draw(name, r, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    n = len(r["panels"])
    fig, axs = plt.subplots(1, n, figsize=(4.6 * n, 4.0), squeeze=False)
    for ax, p in zip(axs[0], r["panels"]):
        nm, q, pts, holes = p[:4]
        xs, ys = [a[0] for a in pts], [a[1] for a in pts]
        ax.plot(xs + xs[:1], ys + ys[:1], "k-", lw=1.6)
        w, h = max(xs), max(ys)
        for hx, hy, dia in holes:
            ax.add_patch(plt.Circle((hx, hy), dia / 2, fill=False, lw=1.2))
            ax.annotate(f"{dia:g} dia, {hx:g} from the left", (hx, hy), xytext=(hx, hy + 1.6 * h), fontsize=8, ha="right", arrowprops={"arrowstyle": "-"})
        if len(p) > 4:
            ax.plot([a[0] for a in p[4] + p[4][:1]], [a[1] for a in p[4] + p[4][:1]], "k-", lw=1.2)
            ax.annotate(f"hexagon {HEX:g} across flats, centre 20 from the left", (20, 20), xytext=(20, 2.9 * h), fontsize=8,
                        arrowprops={"arrowstyle": "-"})
        m = 0.06 * max(w, h)
        ax.annotate("", (0, -m), (w, -m), arrowprops={"arrowstyle": "<->"})
        ax.text(w / 2, -2.0 * m, f"{w:g}", ha="center", va="top", fontsize=9)
        ax.annotate("", (w + m, 0), (w + m, h), arrowprops={"arrowstyle": "<->"})
        ax.text(w + 1.6 * m, h / 2, f"{h:g}", va="center", fontsize=9)
        ax.set_title(f"{nm} x {q}", fontsize=10, pad=70 if len(p) > 4 else 6)
        ax.set_aspect("equal")
        ax.margins(0.25)
        ax.axis("off")
    fig.suptitle(f"{name}: {r['mat']}, mm", fontsize=12)
    fig.savefig(path, dpi=110, bbox_inches="tight", metadata={"Software": None})
    plt.close(fig)


def total():
    return round(sum(q * rm for _, _, q, rm, _, _ in BUY), 2)


def users():
    """{tool: [step ids]} from the stages."""
    sys.path.insert(0, str(HERE))
    import bench_2a_stages as ST
    out = {}
    for s in ST.steps().values():
        for t in s["tools"]:
            out.setdefault(t, []).append(s["id"])
    return out


def short(ids):
    return ", ".join(ids) if len(ids) < 9 else f"{', '.join(ids[:4])} ... ({len(ids)} steps)"


def order_section():
    L = ["## Bench kit (one for both robots)", "", "From `bench_kit.py` (CP-H6). Rigs are made from the plywood and an aluminium offcut.", "",
         "| Item | Qty | Unit RM | Line RM | Evidence (date) | Note |", "|---|---|---|---|---|---|"]
    for _, item, q, rm, ev, note in BUY:
        L.append(f"| {item} | {q} | {rm:.2f} | {q * rm:.2f} | {ev} ({DATE}) | {note} |")
    return L + ["", f"**Bench kit: RM {total():,.2f}** (it is the tools and rigs line above).", ""]


def md():
    u = users()
    L = ["# Bench kit: Explorer 6 and Gecko (CP-H6)", "", "Generated by `product/rover/bench_kit.py`; do not edit by hand. Nothing is bought by "
         "the assistant: the owner orders.", "", "## Buy", "", "| Tool | Item | Qty | RM each | RM | Evidence | Used in steps |",
         "|---|---|---|---|---|---|---|"]
    for t, item, q, rm, ev, note in BUY:
        L.append(f"| {t} | {item} | {q} | {rm:.2f} | {q * rm:.2f} | {ev}: {note} | {short(u[t]) if t in u else 'building the harness and the rigs'} |")
    L += ["", f"Total RM {total():,.2f}.", "", "Already there: " + "; ".join(f"{k} ({v})" for k, v in OWNED.items() if k != "none") + ".", "",
          "## Make", ""]
    for n, r in rigs().items():
        f = RIG_NAMES[n]
        L += [f"### {n.capitalize()}", "", f"{r['mat']}. {r['note']} Steps: {short(u.get(n, []))}. Cut file `bench_rigs/{f}.dxf` (panels side by "
              "side, each drawn once).", "", "| Panel | Qty | Size mm |", "|---|---|---|"]
        for p in r["panels"]:
            L.append(f"| {p[0]} | {p[1]} | {max(a[0] for a in p[2]):g} x {max(a[1] for a in p[2]):g}{' (triangle)' if len(p[2]) == 3 else ''} |")
        L += ["", f"![{n}](bench_rigs/{f}.png)", ""]
    return "\n".join(L)


def main():
    OUT.mkdir(exist_ok=True)
    for n, r in rigs().items():
        (OUT / f"{RIG_NAMES[n]}.dxf").write_text(dxf_text(r), encoding="utf-8")
        draw(n.capitalize(), r, OUT / f"{RIG_NAMES[n]}.png")
    MD.write_text(md(), encoding="utf-8")
    print("bench kit RM", total(), {k: len(v) for k, v in users().items()})


if __name__ == "__main__":
    main()
