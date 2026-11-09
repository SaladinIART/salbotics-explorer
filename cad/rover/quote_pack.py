"""Steel-shop quote pack for the rover body, CP-3 of product/rover/PLAN.md (D-021).

    python cad/rover/quote_pack.py
Reads cad/rover/rover.json and cad/rover/features.py (the same holes as the 3D CAD). Writes cad/rover/out/quote/:
    tray_flat.dxf, deck_flat.dxf    flat patterns in mm. Layer CUT = laser profile and holes; layer BEND = bend
                                    centre lines (not cut)
    rover_steel_drawing.pdf         page 1 tray flat pattern, page 2 deck, page 3 bent parts with outside dimensions
    flat_checks.json                flat sizes, bend allowance, flat mass vs CAD mass, hole counts
The per-part STEP files (tray.step, deck.step) come from build_rover.py.

Unfolding: inside face up. Each 90° bend adds a bend allowance BA = (pi/2) x (inner radius + K x thickness).
Flat coordinates (u, v): floor u = x, v = y; side walls continue outward in v; front and rear walls continue in u.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import features as FT

HERE = Path(__file__).resolve().parent
OUT = HERE / "out" / "quote"
SPEC = FT.SPEC


def bend_allowance(spec=SPEC) -> float:
    s = spec["sheet"]
    return math.pi / 2 * (s["inner_bend_radius_mm"] + s["k_factor"] * s["thickness_mm"])


def tray_layout(spec=SPEC) -> dict:
    g, ba = FT.geometry(spec), bend_allowance(spec)
    lw = g["zl"] - g["zb"]                       # side wall flat
    le = g["ztop"] - g["zb"]                     # end wall flat
    llip = g["lip"] - g["ro"]                    # lip flat
    v_end = g["yf"] + 2 * ba + lw + llip
    u_end = g["xf"] + ba + le
    xf, yf, ye = g["xf"], g["yf"], g["ye"]
    outline = [(xf, -ye), (u_end, -ye), (u_end, ye), (xf, ye), (xf, yf), (xf, v_end), (-xf, v_end), (-xf, yf),
               (-xf, ye), (-u_end, ye), (-u_end, -ye), (-xf, -ye), (-xf, -yf), (-xf, -v_end), (xf, -v_end),
               (xf, -yf)]
    bends = []
    for sv, name in ((1, "L"), (-1, "R")):
        bends.append({"name": f"B{name}1 floor-side", "a": (-xf, sv * (yf + ba / 2)), "b": (xf, sv * (yf + ba / 2))})
        v2 = yf + ba + lw + ba / 2
        bends.append({"name": f"B{name}2 side-lip", "a": (-xf, sv * v2), "b": (xf, sv * v2)})
    for su, name in ((1, "F"), (-1, "B")):
        bends.append({"name": f"B{name} floor-{'front' if su > 0 else 'rear'}",
                      "a": (su * (xf + ba / 2), -ye), "b": (su * (xf + ba / 2), ye)})
    return {"ba": ba, "lw": lw, "le": le, "llip": llip, "u_end": u_end, "v_end": v_end, "outline": outline,
            "bends": bends}


def flat_feature(f, spec=SPEC) -> dict:
    """Map a 3D face feature to flat (u, v) with its sizes along u and v."""
    g, lay = FT.geometry(spec), tray_layout(spec)
    face = f["face"]
    out = {"kind": f["kind"], "what": f["what"]}
    if face in ("floor", "deck"):
        u, v = f["x"], f["y"]
        su, sv = FT.half_extent(f)
    elif face.startswith("side"):
        s = 1 if face == "side_L" else -1
        u, v = f["x"], s * (g["yf"] + lay["ba"] + (f["z"] - g["zb"]))
        su, sv = FT.half_extent(f)
    elif face.startswith("lip"):
        s = 1 if face == "lip_L" else -1
        u = f["x"]
        v = s * (g["yf"] + 2 * lay["ba"] + lay["lw"] + (g["yf"] - abs(f["y"])))
        su, sv = FT.half_extent(f)
    else:                                         # front / rear: z runs along u, y along v
        s = 1 if face == "front" else -1
        u, v = s * (g["xf"] + lay["ba"] + (f["z"] - g["zb"])), f["y"]
        a, b = FT.half_extent(f)
        su, sv = b, a
    out.update({"u": u, "v": v, "hu": su, "hv": sv})
    if f["kind"] == "circle":
        out["d"] = f["d"]
    return out


def polygon_area(pts) -> float:
    return abs(sum(x1 * y2 - x2 * y1 for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]))) / 2


def feature_area(ff) -> float:
    if ff["kind"] == "circle":
        return math.pi * ff["d"] ** 2 / 4
    if ff["kind"] == "slot":
        r = min(ff["hu"], ff["hv"])
        return (2 * max(ff["hu"], ff["hv"]) - 2 * r) * 2 * r + math.pi * r * r
    return 4 * ff["hu"] * ff["hv"]


def point_in_polygon(p, poly) -> bool:
    x, y, inside = p[0], p[1], False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


# ------------------------------------------------------------------ DXF (R12, entities only)
class Dxf:
    def __init__(self):
        self.e = []

    def line(self, a, b, layer="CUT"):
        self.e += ["0", "LINE", "8", layer, "10", f"{a[0]:.4f}", "20", f"{a[1]:.4f}", "30", "0",
                   "11", f"{b[0]:.4f}", "21", f"{b[1]:.4f}", "31", "0"]

    def circle(self, c, r, layer="CUT"):
        self.e += ["0", "CIRCLE", "8", layer, "10", f"{c[0]:.4f}", "20", f"{c[1]:.4f}", "30", "0", "40", f"{r:.4f}"]

    def arc(self, c, r, a0, a1, layer="CUT"):
        self.e += ["0", "ARC", "8", layer, "10", f"{c[0]:.4f}", "20", f"{c[1]:.4f}", "30", "0", "40", f"{r:.4f}",
                   "50", f"{a0:.4f}", "51", f"{a1:.4f}"]

    def polygon(self, pts, layer="CUT"):
        for a, b in zip(pts, pts[1:] + pts[:1]):
            self.line(a, b, layer)

    def feature(self, ff):
        u, v, hu, hv = ff["u"], ff["v"], ff["hu"], ff["hv"]
        if ff["kind"] == "circle":
            self.circle((u, v), ff["d"] / 2)
        elif ff["kind"] == "rect":
            self.polygon([(u - hu, v - hv), (u + hu, v - hv), (u + hu, v + hv), (u - hu, v + hv)])
        else:                                     # slot, long axis along u or v
            if hu >= hv:
                r, s = hv, hu - hv
                self.line((u - s, v - r), (u + s, v - r))
                self.line((u + s, v + r), (u - s, v + r))
                self.arc((u + s, v), r, -90, 90)
                self.arc((u - s, v), r, 90, 270)
            else:
                r, s = hu, hv - hu
                self.line((u + r, v - s), (u + r, v + s))
                self.line((u - r, v + s), (u - r, v - s))
                self.arc((u, v + s), r, 0, 180)
                self.arc((u, v - s), r, 180, 360)

    def write(self, path):
        head = ["0", "SECTION", "2", "HEADER", "9", "$ACADVER", "1", "AC1009", "9", "$INSUNITS", "70", "4",
                "0", "ENDSEC", "0", "SECTION", "2", "ENTITIES"]
        Path(path).write_text("\n".join(head + self.e + ["0", "ENDSEC", "0", "EOF"]) + "\n", encoding="ascii")


def build(spec=SPEC) -> dict:
    lay = tray_layout(spec)
    g = FT.geometry(spec)
    t, rho = spec["sheet"]["thickness_mm"], spec["materials"][spec["body"]["material"]]["density_g_cm3"] / 1000
    tray_ff = [flat_feature(f, spec) for f in FT.tray_features(spec)]
    deck_ff = [flat_feature(f, spec) for f in FT.deck_features(spec)]
    deck_outline = [(-g["hx"], -g["hy"]), (g["hx"], -g["hy"]), (g["hx"], g["hy"]), (-g["hx"], g["hy"])]
    tray_area = polygon_area(lay["outline"]) - sum(feature_area(f) for f in tray_ff)
    deck_area = polygon_area(deck_outline) - sum(feature_area(f) for f in deck_ff)
    cad = json.loads((HERE / "out" / "rover_checks.json").read_text(encoding="utf-8"))["mass_g"]
    checks = {
        "bend_allowance_mm": round(lay["ba"], 3),
        "k_factor": spec["sheet"]["k_factor"],
        "tray_flat_size_mm": [round(2 * lay["u_end"], 2), round(2 * lay["v_end"], 2)],
        "deck_flat_size_mm": [2 * g["hx"], 2 * g["hy"]],
        "tray_flat_mass_g": round(tray_area * t * rho, 1),
        "tray_cad_mass_g": cad["tray"],
        "deck_flat_mass_g": round(deck_area * t * rho, 1),
        "deck_cad_mass_g": cad["deck"],
        "tray_features": len(tray_ff),
        "deck_features": len(deck_ff),
        "all_features_inside_outline": all(point_in_polygon((f["u"], f["v"]), lay["outline"]) for f in tray_ff),
        "outside_dims_mm": {"length": 2 * g["hx"], "width": 2 * g["hy"],
                            "wall_height_from_floor_underside": g["ztop"] - g["z0"], "lip": g["lip"]},
    }
    checks["tray_mass_diff_pct"] = round(100 * (checks["tray_flat_mass_g"] - cad["tray"]) / cad["tray"], 2)
    checks["deck_mass_diff_pct"] = round(100 * (checks["deck_flat_mass_g"] - cad["deck"]) / cad["deck"], 2)
    checks["flat_matches_cad"] = abs(checks["tray_mass_diff_pct"]) <= 2.0 and abs(checks["deck_mass_diff_pct"]) <= 0.5
    return {"layout": lay, "tray_ff": tray_ff, "deck_ff": deck_ff, "deck_outline": deck_outline, "checks": checks}


def write_dxf(res):
    d = Dxf()
    d.polygon(res["layout"]["outline"])
    for f in res["tray_ff"]:
        d.feature(f)
    for b in res["layout"]["bends"]:
        d.line(b["a"], b["b"], "BEND")
    d.write(OUT / "tray_flat.dxf")
    d = Dxf()
    d.polygon(res["deck_outline"])
    for f in res["deck_ff"]:
        d.feature(f)
    d.write(OUT / "deck_flat.dxf")


# ------------------------------------------------------------------ PDF drawing
NOTES = [
    "MATERIAL: mild steel plate 2.0 mm (MS / SPHC or equal). Units: mm. Scale: fit to page, do not measure the print.",
    "FINISH: deburr all edges, no sharp edges (student kit). Quote both: powder coat (colour TBC) and zinc plating.",
    "TOLERANCES (unless stated): laser profile and holes +/-0.1; bent flange length +/-0.3; bend angle +/-1 deg.",
    "BENDS: all 90 deg, inner radius 2 mm (or your standard close to the thickness), all bends UP towards the face shown.",
    "FLAT PATTERN uses K = 0.38 (bend allowance 4.34 mm per bend). Re-unfold from the STEP file with your own bend "
    "deduction if you prefer: the OUTSIDE dimensions of the bent part on page 3 are the ones that matter.",
    "The two inward lips (bends BL2, BR2) may need a gooseneck punch: please confirm the bend sequence.",
    "Do not tap any hole. All small holes are 3.2 mm clearance for M3 bolts with nuts. Corners are left open.",
]


def draw_pdf(res):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_pdf import PdfPages
    from matplotlib.patches import Circle, Polygon, Rectangle

    g = FT.geometry(SPEC)
    lay, ck = res["layout"], res["checks"]

    def frame(title, sub):
        fig = plt.figure(figsize=(16.54, 11.69))          # A3 landscape
        fig.text(0.03, 0.965, title, fontsize=18, weight="bold")
        fig.text(0.03, 0.94, sub, fontsize=10, color="#444444")
        tb = ("Salbotics | Rover base body (modular robot kit, concept) | Rev A, 2026-11-09 | "
              "Generated by cad/rover/quote_pack.py | Not built or tested yet")
        fig.text(0.03, 0.015, tb, fontsize=8.5, color="#444444")
        return fig

    def draw_feats(ax, ff):
        for f in ff:
            u, v, hu, hv = f["u"], f["v"], f["hu"], f["hv"]
            if f["kind"] == "circle":
                ax.add_patch(Circle((u, v), f["d"] / 2, fill=False, lw=0.7))
            elif f["kind"] == "rect":
                ax.add_patch(Rectangle((u - hu, v - hv), 2 * hu, 2 * hv, fill=False, lw=0.7))
            else:                                 # slot (stadium), long axis along u or v
                r, s = min(hu, hv), max(hu, hv) - min(hu, hv)
                th = [i * math.pi / 20 for i in range(21)]
                if hu >= hv:
                    pts = [(u + s + r * math.cos(-math.pi / 2 + a), v + r * math.sin(-math.pi / 2 + a)) for a in th]
                    pts += [(u - s + r * math.cos(math.pi / 2 + a), v + r * math.sin(math.pi / 2 + a)) for a in th]
                else:
                    pts = [(u + r * math.cos(a), v + s + r * math.sin(a)) for a in th]
                    pts += [(u + r * math.cos(math.pi + a), v - s + r * math.sin(math.pi + a)) for a in th]
                ax.add_patch(Polygon(pts, closed=True, fill=False, lw=0.7))

    def dim(ax, a, b, off, text, vertical=False):
        if vertical:
            x = a[0] + off
            ax.annotate("", (x, a[1]), (x, b[1]), arrowprops=dict(arrowstyle="<->", lw=0.6))
            ax.text(x + 3, (a[1] + b[1]) / 2, text, rotation=90, va="center", fontsize=8)
        else:
            y = a[1] + off
            ax.annotate("", (a[0], y), (b[0], y), arrowprops=dict(arrowstyle="<->", lw=0.6))
            ax.text((a[0] + b[0]) / 2, y + 3, text, ha="center", fontsize=8)

    with PdfPages(OUT / "rover_steel_drawing.pdf") as pdf:
        # Page 1: tray flat pattern
        fig = frame("Part 1: Tray, flat pattern (2.0 mm mild steel, qty 1 per set)",
                    f"Flat size {ck['tray_flat_size_mm'][0]} x {ck['tray_flat_size_mm'][1]} mm | "
                    f"{ck['tray_features']} cut-outs | about {ck['tray_flat_mass_g']:.0f} g | file tray_flat.dxf "
                    "(layer CUT = laser, layer BEND = bend lines, not cut)")
        ax = fig.add_axes([0.03, 0.08, 0.62, 0.84])
        ax.add_patch(Polygon(lay["outline"], closed=True, fill=True, fc="#eef1f4", ec="black", lw=1.0))
        draw_feats(ax, res["tray_ff"])
        for b in lay["bends"]:
            ax.plot([b["a"][0], b["b"][0]], [b["a"][1], b["b"][1]], ls="--", color="#c0392b", lw=0.9)
            mx, my = (b["a"][0] + b["b"][0]) / 2, (b["a"][1] + b["b"][1]) / 2
            vert = abs(b["a"][0] - b["b"][0]) < 1e-6
            ax.text(mx + (2 if vert else 0), my + (0 if vert else 2), b["name"] + "  UP 90 R2", color="#c0392b",
                    fontsize=7.5, rotation=90 if vert else 0, ha="left" if vert else "center", va="bottom")
        ue, ve = lay["u_end"], lay["v_end"]
        dim(ax, (-ue, -ve), (ue, -ve), -14, f"{2 * ue:.2f}")
        dim(ax, (ue, -ve), (ue, ve), 14, f"{2 * ve:.2f}", vertical=True)
        dim(ax, (-g["xf"], ve), (g["xf"], ve), 8, f"{2 * g['xf']:.1f} (floor between bend tangents)")
        ax.set_xlim(-ue - 25, ue + 35)
        ax.set_ylim(-ve - 30, ve + 25)
        ax.set_aspect("equal")
        ax.axis("off")
        side = fig.add_axes([0.67, 0.08, 0.30, 0.84])
        side.axis("off")
        rows = [("Feature", "Qty", "Size")]
        counts = {}
        for f in res["tray_ff"]:
            key = (f["what"], "%.1f dia" % f["d"] if f["kind"] == "circle" else
                   "%.0f x %.0f %s" % (2 * f["hu"], 2 * f["hv"], f["kind"]))
            counts[key] = counts.get(key, 0) + 1
        rows += [(w, str(n), s) for (w, s), n in counts.items()]
        y = 0.98
        side.text(0, y, "CUT-OUTS", weight="bold", fontsize=10)
        for r in rows:
            y -= 0.03
            side.text(0, y, r[0], fontsize=8.5)
            side.text(0.55, y, r[1], fontsize=8.5)
            side.text(0.68, y, r[2], fontsize=8.5)
        y -= 0.05
        side.text(0, y, "NOTES", weight="bold", fontsize=10)
        import textwrap
        for n in NOTES:
            for k, line in enumerate(textwrap.wrap(n, 62)):
                y -= 0.026
                side.text(0, y, ("- " if k == 0 else "  ") + line, fontsize=8.2)
        pdf.savefig(fig)
        fig.savefig(OUT / "drawing_p1.png", dpi=70)
        plt.close(fig)

        # Page 2: deck
        fig = frame("Part 2: Top deck, flat plate (2.0 mm mild steel, qty 1 per set, no bends)",
                    f"Size {2 * g['hx']:.0f} x {2 * g['hy']:.0f} mm | {ck['deck_features']} holes "
                    f"(M3 clearance 3.2 mm on a 20 mm grid, cable hole 24 mm) | about {ck['deck_flat_mass_g']:.0f} g | "
                    "file deck_flat.dxf")
        ax = fig.add_axes([0.05, 0.08, 0.9, 0.84])
        ax.add_patch(Polygon(res["deck_outline"], closed=True, fc="#eef1f4", ec="black", lw=1.0))
        draw_feats(ax, res["deck_ff"])
        dim(ax, (-g["hx"], -g["hy"]), (g["hx"], -g["hy"]), -10, f"{2 * g['hx']:.0f}")
        dim(ax, (g["hx"], -g["hy"]), (g["hx"], g["hy"]), 10, f"{2 * g['hy']:.0f}", vertical=True)
        dim(ax, (-100, g["hy"]), (100, g["hy"]), 6, "grid: 11 columns x 20 = 200 (hole centres)")
        ax.text(0, -g["hy"] - 22, "Deck bolts: 2 rows of 5 holes at y = +/-70 mm, x = -80, -40, 0, 40, 80 mm. "
                "All holes 3.2 mm except the 24 mm cable hole at the centre.", ha="center", fontsize=9)
        ax.set_xlim(-g["hx"] - 20, g["hx"] + 25)
        ax.set_ylim(-g["hy"] - 30, g["hy"] + 20)
        ax.set_aspect("equal")
        ax.axis("off")
        pdf.savefig(fig)
        fig.savefig(OUT / "drawing_p2.png", dpi=70)
        plt.close(fig)

        # Page 3: bent tray, outside dimensions (section views)
        fig = frame("Part 1: Tray, bent (outside dimensions are the critical ones)",
                    "Section A: across the body (left-right). Section B: along the body (front-rear). "
                    "Inner bend radius 2 mm. Motor holes centre 16.5 mm above the floor underside.")
        t, ro = g["t"], g["ro"]
        h = g["ztop"] - g["z0"]
        ax = fig.add_axes([0.04, 0.12, 0.44, 0.75])
        W, L = 2 * g["hy"], 2 * g["hx"]
        lipw = g["lip"]
        sec = [(-W / 2, 0), (W / 2, 0), (W / 2, h), (W / 2 - lipw, h), (W / 2 - lipw, h - t), (W / 2 - t, h - t),
               (W / 2 - t, t), (-W / 2 + t, t), (-W / 2 + t, h - t), (-W / 2 + lipw, h - t), (-W / 2 + lipw, h),
               (-W / 2, h)]
        ax.add_patch(Polygon(sec, closed=True, fc="#9aa6b0", ec="black", lw=1.0))
        dim(ax, (-W / 2, 0), (W / 2, 0), -10, f"{W:.0f} outside")
        dim(ax, (W / 2, 0), (W / 2, h), 8, f"{h:.0f} outside", vertical=True)
        dim(ax, (W / 2 - lipw, h), (W / 2, h), 6, f"lip {lipw:.0f}")
        ax.text(0, -26, "Section A (looking forward)", ha="center", fontsize=10)
        ax.set_xlim(-W / 2 - 20, W / 2 + 30)
        ax.set_ylim(-35, h + 25)
        ax.set_aspect("equal")
        ax.axis("off")
        ax = fig.add_axes([0.52, 0.12, 0.44, 0.75])
        secb = [(-L / 2, 0), (L / 2, 0), (L / 2, h), (L / 2 - t, h), (L / 2 - t, t), (-L / 2 + t, t),
                (-L / 2 + t, h), (-L / 2, h)]
        ax.add_patch(Polygon(secb, closed=True, fc="#9aa6b0", ec="black", lw=1.0))
        az = g["axle_z"] - g["z0"]
        for sx in (1, -1):
            ax.add_patch(Circle((sx * g["axle_x"], az), (SPEC["motor_mount"]["output_boss_diameter_mm"] + 1) / 2,
                                fill=False, lw=0.8, ls="--"))
        dim(ax, (-L / 2, 0), (L / 2, 0), -10, f"{L:.0f} outside")
        dim(ax, (-g["axle_x"], az), (g["axle_x"], az), 22, f"motor holes {2 * g['axle_x']:.0f} apart (side walls)")
        dim(ax, (L / 2, 0), (L / 2, az), 8, f"{az:.1f}", vertical=True)
        ax.text(0, -26, "Section B (side wall seen from inside, motor boss holes dashed)", ha="center", fontsize=10)
        ax.set_xlim(-L / 2 - 20, L / 2 + 30)
        ax.set_ylim(-35, h + 40)
        ax.set_aspect("equal")
        ax.axis("off")
        pdf.savefig(fig)
        fig.savefig(OUT / "drawing_p3.png", dpi=70)
        plt.close(fig)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    res = build()
    write_dxf(res)
    draw_pdf(res)
    (OUT / "flat_checks.json").write_text(json.dumps(res["checks"], indent=2), encoding="utf-8")
    print(json.dumps(res["checks"], indent=1))


if __name__ == "__main__":
    main()
