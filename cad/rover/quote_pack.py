"""Steel-shop quote pack v2 for the two-deck rover body, CP-R2 of product/rover/PLAN.md (D-022).

    python cad/rover/quote_pack.py
Reads cad/rover/rover.json and cad/rover/features.py (the same holes as the 3D CAD). Writes cad/rover/out/quote/:
    plate_flat.dxf, deck_flat.dxf, bracket_flat.dxf   flat patterns in mm. Layer CUT = laser profile and holes;
                                                      layer BEND = bend centre lines (not cut)
    rover_steel_drawing.pdf         p1 bottom plate flat, p2 top deck, p3 L-bracket flat + bent, p4 bent outside sizes
    flat_checks.json                flat sizes, bend allowance, flat mass vs CAD mass, hole counts, parts per set
The bent STEP files (plate.step, deck.step, bracket.step) come from build_rover.py.

Unfolding: inside face up. Each 90 deg bend adds a bend allowance BA = (pi/2) x (inner radius + K x thickness).
Flat coordinates (u, v):
    plate    u = x (flanges continue outward in u), v = y
    deck     u = x, v = y
    bracket  u = across the bracket width, v = 0 at the foot's free end, running over the bend and up the upright
"""
from __future__ import annotations

import json
import math
import textwrap
from pathlib import Path

import features as FT

HERE = Path(__file__).resolve().parent
OUT = HERE / "out" / "quote"
SPEC = FT.SPEC
PER_SET = {"plate": 1, "deck": 1, "bracket": 4}
SET_QTYS = (1, 10, 50)


def bend_allowance(spec=SPEC) -> float:
    s = spec["sheet"]
    return math.pi / 2 * (s["inner_bend_radius_mm"] + s["k_factor"] * s["thickness_mm"])


# ------------------------------------------------------------------ layouts
def plate_layout(spec=SPEC) -> dict:
    g, ba = FT.geometry(spec), bend_allowance(spec)
    lf = g["flange_top"] - g["zb"]               # flange flat length
    u_end = g["xf"] + ba + lf
    hy = g["hy"]
    outline = [(-u_end, -hy), (u_end, -hy), (u_end, hy), (-u_end, hy)]
    bends = [{"name": "BF plate-front", "a": (g["xf"] + ba / 2, -hy), "b": (g["xf"] + ba / 2, hy)},
             {"name": "BR plate-rear", "a": (-g["xf"] - ba / 2, -hy), "b": (-g["xf"] - ba / 2, hy)}]
    return {"ba": ba, "lf": lf, "u_end": u_end, "v_end": hy, "outline": outline, "bends": bends}


def deck_layout(spec=SPEC) -> dict:
    g = FT.geometry(spec)
    hx, hy = g["hx"], g["hy"]
    return {"u_end": hx, "v_end": hy, "outline": [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)], "bends": []}


def bracket_layout(spec=SPEC) -> dict:
    g, ba = FT.geometry(spec), bend_allowance(spec)
    lfoot = g["br_foot"] - g["foot_flat_w0"]     # foot flat (free end to bend tangent)
    lup = g["up_top"] - g["up_flat_z0"]          # upright flat (bend tangent to top edge)
    hw = g["br_w"] / 2
    v_end = lfoot + ba + lup
    outline = [(-hw, 0.0), (hw, 0.0), (hw, v_end), (-hw, v_end)]
    bends = [{"name": "B1 foot-upright", "a": (-hw, lfoot + ba / 2), "b": (hw, lfoot + ba / 2)}]
    return {"ba": ba, "lfoot": lfoot, "lup": lup, "u_end": hw, "v_end": v_end, "outline": outline, "bends": bends}


def flat_feature(f, spec=SPEC) -> dict:
    """Map a 3D face feature to flat (u, v) with its half sizes along u and v."""
    g, ba = FT.geometry(spec), bend_allowance(spec)
    face = f["face"]
    out = {"kind": f["kind"], "what": f["what"]}
    a, b = FT.half_extent(f)
    if face in ("plate", "deck"):
        u, v, hu, hv = f["x"], f["y"], a, b
    elif face.startswith("flange"):              # flange: z runs along u (outward), y along v
        s = 1 if face == "flange_F" else -1
        u, v, hu, hv = s * (g["xf"] + ba + (f["z"] - g["zb"])), f["y"], b, a
    elif face == "foot":                         # w measured in from the upright's outer face
        u, v, hu, hv = f["u"], g["br_foot"] - f["w"], a, b
    elif face == "upright":
        lfoot = g["br_foot"] - g["foot_flat_w0"]
        u, v, hu, hv = f["u"], lfoot + ba + (f["z"] - g["up_flat_z0"]), a, b
    else:
        raise ValueError(face)
    out.update({"u": u, "v": v, "hu": hu, "hv": hv})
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


def inside_margin(ff, lay) -> float:
    """Smallest distance from the feature's edge to the flat outline (all outlines are rectangles)."""
    xs = [p[0] for p in lay["outline"]]
    ys = [p[1] for p in lay["outline"]]
    return min(ff["u"] - ff["hu"] - min(xs), max(xs) - ff["u"] - ff["hu"],
               ff["v"] - ff["hv"] - min(ys), max(ys) - ff["v"] - ff["hv"])


def bend_margin(ff, lay) -> float:
    """Smallest distance from the feature's edge to a bend zone edge (BA strip around the bend line)."""
    m = math.inf
    for b in lay["bends"]:
        half = lay["ba"] / 2
        if abs(b["a"][0] - b["b"][0]) < 1e-9:    # bend line along v, at u = const
            m = min(m, abs(ff["u"] - b["a"][0]) - half - ff["hu"])
        else:
            m = min(m, abs(ff["v"] - b["a"][1]) - half - ff["hv"])
    return m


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


# ------------------------------------------------------------------ build + checks
def build(spec=SPEC) -> dict:
    t = spec["sheet"]["thickness_mm"]
    rho = spec["materials"][spec["body"]["material"]]["density_g_cm3"] / 1000
    cad = json.loads((HERE / "out" / "rover_checks.json").read_text(encoding="utf-8"))["mass_g"]
    cad_mass = {"plate": cad["plate"], "deck": cad["deck"], "bracket": cad["bracket_each"]}
    parts = {
        "plate": (plate_layout(spec), FT.plate_features(spec)),
        "deck": (deck_layout(spec), FT.deck_features(spec)),
        "bracket": (bracket_layout(spec), FT.bracket_features(spec)),
    }
    res, checks = {}, {"bend_allowance_mm": round(bend_allowance(spec), 3), "k_factor": spec["sheet"]["k_factor"],
                       "thickness_mm": t, "parts": {}}
    ok_all = True
    for name, (lay, feats) in parts.items():
        ff = [flat_feature(f, spec) for f in feats]
        area = polygon_area(lay["outline"]) - sum(feature_area(f) for f in ff)
        mass = area * t * rho
        diff = 100 * (mass - cad_mass[name]) / cad_mass[name]
        im = min(inside_margin(f, lay) for f in ff)
        bm = min((bend_margin(f, lay) for f in ff), default=math.inf)
        xs = [p[0] for p in lay["outline"]]
        ys = [p[1] for p in lay["outline"]]
        size = [round(max(xs) - min(xs), 2), round(max(ys) - min(ys), 2)]
        ok = abs(diff) <= 2.0 and im >= 2 * t - 1e-9
        ok_all &= ok
        res[name] = {"layout": lay, "ff": ff}
        checks["parts"][name] = {
            "per_set": PER_SET[name], "flat_size_mm": size, "bends": len(lay["bends"]), "cutouts": len(ff),
            "flat_mass_g": round(mass, 1), "cad_mass_g": cad_mass[name], "mass_diff_pct": round(diff, 2),
            "min_feature_to_outline_mm": round(im, 2),
            "min_feature_to_bend_zone_mm": None if bm == math.inf else round(bm, 2),
            "ok": ok,
        }
    g = FT.geometry(spec)
    checks["bent_outside_mm"] = {
        "plate": {"length": 2 * g["hx"], "width": 2 * g["hy"], "flange_height": g["flange_top"] - g["z0"]},
        "deck": {"length": 2 * g["hx"], "width": 2 * g["hy"]},
        "bracket": {"width": g["br_w"], "foot": g["br_foot"], "upright": g["up_top"] - g["zp"]},
    }
    set_mass = sum(PER_SET[n] * checks["parts"][n]["flat_mass_g"] for n in PER_SET)
    checks["set_flat_mass_g"] = round(set_mass, 1)
    checks["set_cad_mass_g"] = cad["steel_parts"]
    checks["order_qty"] = {f"{s}_sets": {n: s * PER_SET[n] for n in PER_SET} for s in SET_QTYS}
    checks["flat_matches_cad"] = ok_all
    res["checks"] = checks
    return res


def write_dxf(res):
    for name in PER_SET:
        d = Dxf()
        lay = res[name]["layout"]
        d.polygon(lay["outline"])
        for f in res[name]["ff"]:
            d.feature(f)
        for b in lay["bends"]:
            d.line(b["a"], b["b"], "BEND")
        d.write(OUT / f"{name}_flat.dxf")


# ------------------------------------------------------------------ PDF drawing
NOTES = [
    "MATERIAL: mild steel plate 2.0 mm (MS / SPHC or equal). Units: mm. Scale: fit to page, do not measure the print.",
    "FINISH: deburr all edges, no sharp edges (student kit). Quote both: powder coat (colour TBC) and zinc plating. "
    "Keep powder coat out of the 3.2 mm holes if possible (mask or ream), or tell us the coat thickness.",
    "TOLERANCES (unless stated): laser profile and holes +/-0.1; bent flange length +/-0.3; bend angle +/-1 deg.",
    "BENDS: all 90 deg, inner radius 2 mm (or your standard close to the thickness), bends UP towards the face shown.",
    "FLAT PATTERN uses K = 0.38 (bend allowance 4.34 mm per bend). Re-unfold from the STEP file with your own bend "
    "deduction if you prefer: the OUTSIDE dimensions of the bent parts on page 4 are the ones that matter.",
    "Do not tap any hole. All small holes are 3.2 mm clearance for M3 bolts with nuts.",
]


def draw_pdf(res):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_pdf import PdfPages
    from matplotlib.patches import Circle, Polygon, Rectangle

    g = FT.geometry(SPEC)
    ck = res["checks"]

    def frame(title, sub):
        fig = plt.figure(figsize=(16.54, 11.69))          # A3 landscape
        fig.text(0.03, 0.965, title, fontsize=18, weight="bold")
        fig.text(0.03, 0.94, sub, fontsize=10, color="#444444")
        tb = ("Salbotics | Rover base body, two-deck (modular robot kit, concept) | Rev B, 2026-11-09 | "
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

    def draw_bends(ax, lay, fs=7.5):
        for b in lay["bends"]:
            ax.plot([b["a"][0], b["b"][0]], [b["a"][1], b["b"][1]], ls="--", color="#c0392b", lw=0.9)
            mx, my = (b["a"][0] + b["b"][0]) / 2, (b["a"][1] + b["b"][1]) / 2
            vert = abs(b["a"][0] - b["b"][0]) < 1e-6
            ax.text(mx + (2 if vert else 0), my + (0 if vert else 1.5), b["name"] + "  UP 90 R2", color="#c0392b",
                    fontsize=fs, rotation=90 if vert else 0, ha="left" if vert else "center", va="bottom")

    def dim(ax, a, b, off, text, vertical=False, fs=8):
        if vertical:
            x = a[0] + off
            ax.annotate("", (x, a[1]), (x, b[1]), arrowprops=dict(arrowstyle="<->", lw=0.6))
            ax.text(x + 1.5, (a[1] + b[1]) / 2, text, rotation=90, va="center", fontsize=fs)
        else:
            y = a[1] + off
            ax.annotate("", (a[0], y), (b[0], y), arrowprops=dict(arrowstyle="<->", lw=0.6))
            ax.text((a[0] + b[0]) / 2, y + 1.5, text, ha="center", fontsize=fs)

    def side_panel(fig, ff, extra=()):
        side = fig.add_axes([0.67, 0.08, 0.30, 0.84])
        side.axis("off")
        counts = {}
        for f in ff:
            key = (f["what"], "%.1f dia" % f["d"] if f["kind"] == "circle" else
                   "%.1f x %.1f %s" % (2 * f["hu"], 2 * f["hv"], f["kind"]))
            counts[key] = counts.get(key, 0) + 1
        y = 0.98
        side.text(0, y, "CUT-OUTS", weight="bold", fontsize=10)
        for w, s, n in [("Feature", "Size", "Qty")] + [(w, s, str(n)) for (w, s), n in counts.items()]:
            y -= 0.03
            side.text(0, y, w, fontsize=8.5)
            side.text(0.50, y, s, fontsize=8.5)
            side.text(0.88, y, n, fontsize=8.5)
        for line in extra:
            y -= 0.03
            side.text(0, y, line, fontsize=8.5)
        y -= 0.05
        side.text(0, y, "NOTES", weight="bold", fontsize=10)
        for n in NOTES:
            for k, line in enumerate(textwrap.wrap(n, 62)):
                y -= 0.026
                side.text(0, y, ("- " if k == 0 else "  ") + line, fontsize=8.2)

    def flat_page(pdf, name, title, sub, n_page, extra=(), annotate=None):
        lay, ff = res[name]["layout"], res[name]["ff"]
        fig = frame(title, sub)
        ax = fig.add_axes([0.03, 0.08, 0.62, 0.84])
        ax.add_patch(Polygon(lay["outline"], closed=True, fill=True, fc="#eef1f4", ec="black", lw=1.0))
        draw_feats(ax, ff)
        draw_bends(ax, lay)
        xs = [p[0] for p in lay["outline"]]
        ys = [p[1] for p in lay["outline"]]
        span = max(max(xs) - min(xs), max(ys) - min(ys))
        o = span * 0.05
        dim(ax, (min(xs), min(ys)), (max(xs), min(ys)), -o, f"{max(xs) - min(xs):.2f}")
        dim(ax, (max(xs), min(ys)), (max(xs), max(ys)), o, f"{max(ys) - min(ys):.2f}", vertical=True)
        if annotate:
            annotate(ax, lay, o)
        ax.set_xlim(min(xs) - 2 * o, max(xs) + 3 * o)
        ax.set_ylim(min(ys) - 3 * o, max(ys) + 2.5 * o)
        ax.set_aspect("equal")
        ax.axis("off")
        side_panel(fig, ff, extra)
        pdf.savefig(fig)
        fig.savefig(OUT / f"drawing_p{n_page}.png", dpi=70)
        plt.close(fig)

    p = ck["parts"]
    with PdfPages(OUT / "rover_steel_drawing.pdf") as pdf:
        def ann_plate(ax, lay, o):
            dim(ax, (-g["xf"], lay["v_end"]), (g["xf"], lay["v_end"]), o * 0.6,
                f"{2 * g['xf']:.1f} (plate between bend tangents)")
            ax.text(lay["u_end"] - lay["lf"] / 2, 0, "front flange", rotation=90, ha="center", va="center",
                    fontsize=8, color="#555555")
            ax.text(-lay["u_end"] + lay["lf"] / 2, 0, "rear flange", rotation=90, ha="center", va="center",
                    fontsize=8, color="#555555")

        flat_page(pdf, "plate", "Part 1: Bottom plate, flat pattern (2.0 mm mild steel, qty 1 per set)",
                  f"Flat size {p['plate']['flat_size_mm'][0]} x {p['plate']['flat_size_mm'][1]} mm | 2 bends | "
                  f"{p['plate']['cutouts']} cut-outs | about {p['plate']['flat_mass_g']:.0f} g | file plate_flat.dxf "
                  "(layer CUT = laser, layer BEND = bend lines, not cut)", 1, annotate=ann_plate)

        flat_page(pdf, "deck", "Part 2: Top deck, flat plate (2.0 mm mild steel, qty 1 per set, no bends)",
                  f"Size {p['deck']['flat_size_mm'][0]:.0f} x {p['deck']['flat_size_mm'][1]:.0f} mm | "
                  f"{p['deck']['cutouts']} holes (M3 clearance 3.2 mm on a 20 mm grid, cable hole 24 mm) | "
                  f"about {p['deck']['flat_mass_g']:.0f} g | file deck_flat.dxf", 2)

        def ann_bracket(ax, lay, o):
            ax.text(0, lay["lfoot"] / 2 - 4, "foot", ha="center", fontsize=8, color="#555555")
            ax.text(0, lay["v_end"] - 3, "upright (motor side)", ha="center", fontsize=8, color="#555555")
            dim(ax, (-lay["u_end"], 0), (-lay["u_end"], lay["lfoot"]), -o * 1.2, f"{lay['lfoot']:.1f}",
                vertical=True)

        flat_page(pdf, "bracket", "Part 3: Motor L-bracket, flat pattern (2.0 mm mild steel, qty 4 per set)",
                  f"Flat size {p['bracket']['flat_size_mm'][0]:.0f} x {p['bracket']['flat_size_mm'][1]} mm | 1 bend | "
                  f"{p['bracket']['cutouts']} cut-outs | about {p['bracket']['flat_mass_g']:.0f} g each | "
                  "file bracket_flat.dxf | all 4 brackets identical (symmetric, no left/right hand)", 3,
                  extra=("", "Motor slots: 6.0 x 3.2 mm, so the motor face", "screws can float +/-1.4 mm."),
                  annotate=ann_bracket)

        # Page 4: bent parts, outside dimensions (sections)
        fig = frame("Bent parts: outside dimensions (the critical ones)",
                    "Section A: bottom plate along the body (front-rear). Section B: L-bracket across its bend. "
                    "Inner bend radius 2 mm on every bend.")
        t, ri, ro = g["t"], g["ri"], g["ro"]
        L, h = 2 * g["hx"], g["flange_top"] - g["z0"]

        def arc_pts(cx, cy, r, a0, a1, n=12):
            return [(cx + r * math.cos(math.radians(a0 + (a1 - a0) * i / n)),
                     cy + r * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + 1)]

        ax = fig.add_axes([0.04, 0.12, 0.56, 0.75])
        xf = g["xf"]
        sec = ([(-xf, 0)] + [(xf, 0)] + arc_pts(xf, ro, ro, -90, 0) + [(L / 2, h), (L / 2 - t, h)]
               + arc_pts(xf, ro, ri, 0, -90) + [(-xf, t)] + arc_pts(-xf, ro, ri, -90, -180)
               + [(-L / 2 + t, h), (-L / 2, h)] + arc_pts(-xf, ro, ro, 180, 270))
        ax.add_patch(Polygon(sec, closed=True, fc="#9aa6b0", ec="black", lw=1.0))
        dim(ax, (-L / 2, 0), (L / 2, 0), -10, f"{L:.0f} outside")
        dim(ax, (L / 2, 0), (L / 2, h), 8, f"{h:.0f} outside", vertical=True)
        ax.text(0, -24, "Section A: bottom plate, front flange right (looking from the right side)", ha="center",
                fontsize=10)
        ax.set_xlim(-L / 2 - 20, L / 2 + 30)
        ax.set_ylim(-35, h + 25)
        ax.set_aspect("equal")
        ax.axis("off")

        ax = fig.add_axes([0.64, 0.12, 0.33, 0.75])
        F, U = g["br_foot"], g["up_top"] - g["zp"]
        # upright outer face at y = 0, foot runs to +y; z up from foot underside
        secb = ([(F, 0), (ro, 0)] + arc_pts(ro, ro, ro, -90, -180) + [(0, U), (t, U)]
                + arc_pts(ro, ro, ri, 180, 270) + [(F, t)])
        ax.add_patch(Polygon(secb, closed=True, fc="#9aa6b0", ec="black", lw=1.0))
        az = g["axle_z"] - g["zp"]
        ax.plot([-4, t + 4], [az, az], ls="-.", color="#555555", lw=0.6)
        dim(ax, (0, 0), (F, 0), -5, f"{F:.0f} outside", fs=9)
        dim(ax, (F, 0), (F, U), 5, f"{U:.0f} outside", vertical=True, fs=9)
        dim(ax, (-6, 0), (-6, az), 0, f"motor axis {az:.1f}", vertical=True, fs=8)
        ax.text(F / 2, -14, f"Section B: L-bracket (width {g['br_w']:.0f})", ha="center", fontsize=10)
        ax.set_xlim(-14, F + 16)
        ax.set_ylim(-20, U + 10)
        ax.set_aspect("equal")
        ax.axis("off")
        pdf.savefig(fig)
        fig.savefig(OUT / "drawing_p4.png", dpi=70)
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
