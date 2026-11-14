"""Off-road pack (CP-O2, D-026): a pivoting front axle, 100 mm tyres, a new bottom plate with windows, 70 mm deck
columns and a dry-weather deck cover.

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/build_offroad.py
Reads rover.json, features.py and out/rover_base.FCStd (the Starter / FYP Pro base). Writes cad/rover/out/:
    offroad.FCStd / offroad.step          the off-road setup, wheels on the ground
    offroad_checks.json                   overlaps, the largest clash-free swing and the stop angle, clearances,
                                          flat-pattern rules, masses and centre of mass (sim/offroad_check.py reads it)
    quote/offroad_plate_flat.dxf, quote/axle_cradle_flat.dxf, quote/pivot_hanger_flat.dxf (layers CUT and BEND)
    offroad_parts_map.json                stage / kind of every new part (for the manual's pictures)

Why it looks like this (owner, after CP-O1): the front motors sit on the plate between the plate and the deck, with
4 mm below and 11 mm above them; rocking +/-15 deg moves their outer ends 21 mm. So the pack brings its own bottom
plate with a window under each front motor (a central strip keeps the plate in one piece) and 70 mm deck columns
(today 40). The two front motors bolt into a one-piece **axle cradle** (an upside-down U: two side walls with the
bracket's motor holes, a top bar over the motors, two ears with the pivot holes). The cradle rocks on one M6 bolt
along the robot (x) through two **pivot hangers** that hang down from the deck's pack grid, clear of the control
battery holder. Two M3 **stop bolts** down from the deck set the swing limit; the rear brackets stay on the plate.
Sheet rule: a hole edge at least 6 mm from a bend, so the pivot sits 29.5 mm above the axle.
Frames: everything is drawn in the base robot's frame (65 mm wheels, ground at z = 0), then lifted 17.5 mm so the
100 mm tyres stand on the ground. Bought-part sizes (tyre width, bushing) are Assumptions: measure before ordering.
"""
import json
import math
import sys
from pathlib import Path

import FreeCAD as App
import Part

sys.path.insert(0, str(Path(__file__).resolve().parent))
import features as FT  # noqa: E402
import quote_pack as QP  # noqa: E402

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
SPEC = FT.SPEC
G = FT.geometry(SPEC)
V = App.Vector
T, RI, RO = G["t"], G["ri"], G["ro"]
HX, HY, AXZ, AXX = G["hx"], G["hy"], G["axle_z"], G["axle_x"]
STEEL = SPEC["materials"][SPEC["body"]["material"]]["density_g_cm3"] / 1000.0
BRASS = SPEC["hardware"]["brass_density_g_cm3"] / 1000.0
BA = QP.bend_allowance(SPEC)
M3, M6 = 3.2, 6.4
MIN_BEND = SPEC["sheet"]["min_hole_to_bend_mm"]
MM = SPEC["motor_mount"]

# ---- the pack's numbers (base frame)
TYRE = {"d": 100.0, "w": 40.0, "mass_g": 75.0}          # owner: 100 mm; width and mass Assumption (hobby listings)
LIFT = TYRE["d"] / 2 - AXZ                              # 17.5: everything rises so the tyres stand on the ground
COL_OLD = SPEC["two_deck"]["column_length_mm"]
COL_NEW = 70.0                                          # owner: taller deck so the axle can rock under it
DZ_DECK = COL_NEW - COL_OLD                             # 30
Z_DECK_UNDER = G["zd"] + DZ_DECK                        # 86
CR = {"x0": AXX - 15.0, "x1": AXX + 15.0,               # cradle 30 mm wide (x), motor screws at +/-8.5 inside
      "z_bar": 46.0,                                    # top bar underside, 1 mm over the motors (45)
      "z_low": 18.0,                                    # side walls' lower edge
      "ear_hw": 8.0, "ear_top": 70.0}                   # ears at the centre (|y| <= 8, between the motor ends)
Z_PIV = CR["z_bar"] + T + RO + MIN_BEND + M6 / 2 + 0.3  # 62.5: hole edge 6 mm above the ear's bend tangent
WIN = {"x0": 58.0, "x1": 92.0, "y0": 16.0}              # plate windows: |y| >= 16, open to the side edges
EDGE = {"x0": AXX - 50.0 - 2.0, "hw": 74.0}            # plate and front flange narrowed to |y| <= 74 by the front
                                                        # tyres: the tyre's lower edge swings inward under the body
HANGER = {"hw": 26.0, "rear_x": 57.0, "front_x": 97.0, "holes_x": {"rear": 40.0, "front": 80.0},
          "holes_y": 20.0}                              # uprights' inner faces; foot bolts in deck grid holes
BUSH = {"od": 8.0, "id": 6.0, "len": 6.0, "mass_g": 2.0}   # flanged bronze 6 x 8 x 6 (Assumption)
STOPS_Y = 60.0                                          # stop bolts over the cradle bar at y = +/-60 (deck grid x 80)
COVER = {"hw": 72.0, "t": 1.0, "front_x": HX + 1.0, "rear_x": -HX, "above_parts_mm": 5.0}
FRONT = ("bracket_FL", "bracket_FR", "foot_FL", "foot_FR")      # replaced by the cradle
MOVING_BASE = ("motor_FL", "motor_FR", "motorscrew_FL", "motorscrew_FR")
WHEELS = ("wheel_FL", "wheel_FR", "wheel_RL", "wheel_RR")


def box(x0, y0, z0, dx, dy, dz):
    return Part.makeBox(dx, dy, dz, V(x0, y0, z0))


def cyl(p, d, r, h):
    return Part.makeCylinder(r, h, V(*p), V(*d))


def hex_prism(x, y, z0, h):
    r = SPEC["hardware"]["standoff_af"] / 2 / math.cos(math.pi / 6)
    return Part.Face(Part.makePolygon([V(x + r * math.cos(k * math.pi / 3), y + r * math.sin(k * math.pi / 3), z0)
                                       for k in range(7)])).extrude(V(0, 0, h))


# ---------------------------------------------------------------- new parts
def new_plate(base_plate):
    """The base bottom plate (with its flanges) with a window under each front motor."""
    cut = [box(WIN["x0"], s * WIN["y0"] if s > 0 else -HY - 1, G["z0"] - 1, WIN["x1"] - WIN["x0"],
               HY + 1 - WIN["y0"], T + 2) for s in (1, -1)]
    cut += [box(EDGE["x0"], EDGE["hw"] if s > 0 else -HY - 1, G["z0"] - 1, HX + 2 - EDGE["x0"], HY + 1 - EDGE["hw"],
                G["flange_top"] - G["z0"] + 2) for s in (1, -1)]
    return base_plate.cut(Part.makeCompound(cut))


def cradle():
    """Upside-down U across the robot: top bar over the motors, side walls with the bracket's motor holes, ears."""
    x0, x1, zb, zl = CR["x0"], CR["x1"], CR["z_bar"], CR["z_low"]
    wy = G["y_up_out"]
    bar = box(x0, -wy, zb, x1 - x0, 2 * wy, T)
    walls = [box(x0, s * wy - (T if s > 0 else 0), zl, x1 - x0, T, zb + T - zl) for s in (1, -1)]
    ears = [box(x, -CR["ear_hw"], zb + T, T, 2 * CR["ear_hw"], CR["ear_top"] - zb - T) for x in (x0, x1 - T)]
    c = bar.fuse(walls + ears).removeSplitter()
    holes = [cyl((x0 - 5, 0, Z_PIV), (1, 0, 0), BUSH["od"] / 2, x1 - x0 + 10)]
    for s in (1, -1):
        y = s * wy
        holes.append(cyl((AXX, y - 5 * s, AXZ), (0, s, 0), (MM["output_boss_diameter_mm"] + 2) / 2, 10))
        for du in (-MM["face_hole_spacing_mm"] / 2, MM["face_hole_spacing_mm"] / 2):
            holes.append(cyl((AXX + du, y - 5 * s, AXZ), (0, s, 0), M3 / 2, 10))
    for s in (1, -1):                                   # where the stop bolts land: a dimple-free flat bar
        pass
    return c.cut(Part.makeCompound(holes))


def hanger(which):
    """L bracket hanging from the deck: foot under the deck (2 M3 into the pack grid), upright with the pivot hole."""
    hw = HANGER["hw"]
    if which == "rear":
        xu = HANGER["rear_x"] - T                       # upright x0 (its inner face at rear_x faces the cradle)
        foot = box(HANGER["holes_x"]["rear"] - 8, -hw, Z_DECK_UNDER - T, xu + T - (HANGER["holes_x"]["rear"] - 8),
                   2 * hw, T)
    else:
        xu = HANGER["front_x"]
        foot = box(HANGER["holes_x"]["front"] - 8, -hw, Z_DECK_UNDER - T, xu + T - (HANGER["holes_x"]["front"] - 8),
                   2 * hw, T)
    z_bot = Z_PIV - 12.0
    up = box(xu, -hw, z_bot, T, 2 * hw, Z_DECK_UNDER - z_bot)
    h = foot.fuse(up).removeSplitter()
    hx = HANGER["holes_x"][which]
    cut = [cyl((hx, s * HANGER["holes_y"], Z_DECK_UNDER - T - 1), (0, 0, 1), M3 / 2, T + 2) for s in (1, -1)]
    cut.append(cyl((xu - 1, 0, Z_PIV), (1, 0, 0), M6 / 2, T + 2))
    return h.cut(Part.makeCompound(cut)), xu


def tyre(x, side):
    y0 = side * (G["y_up_out"] + MM["hub_gap_mm"])
    return cyl((x, y0, AXZ), (0, side, 0), TYRE["d"] / 2, TYRE["w"])


def cover(top_z):
    """1 mm steel: top, two sides and a front, open at the rear (cables, USB); narrower than the deck so the front
    tyres can lean in as the axle swings."""
    hw, t = COVER["hw"], COVER["t"]
    z0 = G["zd"] + DZ_DECK + T                          # on the deck
    top = box(COVER["rear_x"], -hw, top_z, COVER["front_x"] - COVER["rear_x"], 2 * hw, t)
    sides = [box(COVER["rear_x"], s * hw - (t if s > 0 else 0), z0, COVER["front_x"] - COVER["rear_x"], t,
                 top_z - z0) for s in (1, -1)]
    front = box(COVER["front_x"] - t, -hw, z0, t, 2 * hw, top_z - z0)
    return top.fuse(sides + [front]).removeSplitter()


# ---------------------------------------------------------------- checks
def overlaps(a_parts, b_parts, allow=()):
    clash = {}
    for n, a in a_parts.items():
        for m, b in b_parts.items():
            if n == m or (n, m) in allow or (m, n) in allow or not a.BoundBox.intersect(b.BoundBox):
                continue
            v = a.common(b).Volume
            if v > 1e-3:
                clash["/".join(sorted((n, m)))] = round(v, 3)
    return clash


def rolled(shapes, deg):
    out = {}
    for n, s in shapes.items():
        c = s.copy()
        c.rotate(V(0, 0, Z_PIV), V(1, 0, 0), deg)
        out[n] = c
    return out


def flat_cradle():
    """u along y (across the robot), v along x. Bar between the wall bends; walls unfold outward; ears unfold in x."""
    wy = G["y_up_out"]
    bar_half = wy - RO
    wall_flat = (CR["z_bar"] + T - CR["z_low"]) - RO
    u_end = bar_half + BA + wall_flat
    w = CR["x1"] - CR["x0"]
    ear_flat = (CR["ear_top"] - CR["z_bar"] - T) - (RO - T)
    pts = [(-u_end, -w / 2), (u_end, -w / 2), (u_end, w / 2), (CR["ear_hw"], w / 2), (CR["ear_hw"], w / 2 + BA + ear_flat),
           (-CR["ear_hw"], w / 2 + BA + ear_flat), (-CR["ear_hw"], w / 2), (-u_end, w / 2)]
    pts = pts[:6] + pts[6:]
    # rear ear on the other side
    pts = [(-u_end, -w / 2), (-CR["ear_hw"], -w / 2), (-CR["ear_hw"], -w / 2 - BA - ear_flat),
           (CR["ear_hw"], -w / 2 - BA - ear_flat), (CR["ear_hw"], -w / 2), (u_end, -w / 2), (u_end, w / 2),
           (CR["ear_hw"], w / 2), (CR["ear_hw"], w / 2 + BA + ear_flat), (-CR["ear_hw"], w / 2 + BA + ear_flat),
           (-CR["ear_hw"], w / 2), (-u_end, w / 2)]
    d = QP.Dxf()
    d.polygon(pts)
    holes = []
    for s in (1, -1):                                   # walls: motor boss and screws (u from the bar bend outward)
        u_axle = s * (bar_half + BA + (CR["z_bar"] + T - RO - AXZ))
        holes.append((u_axle, 0.0, MM["output_boss_diameter_mm"] + 2))
        for dv in (-MM["face_hole_spacing_mm"] / 2, MM["face_hole_spacing_mm"] / 2):
            holes.append((u_axle, dv, M3))
        v_ear = s * (w / 2 + BA + (Z_PIV - (CR["z_bar"] + T + RO - T)))
        holes.append((0.0, v_ear, BUSH["od"]))
    for u, v, dia in holes:
        d.circle((u, v), dia / 2)
    for s in (1, -1):
        for u in (bar_half, bar_half + BA):
            d.line((s * u, -w / 2), (s * u, w / 2), "BEND")
        for v in (w / 2, w / 2 + BA):
            d.line((-CR["ear_hw"], s * v), (CR["ear_hw"], s * v), "BEND")
    (OUT / "quote").mkdir(exist_ok=True)
    d.write(OUT / "quote" / "axle_cradle_flat.dxf")
    to_bend = []
    for u, v, dia in holes:
        r = dia / 2
        if abs(u) > bar_half:                           # on a wall
            to_bend.append(abs(u) - (bar_half + BA) - r)
        else:                                           # on an ear
            to_bend.append(abs(v) - (w / 2 + BA) - r)
    to_edge = [min(u_end - abs(u), (w / 2 if abs(u) > CR["ear_hw"] else w / 2 + BA + ear_flat) - abs(v)) - dia / 2
               for u, v, dia in holes]
    return {"flat_mm": [round(2 * u_end, 1), round(w + 2 * (BA + ear_flat), 1)], "holes": len(holes),
            "min_hole_to_bend_mm": round(min(to_bend), 2), "min_hole_to_edge_mm": round(min(to_edge), 2),
            "ok": min(to_bend) >= MIN_BEND - 1e-6 and min(to_edge) >= 2 * T}


def flat_hanger():
    """Same flat for both hangers: foot (u from its free end) then the upright."""
    hw = HANGER["hw"]
    foot_flat = 8.0 + (HANGER["rear_x"] - HANGER["holes_x"]["rear"]) - RO      # free end to the bend tangent
    up_flat = (Z_DECK_UNDER - (Z_PIV - 12.0)) - RO
    L = foot_flat + BA + up_flat
    d = QP.Dxf()
    d.polygon([(0, -hw), (L, -hw), (L, hw), (0, hw)])
    holes = [(8.0, s * HANGER["holes_y"], M3) for s in (1, -1)]
    holes.append((foot_flat + BA + (Z_DECK_UNDER - RO - Z_PIV), 0.0, M6))
    for u, v, dia in holes:
        d.circle((u, v), dia / 2)
    for u in (foot_flat, foot_flat + BA):
        d.line((u, -hw), (u, hw), "BEND")
    d.write(OUT / "quote" / "pivot_hanger_flat.dxf")
    to_bend = [(foot_flat - u - dia / 2) if u < foot_flat else (u - foot_flat - BA - dia / 2) for u, v, dia in holes]
    to_edge = [min(u, L - u, hw - abs(v)) - dia / 2 for u, v, dia in holes]
    return {"flat_mm": [round(L, 1), 2 * hw], "holes": len(holes), "per_pack": 2,
            "min_hole_to_bend_mm": round(min(to_bend), 2), "min_hole_to_edge_mm": round(min(to_edge), 2),
            "ok": min(to_bend) >= MIN_BEND - 1e-6 and min(to_edge) >= 2 * T}


def flat_cover(top_z):
    """Deck cover, 1 mm steel: the top panel with the two sides and the front folded down (the rear stays open).
    Inner radius 1 mm (Assumption: the shop's usual for 1 mm), K as the 2 mm parts; square corner reliefs. No holes:
    how it is held on is decided at the first build (manual chapter 7)."""
    t, ri = COVER["t"], 1.0
    ro = ri + t
    ba = math.pi / 2 * (ri + SPEC["sheet"]["k_factor"] * t)
    hw = COVER["hw"]
    z0 = G["zd"] + DZ_DECK + T
    height = top_z + t - z0                                        # outside height of the sides and the front
    top_u = (COVER["front_x"] - COVER["rear_x"]) - ro                # top panel: rear edge to the front bend tangent
    top_v = hw - ro
    side = height - ro
    pts = [(0, -top_v - ba - side), (top_u, -top_v - ba - side), (top_u, -top_v), (top_u + ba + side, -top_v),
           (top_u + ba + side, top_v), (top_u, top_v), (top_u, top_v + ba + side), (0, top_v + ba + side)]
    d = QP.Dxf()
    d.polygon(pts)
    for sgn in (1, -1):
        for v in (top_v, top_v + ba):
            d.line((0, sgn * v), (top_u, sgn * v), "BEND")
    for u in (top_u, top_u + ba):
        d.line((u, -top_v), (u, top_v), "BEND")
    d.write(OUT / "quote" / "deck_cover_flat.dxf")
    area = QP.polygon_area(pts)
    return {"thickness_mm": t, "bends": 3, "flat_mm": [round(top_u + ba + side, 1), round(2 * (top_v + ba + side), 1)],
            "bent_outside_mm": [round(COVER["front_x"] - COVER["rear_x"], 1), 2 * hw, round(height, 1)],
            "holes": 0, "flat_mass_g": round(area * t * STEEL, 1), "ok": side >= 4 * t}


def flat_plate():
    """The base plate's flat pattern with the two windows (open to the side edges); holes inside them dropped."""
    lay = QP.plate_layout(SPEC)
    u_end, hy = lay["u_end"], lay["v_end"]
    x0, x1, y0 = WIN["x0"], WIN["x1"], WIN["y0"]
    e0, ew = EDGE["x0"], EDGE["hw"]                     # narrowed front (the flange flat beyond the bend too)
    pts = [(-u_end, -hy), (e0, -hy), (e0, -ew), (x0, -ew), (x0, -y0), (x1, -y0), (x1, -ew), (u_end, -ew),
           (u_end, ew), (x1, ew), (x1, y0), (x0, y0), (x0, ew), (e0, ew), (e0, hy), (-u_end, hy)]
    d = QP.Dxf()
    d.polygon(pts)
    ff = [QP.flat_feature(f, SPEC) for f in FT.plate_features(SPEC)]
    keep = [f for f in ff if not (x0 - f["hu"] < f["u"] < x1 + f["hu"] and abs(f["v"]) > y0 - f["hv"])
            and not (f["u"] > e0 - f["hu"] and abs(f["v"]) > ew - f["hv"])]
    for f in keep:
        d.feature(f)
    for b in lay["bends"]:
        d.line(b["a"], b["b"], "BEND")
    d.write(OUT / "quote" / "offroad_plate_flat.dxf")
    def to_cut(f):                                      # distance from a hole's edge to a window or the narrowed edge
        r = max(f["hu"], f["hv"])
        dw = math.hypot(max(x0 - f["u"], 0, f["u"] - x1), max(y0 - abs(f["v"]), 0))
        de = math.hypot(max(e0 - f["u"], 0), max(ew - abs(f["v"]), 0)) if f["u"] < u_end else ew - abs(f["v"])
        return min(dw, de) - r
    gap = min(to_cut(f) for f in keep)
    area = QP.polygon_area(pts) - sum(QP.feature_area(f) for f in keep)
    return {"windows": [[x0, x1], [y0, hy]], "narrowed_front": [e0, ew], "holes_dropped": len(ff) - len(keep),
            "min_hole_to_window_mm": round(gap, 2),
            "flat_mass_g": round(area * T * STEEL, 1), "ok": gap >= 2 * T}


def main():
    doc = App.openDocument(str(OUT / "rover_base.FCStd"))
    base = {o.Name: o.Shape for o in doc.Objects if hasattr(o, "Shape") and not o.Shape.isNull()}
    App.closeDocument(doc.Name)
    c = {"frame": "robot frame, tyres on the ground (base frame + %.1f mm)" % LIFT, "lift_mm": LIFT}
    # 1. what leaves the base
    gone = {n for n in base if n.startswith(FRONT) or n.startswith(WHEELS) or n == "bottom_plate"
            or n.startswith("column_") and n.endswith("_standoff")}
    # 2. the deck and everything on it rise with the taller columns
    raised_names = {n for n, s in base.items() if n not in gone and s.BoundBox.ZMin >= G["zd"] - 0.6}
    static, raised = {}, {}
    for n, s in base.items():
        if n in gone or n.startswith(MOVING_BASE):
            continue
        if n in raised_names:
            m = s.copy()
            m.translate(V(0, 0, DZ_DECK))
            raised[n] = m
        else:
            static[n] = s
    for n, s in base.items():                            # 70 mm columns (hex, stud below the plate as before)
        if n.startswith("column_") and n.endswith("_standoff"):
            b = s.BoundBox
            x, y = (b.XMin + b.XMax) / 2, (b.YMin + b.YMax) / 2
            static[n] = hex_prism(x, y, G["zp"], COL_NEW).fuse(cyl((x, y, b.ZMin), (0, 0, 1), 1.5, G["zp"] - b.ZMin))
    static["offroad_plate"] = new_plate(base["bottom_plate"])
    for n in WHEELS:                                     # the rear tyres turn with the base, the front with the axle
        pass
    rear_tyres = {"tyre_RL": tyre(-AXX, 1), "tyre_RR": tyre(-AXX, -1)}
    static.update(rear_tyres)
    moving = {n: s for n, s in base.items() if n.startswith(MOVING_BASE)}
    moving["axle_cradle"] = cradle()
    moving["tyre_FL"], moving["tyre_FR"] = tyre(AXX, 1), tyre(AXX, -1)
    for n in ("rear", "front"):                         # flanged bushings face inward (toward the cradle's middle)
        x = CR["x0"] if n == "rear" else CR["x1"] - BUSH["len"]
        moving[f"bushing_{n}"] = cyl((x, 0, Z_PIV), (1, 0, 0), BUSH["od"] / 2, BUSH["len"]).cut(
            cyl((x - 10, 0, Z_PIV), (1, 0, 0), BUSH["id"] / 2, 30))
    new = {}
    new["hanger_rear"], xr = hanger("rear")
    new["hanger_front"], xf = hanger("front")
    x_bolt0, x_bolt1 = xr - 4.0, xf + T + 6.0          # nut behind the rear hanger, head in front of the front one
    new["pivot_bolt"] = cyl((x_bolt0, 0, Z_PIV), (1, 0, 0), 3.0, x_bolt1 - x_bolt0)
    for nm, (a, b) in {"spacer_rear": (xr + T, CR["x0"]), "spacer_front": (CR["x1"], xf)}.items():
        if b - a > 0.3:
            new[nm] = cyl((a + 0.1, 0, Z_PIV), (1, 0, 0), 5.0, b - a - 0.2).cut(
                cyl((a - 1, 0, Z_PIV), (1, 0, 0), 3.2, b - a + 2))
    # 3. the cover, just above the tallest part on the deck
    top_parts = max(s.BoundBox.ZMax for s in raised.values() if abs(s.BoundBox.YMax) < 90)
    cover_top = top_parts + COVER["above_parts_mm"]
    new["deck_cover"] = cover(cover_top)
    fixed = {**static, **raised, **new}
    # 4. stops: the largest clash-free swing (1 deg steps), then the stop bolts 1 deg inside it
    allow = {("pivot_bolt", "bushing_rear"), ("pivot_bolt", "bushing_front"), ("pivot_bolt", "spacer_rear"),
             ("pivot_bolt", "spacer_front"), ("pivot_bolt", "hanger_rear"), ("pivot_bolt", "hanger_front")}
    inside = {(f"motor_{s}", f"motorscrew_{s}_{ab}_bolt") for s in ("FL", "FR") for ab in "ab"}
    inside |= {("axle_cradle", "bushing_rear"), ("axle_cradle", "bushing_front"), ("motor_FL_shaft", "tyre_FL"),
               ("motor_FR_shaft", "tyre_FR")}                # the shaft sits in the tyre's hub
    inside |= {(f"axle_cradle", f"motorscrew_{s}_{ab}_bolt") for s in ("FL", "FR") for ab in "ab"}
    c["overlaps_at_rest_mm3"] = overlaps(moving, fixed, allow)
    c["overlaps_new_parts_mm3"] = overlaps(new, {**static, **raised}, allow)
    c["overlaps_within_axle_mm3"] = overlaps(moving, moving, inside)
    free = 0
    first_clash = None
    for deg in range(1, 21):
        t1, t2 = rolled(moving, deg), rolled(moving, -deg)
        cl = {**overlaps(t1, fixed, allow), **overlaps(t2, fixed, allow)}
        if cl:
            first_clash = {"deg": deg, "clashes": cl}
            break
        free = deg
    stop = min(15, free - 1)
    c["swing"] = {"largest_clash_free_deg": free, "first_clash": first_clash, "stop_deg": stop,
                  "front_wheel_travel_mm": round((G["y_up_out"] + MM["hub_gap_mm"] + TYRE["w"] / 2) * math.sin(math.radians(stop)), 1),
                  "_note": "Tested every 1 deg both ways against everything that does not rock."}
    # stop bolts: tip where the cradle bar top meets them at the stop angle
    bar_top = CR["z_bar"] + T
    z_hit = Z_PIV + STOPS_Y * math.sin(math.radians(stop)) + (bar_top - Z_PIV) * math.cos(math.radians(stop))
    for s, n in ((1, "L"), (-1, "R")):
        new[f"stop_bolt_{n}"] = cyl((80.0, s * STOPS_Y, z_hit + 0.5), (0, 0, 1), 1.5, Z_DECK_UNDER + T + 2 - z_hit)
    c["stop_bolts"] = {"x_mm": 80.0, "y_mm": STOPS_Y, "tip_z_base_mm": round(z_hit, 1),
                       "below_deck_mm": round(Z_DECK_UNDER - z_hit, 1)}
    at_rest_stop = overlaps(moving, {k: v for k, v in new.items() if k.startswith("stop_bolt")})
    c["stop_bolts_clear_at_rest"] = not at_rest_stop
    # 5. clearances and geometry (robot frame: + LIFT)
    low_fixed = min(s.BoundBox.ZMin for n, s in fixed.items() if not n.startswith("tyre"))
    low_moving = min(s.BoundBox.ZMin for n, s in moving.items() if not n.startswith("tyre"))
    c["ground_clearance_mm"] = {"lowest_body_part": round(low_fixed + LIFT, 1), "lowest_axle_part": round(low_moving + LIFT, 1),
                                "plate_underside": round(G["z0"] + LIFT, 1)}
    c["pivot_z_mm"] = round(Z_PIV + LIFT, 1)
    c["pivot_above_axle_mm"] = round(Z_PIV - AXZ, 1)
    c["deck_cover_top_mm"] = round(cover_top + COVER["t"] + LIFT, 1)
    c["width_mm"] = round(2 * (G["y_up_out"] + MM["hub_gap_mm"] + TYRE["w"]), 1)
    c["length_mm"] = round(max(AXX + TYRE["d"] / 2, HX + 1) - min(-AXX - TYRE["d"] / 2, -HX), 1)
    c["windows_clear_holder_mm"] = round(WIN["x0"] - base["control_holder"].BoundBox.XMax, 1)
    c["hanger_above_holder_mm"] = round((Z_PIV - 12.0) - base["control_holder"].BoundBox.ZMax, 1)
    c["flats"] = {"axle_cradle": flat_cradle(), "pivot_hanger": flat_hanger(), "offroad_plate": flat_plate(),
                  "deck_cover": flat_cover(cover_top)}
    # 6. masses and the centre of mass (robot frame)
    rho = {"steel": STEEL, "brass": BRASS}
    cad_checks = json.loads((OUT / "rover_checks.json").read_text(encoding="utf-8"))
    base_g, (bx, by, bz) = cad_checks["mass_g"]["robot_cad"], cad_checks["com_mm"]

    def com(sh):
        return sh.Solids[0].CenterOfMass if len(sh.Solids) == 1 else sh.BoundBox.Center

    pts = [(base_g, bx, bz)]
    old = {"bottom_plate": cad_checks["mass_g"]["plate"]}
    for n in ("bracket_FL", "bracket_FR"):
        old[n] = cad_checks["mass_g"]["bracket_each"]
    for n, m in old.items():
        p = com(base[n])
        pts.append((-m, p.x, p.z))
    for n in WHEELS:
        p = com(base[n])
        pts.append((-SPEC["drive"]["wheel_mass_g"], p.x, p.z))
    deck_side = cad_checks["mass_g"]["deck"] + SPEC["electronics"].get("mass_g", 150.0)
    pts.append((-deck_side, 0.0, G["zd"] + 5))           # the deck and what it carries move up 30 mm
    pts.append((deck_side, 0.0, G["zd"] + 5 + DZ_DECK))
    adds = {"offroad_plate": static["offroad_plate"].Volume * STEEL, "axle_cradle": moving["axle_cradle"].Volume * STEEL,
            "hanger_rear": new["hanger_rear"].Volume * STEEL, "hanger_front": new["hanger_front"].Volume * STEEL,
            "deck_cover": new["deck_cover"].Volume * STEEL, "pivot_bolt": new["pivot_bolt"].Volume * STEEL,
            "columns_extra": 6 * DZ_DECK * 3 * math.sqrt(3) / 2 * (SPEC["hardware"]["standoff_af"] / math.sqrt(3)) ** 2 * BRASS,
            "bushings": 2 * BUSH["mass_g"]}
    places = {"offroad_plate": static["offroad_plate"], "axle_cradle": moving["axle_cradle"],
              "hanger_rear": new["hanger_rear"], "hanger_front": new["hanger_front"], "deck_cover": new["deck_cover"],
              "pivot_bolt": new["pivot_bolt"], "bushings": new["pivot_bolt"]}
    for n, m in adds.items():
        if n == "columns_extra":
            pts.append((m, 0.0, G["zd"]))
        else:
            p = com(places[n])
            pts.append((m, p.x, p.z))
    for n in ("tyre_FL", "tyre_FR"):
        pts.append((TYRE["mass_g"], AXX, AXZ))
    for n in ("tyre_RL", "tyre_RR"):
        pts.append((TYRE["mass_g"], -AXX, AXZ))
    m = sum(p[0] for p in pts)
    c["mass_g"] = {k: round(v, 1) for k, v in adds.items()}
    c["mass_g"]["tyres_4"] = 4 * TYRE["mass_g"]
    c["mass_g"]["total"] = round(m, 1)
    c["com_mm"] = [round(sum(p[0] * p[1] for p in pts) / m, 1), round(by, 1), round(sum(p[0] * p[2] for p in pts) / m + LIFT, 1)]
    c["_mass_note"] = ("Base robot from rover_checks.json; the old plate, front brackets and wheels out; the deck and "
                       "its electronics (spec mass, Assumption) 30 mm higher; new steel parts from the CAD volume; "
                       "tyres Assumption 75 g each.")
    c["all_pass"] = (not c["overlaps_at_rest_mm3"] and not c["overlaps_new_parts_mm3"]
                     and not c["overlaps_within_axle_mm3"] and stop >= 8 and c["stop_bolts_clear_at_rest"]
                     and c["windows_clear_holder_mm"] >= 2.0 and c["hanger_above_holder_mm"] >= 2.0
                     and c["ground_clearance_mm"]["lowest_body_part"] >= 20.0
                     and all(f["ok"] for f in c["flats"].values()))
    # 7. write everything, lifted onto the tyres
    parts = {**static, **raised, **new, **moving}
    out = App.newDocument("offroad")
    for n, s in parts.items():
        sh = s.copy()
        sh.translate(V(0, 0, LIFT))
        out.addObject("Part::Feature", n).Shape = sh
    out.recompute()
    out.saveAs(str(OUT / "offroad.FCStd"))
    pack = [s.copy() for n, s in {**new, **moving, "offroad_plate": static["offroad_plate"], **rear_tyres}.items()
            if not n.startswith(MOVING_BASE)]
    for s in pack:
        s.translate(V(0, 0, LIFT))
    Part.makeCompound(pack).exportStep(str(OUT / "offroad.step"))
    kinds = {"offroad_plate": "Off-road bottom plate", "axle_cradle": "Axle cradle", "hanger_rear": "Pivot hanger",
             "hanger_front": "Pivot hanger", "pivot_bolt": "M6 pivot bolt", "deck_cover": "Deck cover",
             "bushing_rear": "Flanged bushing 6 x 8 x 6", "bushing_front": "Flanged bushing 6 x 8 x 6",
             "spacer_rear": "M6 spacer", "spacer_front": "M6 spacer", "stop_bolt_L": "M3 stop bolt",
             "stop_bolt_R": "M3 stop bolt", "tyre_FL": "100 mm tyre", "tyre_FR": "100 mm tyre",
             "tyre_RL": "100 mm tyre", "tyre_RR": "100 mm tyre"}
    # Every part, for render_steps.py: the base's parts keep their stage (drawn faded); the pack's parts are stage 9;
    # the raised deck and everything on it stage 10 (hidden in the axle picture); the cover stage 11.
    base_map = json.loads((OUT / "parts_map.json").read_text(encoding="utf-8"))
    pmap = {}
    for n in parts:
        if n == "deck_cover":
            pmap[n] = {"stage": 11, "kind": kinds[n], "joint": None}
        elif n in kinds:
            pmap[n] = {"stage": 9, "kind": kinds[n], "joint": None}
        elif n in raised:
            pmap[n] = {**base_map.get(n, {"kind": "M3", "joint": None}), "stage": 10}
        elif n.startswith("column_") and n.endswith("_standoff"):
            pmap[n] = {"stage": 9, "kind": "M3 brass standoff 70 mm", "joint": None}
        else:
            pmap[n] = base_map.get(n, {"stage": 8, "kind": "M3", "joint": None})
    (OUT / "offroad_parts_map.json").write_text(json.dumps(pmap, indent=0), encoding="utf-8")
    (OUT / "offroad_checks.json").write_text(json.dumps(c, indent=1), encoding="utf-8")
    print(json.dumps(c, indent=1))


main()
