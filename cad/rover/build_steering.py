"""Steered rear bogie for the forklift setup (CP-S2, D-024): the 2 rear motors and wheels move from the bottom plate
onto a bogie that turns +/-90 deg on a lazy-susan bearing under a bent 2 mm steel arm on the rear flange's pack grid.

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/build_steering.py
Reads rover.json, features.py and out/forklift.FCStd (base + forklift pack). Writes cad/rover/out/:
    steering.FCStd / steering.step       the forklift setup with the bogie (rear motors moved, bogie straight)
    steering_checks.json                 grid match, overlaps, swing clearance every 5 deg, cable path, hole rules,
                                         ground clearance, wheelbase and length, masses
    quote/steer_arm_flat.dxf, quote/bogie_plate_flat.dxf   flat patterns (layers CUT and BEND)
    steering_parts_map.json              stage/kind of every part (render_steps.py draws the picture)
Stack, bottom up: the 2 existing motor brackets turned upside down (axle stays at 32.5 mm) hang on 4 x M3 x 10 mm
standoffs under the bogie plate (z 59-61); the lazy susan's lower plate bolts to it, its upper plate to the arm
(z 69-71). The servo (MG996R class) stands on 4 x 8 mm standoffs on the arm with its spline through a 16 mm hole;
its round horn, under the arm, bolts to the bogie plate on 2 x 3 mm spacers. Bought-part sizes (servo, horn, lazy
susan, PCA9685 and LM2596 boards) are Assumptions from typical listings: measure before ordering the steel.
Concept CAD: bends are modelled square (the flat patterns use the real bend allowance).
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
HX, AXZ, AXX = G["hx"], G["axle_z"], G["axle_x"]
STEEL = SPEC["materials"][SPEC["body"]["material"]]["density_g_cm3"] / 1000.0
BA = QP.bend_allowance(SPEC)
M3 = 3.2
BR = SPEC["two_deck"]["bracket"]
MIN_BEND = SPEC["sheet"]["min_hole_to_bend_mm"]

# ---- layout (robot mm). Kingpin: the wheels' outer corners (117.6 mm out) clear the arm's tab by 5 mm at any angle.
WHEEL_R, WHEEL_W = SPEC["drive"]["wheel_diameter_mm"] / 2, SPEC["drive"]["wheel_width_mm"]
Y_WHEEL_OUT = G["y_up_out"] + SPEC["motor_mount"]["hub_gap_mm"] + WHEEL_W        # 113
SWING_R = math.hypot(Y_WHEEL_OUT, WHEEL_R)
TAB_X0 = -HX - T                                                                 # tab outer face (arm's front)
KX = TAB_X0 - SWING_R - 5.0
KX = math.floor(KX)                                                              # -240
DX = KX - (-AXX)                                                                 # rear axle moves by this

STANDOFF_BR = 10.0                     # bracket foot to bogie plate
Z_FOOT = 2 * AXZ - G["zp"]             # foot's mounting face after turning the bracket over (49)
Z_PLATE = Z_FOOT + STANDOFF_BR         # bogie plate underside (59)
LS = {"size": 102.0, "h": 8.0, "plate_t": 1.5, "open_d": 60.0, "holes": 43.0, "race_r": (40.0, 48.0),
      "mass_g": 95.0}                  # 4 in lazy-susan bearing (Assumption: typical listing; measure it)
Z_ARM = Z_PLATE + T + LS["h"]          # arm underside (69)
PLATE = {"x": 52.0, "y": 84.0}         # bogie plate half sizes (around the kingpin)
ARM_W, ARM_FL = 110.0, 12.0            # arm top width, side flange height (bent up)
TAB_W, TAB_Z0 = 52.0, 20.0             # tab width (clear of both switches at y -/+30.5, D-025), tab bottom
TAB_BOLTS = [(y, z) for y in (-20.0, 20.0) for z in (28.0, 46.0)]                # rear flange pack grid holes
ARM_END = KX - LS["size"] / 2 - 4.0
FLANGE_X0 = TAB_X0 - 8.0               # side flanges start behind the tab bend (relief)
SERVO = {"L": 40.7, "W": 19.7, "H": 36.9, "off": 10.0, "holes": (24.75, 5.0), "tab": (54.0, 2.5),
         "face_to_tab": 7.5, "spline_d": 6.0, "boss_d": 13.0, "mass_g": 55.0}    # MG996R class (Assumption)
SERVO_STANDOFF = 8.0
HORN = {"d": 25.0, "t": 2.5, "hub_d": 10.0, "holes_r": 10.0, "spacer": 3.0, "mass_g": 4.0}   # round horn (Assumption)
CABLE_HOLE = {"arm": (22.0, 16.0), "plate": (22.0, 16.0)}   # (offset toward the body, d): a JST-XH 4P (12.4 mm) passes
BOARDS = {"pca9685": {"c": (-160.0, 25.0), "size": (62.5, 25.4), "holes": (28.0, 9.5), "h": 10.0, "mass_g": 9.0},
          "servo_6v": {"c": (-160.0, -25.0), "size": (43.0, 21.0), "holes": (15.0, 7.5), "h": 13.0, "mass_g": 12.0}}
BOARD_STANDOFF = 6.0
REAR = ("bracket_RL", "bracket_RR", "motor_RL", "motor_RR", "wheel_RL", "wheel_RR", "foot_RL", "foot_RR",
        "motorscrew_RL", "motorscrew_RR")


def box(x0, y0, z0, dx, dy, dz):
    return Part.makeBox(dx, dy, dz, V(x0, y0, z0))


def cyl_z(x, y, z0, r, h):
    return Part.makeCylinder(r, h, V(x, y, z0), V(0, 0, 1))


def standoff(x, y, z0, h):
    """M3 brass standoff, 5 mm across flats, from z0 up by h."""
    r = SPEC["hardware"]["standoff_af"] / 2 / math.cos(math.pi / 6)
    return Part.Face(Part.makePolygon([V(x + r * math.cos(k * math.pi / 3), y + r * math.sin(k * math.pi / 3), z0)
                                       for k in range(7)])).extrude(V(0, 0, h))


# ---------------------------------------------------------------- parts
def arm():
    """Tab on the rear flange, top plate over the bearing, side flanges bent up."""
    top = box(ARM_END, -ARM_W / 2, Z_ARM, TAB_X0 - ARM_END, ARM_W, T)
    tab = box(TAB_X0, -TAB_W / 2, TAB_Z0, T, TAB_W, Z_ARM + T - TAB_Z0)
    fl = [box(ARM_END, s * ARM_W / 2 - (T if s > 0 else 0), Z_ARM + T, FLANGE_X0 - ARM_END, T, ARM_FL)
          for s in (1, -1)]
    a = top.fuse([tab] + fl).removeSplitter()
    cut = [Part.makeCylinder(M3 / 2, 10, V(TAB_X0 - 4, y, z), V(1, 0, 0)) for y, z in TAB_BOLTS]
    for hx, hy in arm_holes():
        cut.append(cyl_z(hx, hy, Z_ARM - 1, M3 / 2, T + 2))
    cut.append(cyl_z(KX, 0, Z_ARM - 1, 8.0, T + 2))                                   # servo spline
    ox, d = CABLE_HOLE["arm"]
    cut.append(cyl_z(KX + ox, 0, Z_ARM - 1, d / 2, T + 2))
    return a.cut(Part.makeCompound(cut))


def arm_holes():
    """M3 holes in the arm's top plate: bearing, servo standoffs, board standoffs."""
    h = [(KX + sx * LS["holes"], sy * LS["holes"]) for sx in (1, -1) for sy in (1, -1)]
    yc = SERVO["off"]                                                                # servo body centre (y)
    h += [(KX + sx * SERVO["holes"][1], yc + sy * SERVO["holes"][0]) for sx in (1, -1) for sy in (1, -1)]
    for b in BOARDS.values():
        (cx, cy), (hx, hy) = b["c"], b["holes"]
        h += [(cx + sx * hx, cy + sy * hy) for sx in (1, -1) for sy in (1, -1)]
    return h


def plate_holes():
    """M3 holes in the bogie plate, local to the kingpin: bracket standoffs, bearing, horn spacers."""
    yb = G["y_up_out"] - BR["foot_bolt_w_mm"]
    h = [(sx * BR["foot_bolt_dx_mm"], sy * yb) for sx in (1, -1) for sy in (1, -1)]
    h += [(sx * LS["holes"], sy * LS["holes"]) for sx in (1, -1) for sy in (1, -1)]
    h += [(0.0, sy * HORN["holes_r"]) for sy in (1, -1)]
    return h


def bogie_plate():
    p = box(KX - PLATE["x"], -PLATE["y"], Z_PLATE, 2 * PLATE["x"], 2 * PLATE["y"], T)
    cut = [cyl_z(KX + x, y, Z_PLATE - 1, M3 / 2, T + 2) for x, y in plate_holes()]
    cut.append(cyl_z(KX, 0, Z_PLATE - 1, 3.0, T + 2))                                  # horn screw access
    ox, d = CABLE_HOLE["plate"]
    cut.append(cyl_z(KX + ox, 0, Z_PLATE - 1, d / 2, T + 2))
    return p.cut(Part.makeCompound(cut))


def lazy_susan():
    s, pt = LS["size"], LS["plate_t"]
    hole = cyl_z(KX, 0, Z_PLATE, LS["open_d"] / 2, 20)
    holes = [cyl_z(KX + sx * LS["holes"], sy * LS["holes"], Z_PLATE, 2.2, 20) for sx in (1, -1) for sy in (1, -1)]
    low = box(KX - s / 2, -s / 2, Z_PLATE + T, s, s, pt).cut(hole).cut(Part.makeCompound(holes))
    up = box(KX - s / 2, -s / 2, Z_ARM - pt, s, s, pt).cut(hole).cut(Part.makeCompound(holes))
    r0, r1 = LS["race_r"]
    race = cyl_z(KX, 0, Z_PLATE + T + pt, r1, LS["h"] - 2 * pt).cut(cyl_z(KX, 0, Z_PLATE, r0, 20))
    return low, up.fuse(race)


def servo():
    """Upside down: spline face at the bottom, 0.5 mm above the arm (on 8 mm standoffs + washer)."""
    z_face = Z_ARM + T + 0.5 + SERVO_STANDOFF - SERVO["face_to_tab"]
    yc = SERVO["off"]
    body = box(KX - SERVO["W"] / 2, yc - SERVO["L"] / 2, z_face, SERVO["W"], SERVO["L"], SERVO["H"])
    tab = box(KX - SERVO["W"] / 2, yc - SERVO["tab"][0] / 2, z_face + SERVO["face_to_tab"], SERVO["W"],
              SERVO["tab"][0], SERVO["tab"][1])
    boss = cyl_z(KX, 0, z_face - 1.5, SERVO["boss_d"] / 2, 1.5)
    spline = cyl_z(KX, 0, z_face - 5.9, SERVO["spline_d"] / 2, 4.4)
    s = body.fuse([tab, boss, spline]).removeSplitter()
    holes = [cyl_z(KX + sx * SERVO["holes"][1], yc + sy * SERVO["holes"][0], z_face, M3 / 2, 20)
             for sx in (1, -1) for sy in (1, -1)]
    stand = [standoff(KX + sx * SERVO["holes"][1], yc + sy * SERVO["holes"][0], Z_ARM + T, SERVO_STANDOFF)
             for sx in (1, -1) for sy in (1, -1)]
    return s.cut(Part.makeCompound(holes)), stand, z_face


def horn(z_face):
    z0 = Z_PLATE + T + HORN["spacer"]
    disc = cyl_z(KX, 0, z0, HORN["d"] / 2, HORN["t"])
    hub = cyl_z(KX, 0, z0 + HORN["t"], HORN["hub_d"] / 2, z_face - 1.5 - (z0 + HORN["t"]))
    h = disc.fuse(hub).removeSplitter().cut(cyl_z(KX, 0, z0 - 1, SERVO["spline_d"] / 2 + 0.05, 30))
    h = h.cut(Part.makeCompound([cyl_z(KX, sy * HORN["holes_r"], z0 - 1, 1.0, 5) for sy in (1, -1)]))
    spacers = [standoff(KX, sy * HORN["holes_r"], Z_PLATE + T, HORN["spacer"]) for sy in (1, -1)]
    return h, spacers


def boards():
    out = {}
    for name, b in BOARDS.items():
        (cx, cy), (lx, ly) = b["c"], b["size"]
        z0 = Z_ARM + T + BOARD_STANDOFF
        pcb = box(cx - lx / 2, cy - ly / 2, z0, lx, ly, 1.6)
        top = box(cx - lx / 2 + 4, cy - ly / 2 + 2, z0 + 1.6, lx - 8, ly - 4, b["h"] - 1.6)
        out[name] = pcb.fuse(top)
        out[name + "_standoffs"] = Part.makeCompound(
            [standoff(cx + sx * b["holes"][0], cy + sy * b["holes"][1], Z_ARM + T, BOARD_STANDOFF)
             for sx in (1, -1) for sy in (1, -1)])
    return out


def moved_rear(base):
    """The base's rear brackets, motors, shafts, wheels and motor screws, turned over about the axle and moved
    back to the kingpin. Foot bolts are replaced by standoffs and bolts."""
    moved = {}
    for n, s in base.items():
        if not n.startswith(REAR) or n.startswith(("foot_RL", "foot_RR")):
            continue
        m = s.mirror(V(0, 0, AXZ), V(0, 0, 1))
        m.translate(V(DX, 0, 0))
        moved["bogie_" + n] = m
    yb = G["y_up_out"] - BR["foot_bolt_w_mm"]
    for sy, side in ((1, "L"), (-1, "R")):
        for sx, ab in ((-1, "a"), (1, "b")):
            x, y = KX + sx * BR["foot_bolt_dx_mm"], sy * yb
            moved[f"bogie_standoff_{side}{ab}"] = standoff(x, y, Z_FOOT, STANDOFF_BR)
            moved[f"bogie_footbolt_{side}{ab}"] = cyl_z(x, y, Z_FOOT - T - 2.0, 3.0, 2.0).fuse(
                cyl_z(x, y, Z_FOOT - T, 1.5, T + 5.0))                                    # head under the foot
            moved[f"bogie_platebolt_{side}{ab}"] = cyl_z(x, y, Z_PLATE + T, 3.0, 2.0).fuse(
                cyl_z(x, y, Z_PLATE - 5.0, 1.5, T + 5.0))                                 # head on the plate
    return moved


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


def turned(shapes, deg):
    out = {}
    for n, s in shapes.items():
        c = s.copy()
        c.rotate(V(KX, 0, 0), V(0, 0, 1), deg)
        out[n] = c
    return out


def flat_arm():
    """Arm flat: u from the tab's free edge (tab unfolds forward), v across. Side flanges unfold outward."""
    tab_flat = (Z_ARM + T - RO) - TAB_Z0                    # tab: bottom edge to the bend tangent
    top_flat = (TAB_X0 - ARM_END) - RO                       # top plate: bend tangent to the rear edge
    u_bend0, u_bend1 = tab_flat, tab_flat + BA
    u0 = u_bend1                                             # top plate starts here (at x = TAB_X0 - RO)

    def u_of(x):                                             # top plate x -> u
        return u0 + (TAB_X0 - RO - x)
    L = u0 + top_flat
    fl_flat = ARM_FL - RO
    w_out = ARM_W / 2 - RO + BA + fl_flat                    # side flange outer edge (from the centre line)
    uf0 = u_of(FLANGE_X0)
    pts = [(0, -TAB_W / 2), (u_bend1, -TAB_W / 2), (u_bend1, -(ARM_W / 2 - RO)), (uf0, -(ARM_W / 2 - RO)),
           (uf0, -w_out), (L, -w_out), (L, w_out), (uf0, w_out), (uf0, ARM_W / 2 - RO), (u_bend1, ARM_W / 2 - RO),
           (u_bend1, TAB_W / 2), (0, TAB_W / 2)]
    d = QP.Dxf()
    d.polygon(pts)
    holes = [(tab_flat - (Z_ARM + T - RO - z), y, M3) for y, z in TAB_BOLTS]
    holes += [(u_of(x), y, M3) for x, y in arm_holes()]
    holes += [(u_of(KX), 0.0, 16.0), (u_of(KX + CABLE_HOLE["arm"][0]), 0.0, CABLE_HOLE["arm"][1])]
    for u, v, dia in holes:
        d.circle((u, v), dia / 2)
    bends_u = [u_bend0, u_bend1]
    for u in bends_u:
        d.line((u, -TAB_W / 2), (u, TAB_W / 2), "BEND")
    bends_v = [ARM_W / 2 - RO, ARM_W / 2 - RO + BA]
    for s in (1, -1):
        for v in bends_v:
            d.line((uf0, s * v), (L, s * v), "BEND")
    (OUT / "quote").mkdir(exist_ok=True)
    d.write(OUT / "quote" / "steer_arm_flat.dxf")
    to_bend, to_edge = [], []
    for u, v, dia in holes:
        r = dia / 2
        if u < u_bend0:                                      # on the tab
            to_bend.append(u_bend0 - u - r)
            to_edge.append(min(u, TAB_W / 2 - abs(v)) - r)
        else:
            to_bend.append(min(u - u_bend1, ARM_W / 2 - RO - abs(v)) - r)
            to_edge.append(L - u - r)
    area = Part.Face(Part.makePolygon([V(u, v, 0) for u, v in pts] + [V(*pts[0], 0)])).Area
    area -= sum(math.pi * (dia / 2) ** 2 for _, _, dia in holes)
    return {"flat_mm": [round(L, 1), round(2 * w_out, 1)], "holes": len(holes),
            "min_hole_to_bend_mm": round(min(to_bend), 2), "min_hole_to_edge_mm": round(min(to_edge), 2),
            "flat_mass_g": round(area * T * STEEL, 1),
            "ok": min(to_bend) >= MIN_BEND and min(to_edge) >= 2 * T}


def flat_plate():
    d = QP.Dxf()
    pts = [(-PLATE["x"], -PLATE["y"]), (PLATE["x"], -PLATE["y"]), (PLATE["x"], PLATE["y"]), (-PLATE["x"], PLATE["y"])]
    d.polygon(pts)
    holes = [(x, y, M3) for x, y in plate_holes()] + [(0.0, 0.0, 6.0), (CABLE_HOLE["plate"][0], 0.0,
                                                                         CABLE_HOLE["plate"][1])]
    for x, y, dia in holes:
        d.circle((x, y), dia / 2)
    d.write(OUT / "quote" / "bogie_plate_flat.dxf")
    edge = min(min(PLATE["x"] - abs(x), PLATE["y"] - abs(y)) - dia / 2 for x, y, dia in holes)
    web = min(math.hypot(a[0] - b[0], a[1] - b[1]) - (a[2] + b[2]) / 2 for i, a in enumerate(holes)
              for b in holes[i + 1:])
    return {"flat_mm": [2 * PLATE["x"], 2 * PLATE["y"]], "holes": len(holes), "min_hole_to_edge_mm": round(edge, 2),
            "min_web_between_holes_mm": round(web, 2), "ok": edge >= 2 * T and web >= 2 * T}


def main():
    doc = App.openDocument(str(OUT / "forklift.FCStd"))
    allp = {o.Name: o.Shape for o in doc.Objects if hasattr(o, "Shape") and not o.Shape.isNull()}
    App.closeDocument(doc.Name)
    static = {n: s for n, s in allp.items() if not n.startswith(REAR)}
    moving = moved_rear(allp)
    low, up = lazy_susan()
    moving["bogie_plate"] = bogie_plate()
    moving["bearing_lower"] = low
    sv, sv_stand, z_face = servo()
    h, spacers = horn(z_face)
    moving["servo_horn"] = h
    for i, s in enumerate(spacers):
        moving[f"horn_spacer_{i}"] = s
    new_static = {"steer_arm": arm(), "bearing_upper": up, "steer_servo": sv}
    for i, s in enumerate(sv_stand):
        new_static[f"servo_standoff_{i}"] = s
    new_static.update(boards())
    # arm bolts: head on the tab, nut inside the rear flange
    for i, (y, z) in enumerate(TAB_BOLTS):
        new_static[f"arm_bolt_{i}"] = Part.makeCylinder(3.0, 2.0, V(TAB_X0 - 2.0, y, z), V(1, 0, 0)).fuse(
            Part.makeCylinder(1.5, 10.0, V(TAB_X0, y, z), V(1, 0, 0))).fuse(
            Part.makeCylinder(3.2, 2.4, V(-HX + T, y, z), V(1, 0, 0)))
    c = {"kingpin_x_mm": KX, "rear_axle_moved_mm": DX, "swing_radius_mm": round(SWING_R, 1)}
    grid = {(f["y"], f["z"]) for f in FT.plate_features(SPEC) if f["face"] == "flange_R" and f["what"] == "pack grid M3"}
    c["tab_bolts_on_flange_grid"] = all(b in grid for b in TAB_BOLTS)
    sws = [f for f in FT.plate_features(SPEC) if f["what"] in ("motor switch", "control switch")]   # D-025: two
    c["tab_clear_of_switch_mm"] = round(min(abs(sw["y"]) - sw["w"] / 2 - TAB_W / 2 for sw in sws), 1)
    fixed = {**static, **new_static}
    allow = {("bearing_lower", "bearing_upper")}
    c["overlaps_straight_mm3"] = overlaps(moving, fixed, allow)
    c["overlaps_new_static_mm3"] = overlaps(new_static, fixed)
    # screws thread into the motors' faces and into the standoffs: meant to overlap (as in the base CAD)
    inside = {(f"bogie_motor_{s}", f"bogie_motorscrew_{s}_{ab}_bolt") for s in ("RL", "RR") for ab in "ab"}
    inside |= {(f"bogie_{b}bolt_{s}{ab}", f"bogie_standoff_{s}{ab}") for b in ("foot", "plate") for s in "LR"
               for ab in "ab"}
    c["overlaps_within_bogie_mm3"] = overlaps(moving, moving, inside)
    # swing: every 5 deg from -90 to +90, the bogie against everything that does not turn
    body = {n: fixed[n] for n in ("bottom_plate", "top_deck", "steer_arm")}
    big = {n: s for n, s in moving.items() if n.startswith(("bogie_wheel", "bogie_motor", "bogie_bracket", "bogie_plate"))}
    swing, worst = {}, (1e9, None)
    for deg in range(-90, 95, 5):
        t = turned(moving, deg)
        cl = overlaps(t, fixed, allow)
        if cl:
            swing[str(deg)] = cl
        if deg % 15 == 0:
            tb = {n: t[n] for n in big}
            g = min(a.distToShape(b)[0] for a in tb.values() for b in body.values())
            if g < worst[0]:
                worst = (g, deg)
    c["swing_clashes"] = swing
    c["swing_min_gap_to_body_and_arm_mm"] = round(worst[0], 1)
    c["swing_min_gap_angle_deg"] = worst[1]
    wheel_top = max(s.BoundBox.ZMax for n, s in moving.items() if n.startswith("bogie_wheel"))
    c["wheel_to_arm_gap_mm"] = round(Z_ARM - wheel_top, 1)
    c["ground_clearance_mm"] = round(min(s.BoundBox.ZMin for n, s in moving.items()
                                         if not n.startswith("bogie_wheel")), 1)
    # cable path: holes in the plate (anywhere on its circle) and the arm stay inside the bearing's opening
    r_open = LS["open_d"] / 2
    c["cable_path"] = {n: {"outer_radius_mm": round(o + d / 2, 1), "inside_opening": o + d / 2 <= r_open}
                       for n, (o, d) in CABLE_HOLE.items()}
    c["servo_spline_face_z_mm"] = round(z_face, 1)
    c["horn_to_arm_gap_mm"] = round(Z_ARM - (Z_PLATE + T + HORN["spacer"] + HORN["t"]), 1)
    # geometry of the setup
    front = max(s.BoundBox.XMax for s in static.values())
    rear_straight = min(s.BoundBox.XMin for s in list(moving.values()) + list(new_static.values()))
    rear_90 = KX - Y_WHEEL_OUT
    base_rear = min(s.BoundBox.XMin for n, s in allp.items() if not n.startswith(("mast", "rod", "carriage")))
    c["geometry"] = {"wheelbase_mm": round(AXX - KX, 1), "front_x_mm": round(front, 1),
                     "rear_x_straight_mm": round(rear_straight, 1), "rear_x_at_90deg_mm": round(rear_90, 1),
                     "length_straight_mm": round(front - rear_straight, 1),
                     "longer_than_before_straight_mm": round(base_rear - rear_straight, 1),
                     "longer_than_before_at_90deg_mm": round(base_rear - rear_90, 1),
                     "arm_reach_behind_flange_mm": round(TAB_X0 - ARM_END, 1)}
    c["flats"] = {"steer_arm": flat_arm(), "bogie_plate": flat_plate()}
    steel = {n: round(s.Volume * STEEL, 1) for n, s in {"steer_arm": new_static["steer_arm"],
                                                         "bogie_plate": moving["bogie_plate"]}.items()}
    c["mass_g"] = {**steel, "lazy_susan": LS["mass_g"], "servo": SERVO["mass_g"], "horn": HORN["mass_g"],
                   "pca9685": BOARDS["pca9685"]["mass_g"], "servo_6v_module": BOARDS["servo_6v"]["mass_g"],
                   "standoffs_bolts_wires": 30.0}
    c["mass_g"]["added_total"] = round(sum(c["mass_g"].values()), 1)
    # Mass points for sim/forklift_check.py (CP-S3): the rear drive parts move from the base to the bogie, the
    # steering parts are added. (mass g, x, y, z mm); bought parts use their spec or Assumption masses.
    brass = SPEC["hardware"]["brass_density_g_cm3"] / 1000.0
    d = SPEC["drive"]

    def mass_of(n, shape):
        if "motor_R" in n and "screw" not in n and "shaft" not in n:
            return d["motor_mass_g"]
        if "wheel_R" in n:
            return d["wheel_mass_g"]
        if "standoff" in n or "spacer" in n:
            return shape.Volume * brass
        return shape.Volume * STEEL

    def com(shape):
        if shape.ShapeType == "Compound" or len(shape.Solids) != 1:
            return shape.BoundBox.Center
        return shape.Solids[0].CenterOfMass

    def point(m, v):
        return [round(m, 2), round(v.x, 1), round(v.y, 1), round(v.z, 1)]
    removed = [point(mass_of(n, sh), com(sh)) for n, sh in allp.items() if n.startswith(REAR)]
    moved_names = [n for n in moving if n.startswith("bogie_") and not n.startswith(("bogie_standoff", "bogie_footbolt",
                                                                                      "bogie_platebolt", "bogie_plate"))]
    added = [point(mass_of(n[len("bogie_"):], moving[n]), com(moving[n])) for n in moved_names]
    fixed_mass = {"bearing_upper": LS["mass_g"] / 2, "bearing_lower": LS["mass_g"] / 2, "steer_servo": SERVO["mass_g"],
                  "servo_horn": HORN["mass_g"], "pca9685": BOARDS["pca9685"]["mass_g"],
                  "servo_6v": BOARDS["servo_6v"]["mass_g"]}
    new = {**{n: s for n, s in new_static.items()}, **{n: s for n, s in moving.items() if n not in moved_names}}
    for n, sh in new.items():
        added.append(point(fixed_mass.get(n, mass_of(n, sh)), com(sh)))
    added.append([15.0, round((TAB_X0 + KX) / 2, 1), 0.0, round(Z_ARM + 10, 1)])    # servo and motor leads (Assumption)
    c["mass_points"] = {"removed_from_base": removed, "added": added,
                        "_note": "(g, x, y, z mm). Rear drive parts leave the base and come back on the bogie; "
                                 "bought parts: spec or Assumption masses"}
    c["mass_g"]["net_added_cad"] = round(sum(p[0] for p in added) - sum(p[0] for p in removed), 1)
    c["all_pass"] = (c["tab_bolts_on_flange_grid"] and c["tab_clear_of_switch_mm"] >= 1.0
                     and not c["overlaps_straight_mm3"] and not c["overlaps_new_static_mm3"]
                     and not c["overlaps_within_bogie_mm3"] and not swing
                     and c["swing_min_gap_to_body_and_arm_mm"] >= 3.0 and c["wheel_to_arm_gap_mm"] >= 3.0
                     and c["ground_clearance_mm"] >= 10.0 and all(v["inside_opening"] for v in c["cable_path"].values())
                     and c["horn_to_arm_gap_mm"] >= 0.5 and all(f["ok"] for f in c["flats"].values()))
    out = App.newDocument("steering")
    parts = {**static, **new_static, **moving}
    for n, s in parts.items():
        out.addObject("Part::Feature", n).Shape = s
    out.recompute()
    out.saveAs(str(OUT / "steering.FCStd"))
    Part.makeCompound(list({**new_static, **moving}.values())).exportStep(str(OUT / "steering.step"))
    pmap = json.loads((OUT / "forklift_parts_map.json").read_text(encoding="utf-8"))
    pmap = {n: v for n, v in pmap.items() if not n.startswith(REAR)}
    kinds = {"steer_arm": "Steering arm", "bearing_upper": "Lazy-susan bearing", "bearing_lower": "Lazy-susan bearing",
             "steer_servo": "Steering servo (MG996R class)", "bogie_plate": "Bogie plate", "servo_horn": "Servo horn",
             "pca9685": "PCA9685 servo board", "servo_6v": "6 V servo supply (LM2596)"}
    base_map = json.loads((OUT / "parts_map.json").read_text(encoding="utf-8"))
    for n in {**new_static, **moving}:
        src = n[len("bogie_"):] if n.startswith("bogie_") else None
        kind = kinds.get(n) or (base_map.get(src, {}).get("kind") if src in base_map else None)
        if kind is None:
            kind = "M3 brass standoff" if "standoff" in n or "spacer" in n else "M3 hex bolt x 10 mm"
        pmap[n] = {"stage": 9, "kind": kind, "joint": None}
    (OUT / "steering_parts_map.json").write_text(json.dumps(pmap, indent=0), encoding="utf-8")
    (OUT / "steering_checks.json").write_text(json.dumps(c, indent=1), encoding="utf-8")
    print(json.dumps({k: v for k, v in c.items()}, indent=1))


main()
