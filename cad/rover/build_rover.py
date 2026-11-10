"""Rover base body CAD, two-deck redesign (CP-R1, D-022): 2 mm steel bottom plate + top deck on M3 brass standoff
columns, 4 bent L-brackets for the motors, every M3 hex bolt, nut, washer and standoff modelled.

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/build_rover.py
Reads cad/rover/rover.json and features.py. Writes cad/rover/out/:
    rover_base.FCStd / .step    the base assembly
    rover_checks.json           overlaps, bend and edge rules, bolt engagement, spanner clearance, grid, mass, CoM
    rover_viewer.json           meshes with an assembled pose and a laid-out ("in the box") pose for the 3D viewer
    parts_map.json              assembly stage, kind and joint of every part (render_steps.py draws the manual steps)
    quote/plate.step, deck.step, bracket.step   the steel parts on their own (CP-R2 unfolds them)

Frame: x forward, y left, z up, origin at the body centre on the ground.
Assembly order (used for the spanner check: a nut only has to be reachable when it is tightened):
    1 brackets to bottom plate   2 motors to brackets   3 wheels   4 boards, battery, power parts
    5 standoff columns and deck  6 controller on the deck
Board outlines, board standoff positions and hardware sizes are Assumptions (rover.json), checked at CP-R3.
"""
import json
import math
import sys
from itertools import combinations
from pathlib import Path

import FreeCAD as App
import MeshPart
import Part

sys.path.insert(0, str(Path(__file__).resolve().parent))
import features as FT  # noqa: E402

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
SPEC = FT.SPEC
V = App.Vector
G = FT.geometry(SPEC)
HW = SPEC["hardware"]
T, RI, RO = G["t"], G["ri"], G["ro"]
HX, HY, Z0, ZP, ZD = G["hx"], G["hy"], G["z0"], G["zp"], G["zd"]
STEEL = SPEC["materials"][SPEC["body"]["material"]]["density_g_cm3"] / 1000.0
SST = HW["stainless_density_g_cm3"] / 1000.0
BRASS = HW["brass_density_g_cm3"] / 1000.0
D = SPEC["drive"]
WHEEL_R = D["wheel_diameter_mm"] / 2
AX = G["axle_x"]


def box(x0, y0, z0, dx, dy, dz):
    return Part.makeBox(dx, dy, dz, V(x0, y0, z0))


def cyl(r, h, base, axis):
    return Part.makeCylinder(r, h, V(*base), V(*axis))


def quarter(centre, axis, length, quad_box):
    tube = cyl(RO, length, centre, axis).cut(cyl(RI, length, centre, axis))
    return tube.common(quad_box)


def hex_prism(af, h):
    """Hexagon prism along +z from z = 0, across-flats `af`."""
    r = af / math.sqrt(3)
    pts = [V(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i)), 0) for i in range(6)]
    return Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(0, 0, h))


def placed(shape, p, d):
    """Move a shape built along local +z to start at point p and run along unit vector d."""
    s = shape.copy()
    s.Placement = App.Placement(V(*p), App.Rotation(V(0, 0, 1), V(*d)))
    return s


def washer(od, idd, t):
    return cyl(od / 2, t, (0, 0, 0), (0, 0, 1)).cut(cyl(idd / 2, t, (0, 0, 0), (0, 0, 1)))


# ---------------------------------------------------------------- steel parts
def cutter_flat(f, z0):
    if f["kind"] == "circle":
        return cyl(f["d"] / 2, T, (f["x"], f["y"], z0), (0, 0, 1))
    return box(f["x"] - f["w"] / 2, f["y"] - f["h"] / 2, z0, f["w"], f["h"], T)


def build_plate():
    xf = G["xf"]
    parts = [box(-xf, -HY, Z0, 2 * xf, 2 * HY, T)]
    for sx in (1, -1):
        xc = sx * xf
        qb = box(min(xc, xc + sx * RO), -HY, Z0, RO, 2 * HY, RO)
        parts.append(quarter((xc, -HY, Z0 + RO), (0, 1, 0), 2 * HY, qb))
        x_wall = HX - T if sx > 0 else -HX
        parts.append(box(x_wall, -HY, G["zb"], T, 2 * HY, G["flange_top"] - G["zb"]))
    plate = parts[0].fuse(parts[1:]).removeSplitter()
    cutters = []
    for f in FT.plate_features(SPEC):
        if f["face"] == "plate":
            cutters.append(cutter_flat(f, Z0))
        else:
            x0 = HX - T if f["face"] == "flange_F" else -HX
            if f["kind"] == "circle":
                cutters.append(cyl(f["d"] / 2, T, (x0, f["y"], f["z"]), (1, 0, 0)))
            else:
                cutters.append(box(x0, f["y"] - f["w"] / 2, f["z"] - f["h"] / 2, T, f["w"], f["h"]))
    bends = [{"name": f"plate_to_{n}", "inner_radius": RI, "flange_mm": G["flange_top"] - Z0}
             for n in ("front", "rear")]
    return plate.cut(Part.makeCompound(cutters)), bends


def build_deck():
    deck = box(-HX, -HY, ZD, 2 * HX, 2 * HY, T)
    return deck.cut(Part.makeCompound([cutter_flat(f, ZD) for f in FT.deck_features(SPEC)]))


def build_bracket(cx, sy):
    """L-bracket at bracket centre x = cx, on the left (sy = 1) or right (sy = -1). Upright outer face at
    y = sy * y_up_out; foot runs inward on top of the bottom plate."""
    w = G["br_w"]
    x0 = cx - w / 2
    yo = sy * G["y_up_out"]                          # upright outer face
    yc = yo - sy * RO                                # bend centre line
    up = box(x0, min(yo, yo - sy * T), G["up_flat_z0"], w, T, G["up_top"] - G["up_flat_z0"])
    qb = box(x0, min(yc, yc + sy * RO), ZP, w, RO, RO)
    bend = quarter((x0, yc, ZP + RO), (1, 0, 0), w, qb)
    y_end = yo - sy * G["br_foot"]
    foot = box(x0, min(yc, y_end), ZP, w, abs(yc - y_end), T)
    b = up.fuse([bend, foot]).removeSplitter()
    cutters = []
    y0 = min(yo, yo - sy * T)                        # upright's lower-y face
    for f in FT.bracket_features(SPEC):
        if f["face"] == "upright":
            if f["kind"] == "circle":
                cutters.append(cyl(f["d"] / 2, T, (cx + f["u"], y0, f["z"]), (0, 1, 0)))
            else:                                    # slot along x
                r = f["h"] / 2
                s = f["len"] / 2 - r
                c = box(cx + f["u"] - s, y0, f["z"] - r, 2 * s, T, 2 * r)
                c = c.fuse([cyl(r, T, (cx + f["u"] - s, y0, f["z"]), (0, 1, 0)),
                            cyl(r, T, (cx + f["u"] + s, y0, f["z"]), (0, 1, 0))])
                cutters.append(c)
        else:
            cutters.append(cyl(f["d"] / 2, T, (cx + f["u"], yo - sy * f["w"], ZP), (0, 0, 1)))
    return b.cut(Part.makeCompound(cutters))


# ---------------------------------------------------------------- hardware
class Kit:
    """Collects shapes with assembly stage, joint id and mass density, plus bolt engagement records."""

    def __init__(self):
        self.shapes, self.stage, self.joint, self.density, self.mass_g, self.kind = {}, {}, {}, {}, {}, {}
        self.engagement = []

    def add(self, name, shape, stage, joint=None, density=None, mass_g=None, kind=None):
        if name in self.shapes:
            raise ValueError(f"duplicate shape name {name}")
        self.shapes[name], self.stage[name], self.joint[name] = shape, stage, joint
        self.density[name], self.mass_g[name], self.kind[name] = density, mass_g, kind or name
        return shape

    def stack_washers(self, name, p, out, stage, joint, flat=True, spring=True):
        """Flat then spring washer from surface point p outward along `out`. Returns the next free point."""
        s = 0.0
        if flat:
            self.add(f"{name}_flatwasher", placed(washer(HW["washer_od"], HW["washer_id"], HW["washer_t"]),
                                                  p, out), stage, joint, SST, kind="M3 flat washer")
            s += HW["washer_t"]
        if spring:
            q = tuple(p[i] + out[i] * s for i in range(3))
            self.add(f"{name}_springwasher", placed(washer(HW["spring_washer_od"], HW["spring_washer_id"],
                                                           HW["spring_washer_t"]), q, out), stage, joint, SST,
                     kind="M3 spring washer")
            s += HW["spring_washer_t"]
        return tuple(p[i] + out[i] * s for i in range(3))

    def bolt(self, name, p, out, length, stage, joint, flat=True, spring=True):
        """Hex bolt whose head sits on washers stacked on surface point p (head on the `out` side).
        Returns the shank tip point."""
        if length not in HW["bolt_lengths_mm"]:
            raise ValueError(f"{name}: M3 x {length} is not in the assumed set")
        q = self.stack_washers(name, p, out, stage, joint, flat, spring)
        head = placed(hex_prism(HW["bolt_head_af"], HW["bolt_head_h"]), q, out)
        inward = tuple(-c for c in out)
        shank = placed(cyl(1.5, length, (0, 0, 0), (0, 0, 1)), q, inward)
        self.add(f"{name}_bolt", head.fuse(shank), stage, joint, SST, kind=f"M3 hex bolt x {length} mm")
        return tuple(q[i] + inward[i] * length for i in range(3))

    def nut(self, name, p, out, stage, joint, flat=True, spring=True):
        """Washers + hex nut on surface point p, going outward along `out`. Returns the nut's far face point."""
        q = self.stack_washers(name, p, out, stage, joint, flat, spring)
        n = placed(hex_prism(HW["nut_af"], HW["nut_h"]).cut(cyl(1.5, HW["nut_h"], (0, 0, 0), (0, 0, 1))), q, out)
        self.add(f"{name}_nut", n, stage, joint, SST, kind="M3 hex nut")
        return tuple(q[i] + out[i] * HW["nut_h"] for i in range(3))

    def standoff(self, name, base, length, stage, joint):
        """M3 brass male-female hex standoff standing on point `base` (z up), male stud going down."""
        if length not in HW["standoff_lengths_mm"]:
            raise ValueError(f"{name}: {length} mm standoff not listed")
        bore = HW["standoff_thread_depth"]
        body = hex_prism(HW["standoff_af"], length).cut(cyl(1.5, bore, (0, 0, length - bore), (0, 0, 1)))
        stud = cyl(1.5, HW["standoff_male_mm"], (0, 0, -HW["standoff_male_mm"]), (0, 0, 1))
        self.add(f"{name}_standoff", placed(body.fuse(stud), base, (0, 0, 1)), stage, joint, BRASS,
                 kind=f"M3 brass standoff {length} mm")
        return base[2] + length, bore


def joint_column_like(kit, name, x, y, z_bottom_face, z_top_surface, length, stage, top_bolt_len):
    """Standoff on a plate's top face, nut under that plate, a bolt from above into the female end.
    z_bottom_face: underside of the plate the stud passes through. z_top_surface: top face of the part clamped
    on top of the standoff."""
    top, bore = kit.standoff(name, (x, y, z_bottom_face + T), length, stage, name)
    far = kit.nut(name + "_lower", (x, y, z_bottom_face), (0, 0, -1), stage, name)
    stud_tip = z_bottom_face + T - HW["standoff_male_mm"]
    kit.engagement.append({"joint": name, "type": "stud in nut",
                           "ok": far[2] >= stud_tip - 1e-6})
    tip = kit.bolt(name + "_upper", (x, y, z_top_surface), (0, 0, 1), top_bolt_len, stage, name)
    engaged = top - tip[2]
    kit.engagement.append({"joint": name, "type": "bolt in standoff", "engaged_mm": round(engaged, 2),
                           "ok": 4.0 <= engaged <= bore + 1e-6})


def build():
    kit = Kit()
    plate, bends = build_plate()
    kit.add("bottom_plate", plate, 1, density=STEEL, kind="Bottom plate")
    kit.add("top_deck", build_deck(), 5, density=STEEL, kind="Top deck")
    br = SPEC["two_deck"]["bracket"]
    mm = SPEC["motor_mount"]
    ml = D["motor_length_with_encoder_mm"]
    for cx, fx in ((AX, "F"), (-AX, "R")):
        for sy, fy in ((1, "L"), (-1, "R")):
            tag = fx + fy
            kit.add(f"bracket_{tag}", build_bracket(cx, sy), 1, density=STEEL, kind="Motor bracket")
            bends.append({"name": f"bracket_{tag}", "inner_radius": RI,
                          "flange_mm": min(br["upright_mm"], br["foot_mm"])})
            yo = sy * G["y_up_out"]
            # Foot bolts: head under the bottom plate, nut on top of the foot
            for du in (-br["foot_bolt_dx_mm"], br["foot_bolt_dx_mm"]):
                j = f"foot_{tag}_{'a' if du < 0 else 'b'}"
                yb = yo - sy * br["foot_bolt_w_mm"]
                tip = kit.bolt(j, (cx + du, yb, Z0), (0, 0, -1), 10, 1, j)
                far = kit.nut(j + "_top", (cx + du, yb, ZP + T), (0, 0, 1), 1, j)
                kit.engagement.append({"joint": j, "type": "bolt through nut",
                                       "protrusion_mm": round(tip[2] - far[2], 2), "ok": tip[2] >= far[2] - 1e-6})
            # Motor: gearbox face on the upright's inner face; 2 face screws from outside through the slots
            y_in = sy * G["y_up_in"]
            base = (cx, y_in, G["axle_z"])
            motor = placed(cyl(mm["gearbox_diameter_mm"] / 2, ml, (0, 0, 0), (0, 0, 1)), base, (0, -sy, 0))
            kit.add(f"motor_{tag}", motor, 2, mass_g=D["motor_mass_g"], kind="Geared motor with encoder")
            for du in (-mm["face_hole_spacing_mm"] / 2, mm["face_hole_spacing_mm"] / 2):
                j = f"motorscrew_{tag}_{'a' if du < 0 else 'b'}"
                kit.bolt(j, (cx + du, yo, G["axle_z"]), (0, sy, 0), 8, 2, j)
            # Wheel on the shaft
            y_w0 = sy * (G["y_up_out"] + mm["hub_gap_mm"])
            shaft_len = mm["hub_gap_mm"] + D["wheel_width_mm"] + T
            shaft = placed(cyl(mm["shaft_diameter_mm"] / 2, shaft_len, (0, 0, 0), (0, 0, 1)), base, (0, sy, 0))
            kit.add(f"motor_{tag}_shaft", shaft, 2, mass_g=0.0, kind="motor shaft")
            wheel = placed(cyl(WHEEL_R, D["wheel_width_mm"], (0, 0, 0), (0, 0, 1)), (cx, y_w0, G["axle_z"]),
                           (0, sy, 0)).cut(shaft)
            kit.add(f"wheel_{tag}", wheel, 3, mass_g=D["wheel_mass_g"], kind="65 mm wheel")

    e, b = SPEC["electronics"], SPEC["battery"]
    so = SPEC["two_deck"]["board_standoff_mm"]
    pcb = 1.6
    # Motor drivers on the bottom plate, each on 4 standoffs at a 20 mm grid square (board holes: Assumption)
    for n, cxb in (("driver_L", -30.0), ("driver_R", 30.0)):
        x0, y0 = cxb - 21.5, -10.0
        top = ZP + so
        board = box(x0, y0, top, 43.0, 40.0, pcb).fuse(box(cxb - 5, 5.0, top + pcb, 10.0, 10.0, 12.0))
        holes = [(cxb + dx, dy) for dx in (-10.0, 10.0) for dy in (0.0, 20.0)]
        board = board.cut(Part.makeCompound([cyl(1.6, pcb, (hx, hy, top), (0, 0, 1)) for hx, hy in holes]))
        kit.add(n, board, 4, mass_g=e["motor_drivers"]["mass_g"] / 2, kind="Motor driver")
        for i, (hx, hy) in enumerate(holes):
            joint_column_like(kit, f"{n}_s{i}", hx, hy, Z0, top + pcb, int(so), 4, 8)
    kit.add("battery_holder", box(-38.5, -52.0, ZP, 77.0, 41.0, 21.0), 4,
            mass_g=b["series"] * b["cell_mass_g"] + b["holder_mass_g"],
            kind="2 x 18650 holder (cells bought locally)")
    kit.add("bms", box(-50.0, 38.0, ZP, 45.0, 16.0, 4.0), 4, mass_g=e["protection"]["mass_g"] * 0.5,
            kind="Battery protection board")
    kit.add("regulator_5v", box(25.0, 38.0, ZP, 22.0, 17.0, 8.0), 4, mass_g=e["logic_regulator"]["mass_g"],
            kind="5 V regulator")
    kit.add("switch", box(-HX + T, -40.0 - 9.5, 37.0 - 6.5, 15.0, 19.0, 13.0), 4,
            mass_g=e["protection"]["mass_g"] * 0.5, kind="Power switch")
    # Columns: bottom plate to deck
    for i, (x, y) in enumerate(SPEC["two_deck"]["columns_xy"]):
        joint_column_like(kit, f"column_{i}", float(x), float(y), Z0, ZD + T,
                          int(SPEC["two_deck"]["column_length_mm"]), 5, 8)
    # Controller on the deck, on 2 standoffs at grid points (DevKitC-1 has no mounting holes: Assumption)
    top = ZD + T + so
    esp = box(-34.5, -53.0, top, 69.0, 26.0, pcb).fuse(box(-8.0, -52.0, top + pcb, 18.0, 25.5, 3.2))
    holes = [(-20.0, -40.0), (20.0, -40.0)]
    esp = esp.cut(Part.makeCompound([cyl(1.6, pcb, (hx, hy, top), (0, 0, 1)) for hx, hy in holes]))
    kit.add("esp32_s3", esp, 6, mass_g=e["controller"]["mass_g"], kind="ESP32-S3 board")
    for i, (hx, hy) in enumerate(holes):
        joint_column_like(kit, f"esp_s{i}", hx, hy, ZD, top + pcb, int(so), 6, 8)
    return kit, bends


# ---------------------------------------------------------------- checks
def mass_of(kit, n):
    if kit.density[n] is not None:
        return kit.shapes[n].Volume * kit.density[n]
    return kit.mass_g[n]


def overlaps(kit):
    names = list(kit.shapes)

    def bolt_in_motor(a, b):
        return "motorscrew" in a and b.startswith("motor_") and not b.endswith("_shaft")

    bad = {}
    for a, b in combinations(names, 2):
        if bolt_in_motor(a, b) or bolt_in_motor(b, a):
            continue
        sa, sb = kit.shapes[a], kit.shapes[b]
        if not sa.BoundBox.intersect(sb.BoundBox):
            continue
        v = sa.common(sb).Volume
        if v > 1.0:
            bad[f"{a} x {b}"] = round(v, 1)
    return bad


def spanner_clearance(kit):
    """Every nut needs `spanner_clearance_mm` free around its hex at nut height, against parts already fitted."""
    fails = {}
    r = HW["nut_af"] / math.sqrt(3) + HW["spanner_clearance_mm"]
    for n, s in kit.shapes.items():
        if not n.endswith("_nut"):
            continue
        bb = s.BoundBox
        dims = (bb.XLength, bb.YLength, bb.ZLength)
        ax = min(range(3), key=lambda i: dims[i])           # nut axis = its thinnest direction
        d = [0, 0, 0]
        d[ax] = 1
        base = [bb.Center.x, bb.Center.y, bb.Center.z]
        base[ax] -= dims[ax] / 2
        zone = cyl(r, dims[ax], tuple(base), tuple(d))
        for m, t in kit.shapes.items():
            if kit.joint.get(m) == kit.joint[n] or kit.stage[m] > kit.stage[n]:
                continue
            if not zone.BoundBox.intersect(t.BoundBox):
                continue
            if zone.common(t).Volume > 0.5:
                fails.setdefault(n, []).append(m)
    return fails


def main():
    OUT.mkdir(exist_ok=True)
    (OUT / "quote").mkdir(exist_ok=True)
    kit, bends = build()
    c = {}
    c["overlaps_mm3"] = overlaps(kit)
    c["bends"] = bends
    c["bends_ok"] = all(b["inner_radius"] >= T and b["flange_mm"] >= SPEC["sheet"]["min_flange_mm"] for b in bends)
    feats = FT.plate_features(SPEC) + FT.deck_features(SPEC) + FT.bracket_features(SPEC)
    worst_bend = min((dict(f, e=FT.edge_to_bend(f, SPEC)) for f in feats), key=lambda f: f["e"])
    worst_edge = min((dict(f, e=FT.edge_to_free_edge(f, SPEC)) for f in feats), key=lambda f: f["e"])
    c["hole_to_bend_min"] = {"face": worst_bend["face"], "what": worst_bend["what"], "mm": round(worst_bend["e"], 2)}
    c["hole_to_edge_min"] = {"face": worst_edge["face"], "what": worst_edge["what"], "mm": round(worst_edge["e"], 2)}
    c["holes_ok"] = (worst_bend["e"] >= SPEC["sheet"]["min_hole_to_bend_mm"] and worst_edge["e"] >= 2 * T)
    c["bolt_engagement_ok"] = all(e["ok"] for e in kit.engagement)
    c["bolt_engagement_worst"] = sorted([e for e in kit.engagement if "engaged_mm" in e],
                                        key=lambda e: e["engaged_mm"])[:1]
    c["spanner_fails"] = spanner_clearance(kit)
    c["spanner_ok"] = not c["spanner_fails"]
    deck_grid = sorted({f["x"] for f in FT.deck_features(SPEC) if f["what"] == "pack grid M3"})
    c["grid_ok"] = abs(deck_grid[1] - deck_grid[0] - SPEC["pack_interface"]["pitch_mm"]) < 1e-6
    sh = kit.shapes
    c["ground_clearance_plate_mm"] = round(sh["bottom_plate"].BoundBox.ZMin, 2)
    c["ground_clearance_lowest_mm"] = round(min(s.BoundBox.ZMin for n, s in sh.items()
                                                if not n.startswith("wheel")), 2)
    c["wheels_on_ground"] = all(abs(sh[n].BoundBox.ZMin) < 0.01 for n in sh if n.startswith("wheel_"))
    c["track_mm"] = round(sh["wheel_FL"].BoundBox.Center.y - sh["wheel_FR"].BoundBox.Center.y, 2)
    c["wheelbase_mm"] = round(sh["wheel_FL"].BoundBox.Center.x - sh["wheel_RL"].BoundBox.Center.x, 2)
    c["geometry_matches_spec"] = (abs(c["track_mm"] - SPEC["frame"]["track_mm"]) < 0.01
                                  and abs(c["wheelbase_mm"] - SPEC["frame"]["wheelbase_mm"]) < 0.01)
    c["sheet_solids"] = {n: len(sh[n].Solids) for n in sh
                         if n in ("bottom_plate", "top_deck") or n.startswith("bracket_")}

    steel = {n: mass_of(kit, n) for n in sh if kit.density[n] == STEEL}
    hardware = {n: mass_of(kit, n) for n in sh if kit.density[n] in (SST, BRASS)}
    wiring = SPEC["electronics"]["wiring_and_connectors_g"]
    total = sum(mass_of(kit, n) for n in sh) + wiring
    com = V(0, 0, 0)
    for n, s in sh.items():
        if kit.density[n] is not None:
            for sol in s.Solids:
                com += sol.CenterOfMass * (sol.Volume * kit.density[n])
        else:
            com += s.BoundBox.Center * mass_of(kit, n)
    com += V(0, 0, ZP + 15.0) * wiring
    com = com * (1.0 / total)
    sizing = json.loads((HERE.parents[1] / "sim" / "out" / "rover_sizing.json").read_text(encoding="utf-8"))
    base = sizing["configs"]["base"]["mass"]
    c["mass_g"] = {"steel_parts": round(sum(steel.values()), 1),
                   "plate": round(steel["bottom_plate"], 1), "deck": round(steel["top_deck"], 1),
                   "bracket_each": round(steel["bracket_FL"], 1), "hardware": round(sum(hardware.values()), 1),
                   "robot_cad": round(total, 1), "robot_sizing": base["total_g"],
                   "robot_diff_pct": round(100 * (total - base["total_g"]) / base["total_g"], 1)}
    c["mass_within_10pct"] = abs(c["mass_g"]["robot_diff_pct"]) <= 10.0
    c["com_mm"] = [round(com.x, 1), round(com.y, 1), round(com.z, 1)]
    c["com_within_10pct"] = (abs(com.x) <= 0.1 * SPEC["frame"]["wheelbase_mm"]
                             and abs(com.y) <= 0.1 * SPEC["frame"]["track_mm"])
    counts = {}
    for n in sh:
        if kit.density[n] in (SST, BRASS):
            counts[kit.kind[n]] = counts.get(kit.kind[n], 0) + 1
    c["hardware_counts"] = dict(sorted(counts.items()))
    joints = {}                                          # per joint: stage and hardware items (CP-R3 reads this)
    for n in sh:
        if kit.density[n] in (SST, BRASS) and kit.joint[n]:
            j = joints.setdefault(kit.joint[n], {"joint": kit.joint[n], "stage": kit.stage[n], "items": {}})
            j["items"][kit.kind[n]] = j["items"].get(kit.kind[n], 0) + 1
    (OUT / "hardware_joints.json").write_text(json.dumps(list(joints.values()), indent=1), encoding="utf-8")
    parts_map = {n: {"stage": kit.stage[n], "kind": kit.kind[n], "joint": kit.joint[n]} for n in sh}
    (OUT / "parts_map.json").write_text(json.dumps(parts_map, indent=0), encoding="utf-8")  # manual pictures (CP-8)
    c["all_pass"] = (not c["overlaps_mm3"] and c["bends_ok"] and c["holes_ok"] and c["bolt_engagement_ok"]
                     and c["spanner_ok"] and c["grid_ok"] and c["wheels_on_ground"] and c["geometry_matches_spec"]
                     and c["mass_within_10pct"] and c["com_within_10pct"]
                     and all(v == 1 for v in c["sheet_solids"].values()))

    doc = App.newDocument("rover_base")
    for n, s in sh.items():
        doc.addObject("Part::Feature", n).Shape = s
    doc.recompute()
    doc.saveAs(str(OUT / "rover_base.FCStd"))
    Part.makeCompound(list(sh.values())).exportStep(str(OUT / "rover_base.step"))
    sh["bottom_plate"].exportStep(str(OUT / "quote" / "plate.step"))
    sh["top_deck"].exportStep(str(OUT / "quote" / "deck.step"))
    sh["bracket_FL"].exportStep(str(OUT / "quote" / "bracket.step"))
    (OUT / "rover_checks.json").write_text(json.dumps(c, indent=2), encoding="utf-8")
    write_viewer(kit)
    keys = ("overlaps_mm3", "bends_ok", "hole_to_bend_min", "hole_to_edge_min", "holes_ok", "bolt_engagement_ok",
            "bolt_engagement_worst", "spanner_fails", "grid_ok", "ground_clearance_plate_mm",
            "ground_clearance_lowest_mm", "wheels_on_ground", "geometry_matches_spec", "sheet_solids", "mass_g",
            "com_mm", "hardware_counts", "all_pass")
    print(json.dumps({k: c[k] for k in keys}, indent=1))


# ---------------------------------------------------------------- 3D viewer data
COLOURS = {"Bottom plate": "#5d6b75", "Top deck": "#7f8d97", "Motor bracket": "#6f7c86",
           "Geared motor with encoder": "#2c7a4b", "65 mm wheel": "#2b2b2b",
           "2 x 18650 holder (cells bought locally)": "#c8a227", "ESP32-S3 board": "#2a4f9a",
           "Motor driver": "#b03a2e", "5 V regulator": "#6a3d9a", "Battery protection board": "#1f6f5c",
           "Power switch": "#222222"}
ORDER = ["Bottom plate", "Top deck", "Motor bracket", "Geared motor with encoder", "65 mm wheel",
         "2 x 18650 holder (cells bought locally)", "ESP32-S3 board", "Motor driver", "5 V regulator",
         "Battery protection board", "Power switch"]


def write_viewer(kit):
    sh = kit.shapes
    groups = []                                       # (label, [names], colour, turn)
    for n in sh:
        if n.endswith("_shaft"):
            continue
        label = kit.kind[n]
        names = [n] + ([n + "_shaft"] if n.startswith("motor_") and n + "_shaft" in sh else [])
        colour = COLOURS.get(label, "#c9a227" if "brass" in label else "#b8bec6")
        turn = ((1, 0, 0), 90) if label == "65 mm wheel" else None
        groups.append((label, names, colour, turn))
    rank = {k: i for i, k in enumerate(ORDER)}
    groups.sort(key=lambda g: (rank.get(g[0], 99), g[0]))
    plate_bb = sh["bottom_plate"].BoundBox
    cx, cy, row_d = plate_bb.XMin, plate_bb.YMin - 50.0, 0.0
    row_end = plate_bb.XMax + 30.0 + 2 * HX
    out, seen = [], set()
    for label, names, colour, turn in groups:
        ss = [sh[n] for n in names]
        bb = App.BoundBox()
        for s in ss:
            bb.add(s.BoundBox)
        centre = bb.Center
        rot = App.Rotation(V(*turn[0]), turn[1]) if turn else App.Rotation()
        comp = Part.makeCompound([s.copy() for s in ss])
        comp.Placement = App.Placement(V(), rot).multiply(comp.Placement)
        rb = comp.BoundBox
        if label == "Bottom plate":
            laid = centre
        elif label == "Top deck":
            laid = V(plate_bb.XMax + 30.0 + rb.XLength / 2, 0.0, rb.ZLength / 2)
        else:
            gap = 5.0 if label.startswith("M3") else 15.0
            if cx + rb.XLength > row_end:
                cx, cy, row_d = plate_bb.XMin, cy - row_d - 12.0, 0.0
            laid = V(cx + rb.XLength / 2, cy - rb.YLength / 2, rb.ZLength / 2)
            cx += rb.XLength + gap
            row_d = max(row_d, rb.YLength)
        pts, tris = [], []
        for s in ss:
            hw = label.startswith("M3")             # coarse hardware and plate holes keep the file small
            mesh = MeshPart.meshFromShape(Shape=s, LinearDeflection=0.5 if hw else 0.3,
                                          AngularDeflection=0.7 if hw else 0.4, Relative=False)
            p, t = mesh.Topology
            off = len(pts)
            pts += [[round(v.x - centre.x, 1), round(v.y - centre.y, 1), round(v.z - centre.z, 1)] for v in p]
            tris += [[a + off, b + off, c + off] for a, b, c in t]
        count = sum(1 for g in groups if g[0] == label)
        out.append({"label": label, "colour": colour, "count": 0 if label in seen else count, "in_kit": True,
                    "assembled": [round(centre.x, 2), round(centre.y, 2), round(centre.z, 2)],
                    "laid_out": [round(laid.x, 2), round(laid.y, 2), round(laid.z, 2)],
                    "laid_quat": [round(v, 6) for v in rot.Q], "pts": pts, "tris": tris})
        seen.add(label)
    data = {"units": "mm", "up": "z", "pieces": out,
            "note": "Concept CAD (two-deck redesign, D-022), not built or tested yet. Board and hardware sizes are "
                    "typical values (Assumption). Wires not drawn."}
    (OUT / "rover_viewer.json").write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")


main()
