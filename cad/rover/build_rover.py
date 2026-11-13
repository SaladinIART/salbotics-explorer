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
    1 brackets to bottom plate   2 motors to brackets   3 wheels   4 battery, power parts, IMU
    5 standoff columns and deck  6 MDD3A standoffs on the carrier PCB (on the bench)
    7 carrier PCB on the deck    8 plug-in boards: ESP32, MDD3As, 5 V regulator (CP-P5, D-023)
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
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "product" / "rover" / "pcb"))
import features as FT  # noqa: E402
import layout as PCB  # noqa: E402  (carrier PCB rev 1 placement, plain Python, CP-P4)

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


def joint_column_like(kit, name, x, y, z_bottom_face, z_top_surface, length, stage, top_bolt_len, thick=T,
                      bolt_stage=None):
    """Standoff on a plate's top face, nut under that plate, a bolt from above into the female end.
    z_bottom_face: underside of the plate the stud passes through (`thick` thick: steel 2 mm, PCB 1.6 mm).
    z_top_surface: top face of the part clamped on top of the standoff. bolt_stage: when the top bolt goes in
    (default: same stage)."""
    top, bore = kit.standoff(name, (x, y, z_bottom_face + thick), length, stage, name)
    far = kit.nut(name + "_lower", (x, y, z_bottom_face), (0, 0, -1), stage, name)
    stud_tip = z_bottom_face + thick - HW["standoff_male_mm"]
    kit.engagement.append({"joint": name, "type": "stud in nut",
                           "ok": far[2] >= stud_tip - 1e-6})
    tip = kit.bolt(name + "_upper", (x, y, z_top_surface), (0, 0, 1), top_bolt_len,
                   stage if bolt_stage is None else bolt_stage, name)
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
    # Bottom plate: battery, protection board, power switch (CP-R1) and the IMU (CP-P5; under the carrier, D-025)
    kit.add("battery_holder", box(-38.5, -52.0, ZP, 77.0, 41.0, 21.0), 4,
            mass_g=b["series"] * b["cell_mass_g"] + b["holder_mass_g"],
            kind="2 x 18650 holder (cells bought locally)")
    kit.add("bms", box(-50.0, 38.0, ZP, 45.0, 16.0, 4.0), 4, mass_g=e["protection"]["mass_g"] * 0.5,
            kind="Battery protection board")
    kit.add("switch", box(-HX + T, -40.0 - 9.5, 37.0 - 6.5, 15.0, 19.0, 13.0), 4,
            mass_g=e["protection"]["mass_g"] * 0.5, kind="Power switch")
    # D-025 (CP-B3): the control pack, the same holder and protection board, and its own switch
    cb = SPEC["control_battery"]
    hx_, hy_ = cb["holder_xy_mm"]
    kit.add("control_holder", box(hx_, hy_, ZP, 41.0, 77.0, 21.0), 4,
            mass_g=b["series"] * b["cell_mass_g"] + b["holder_mass_g"],
            kind="2 x 18650 holder (cells bought locally)")
    bx_, by_ = cb["bms_xy_mm"]
    kit.add("control_bms", box(bx_, by_, ZP, 45.0, 16.0, 4.0), 4, mass_g=cb["bms_mass_g"],
            kind="Battery protection board")
    kit.add("control_switch", box(-HX + T, cb["switch_y_mm"] - 9.5, 37.0 - 6.5, 15.0, 19.0, 13.0), 4,
            mass_g=cb["switch_mass_g"], kind="Power switch")
    imu = SPEC["imu_mount"]
    hx0, hx1 = imu["holes_x_mm"]
    hy = imu["holes_y_mm"]
    z_imu = ZP + imu["standoff_mm"]
    bw, bh = imu["board_mm"]
    board = box(hx0 - imu["hole_inset_mm"], hy + imu["hole_inset_mm"] - bh, z_imu, bw, bh, pcb)
    board = board.fuse(box((hx0 + hx1) / 2 - 2.0, hy - 9.0, z_imu + pcb, 4.0, 4.0, 1.0))      # MPU6050 chip
    board = board.cut(Part.makeCompound([cyl(1.6, pcb, (x, hy, z_imu), (0, 0, 1)) for x in (hx0, hx1)]))
    kit.add("imu", board, 4, mass_g=e["imu"]["mass_g"], kind="IMU (GY-521 MPU6050)")
    for i, x in enumerate((hx0, hx1)):
        joint_column_like(kit, f"imu_{i}", x, hy, Z0, z_imu + pcb, int(imu["standoff_mm"]), 4, 8)
    # Columns: bottom plate to deck
    for i, (x, y) in enumerate(SPEC["two_deck"]["columns_xy"]):
        joint_column_like(kit, f"column_{i}", float(x), float(y), Z0, ZD + T,
                          int(SPEC["two_deck"]["column_length_mm"]), 5, 8)
    # Carrier PCB rev 1 (CP-P4) on 4 x 6 mm standoffs at deck grid holes; outline and holes from layout.py
    zc = ZD + T + so                                        # carrier underside
    zct = zc + pcb                                          # carrier top
    B = PCB.BOARD
    carrier = box(B["x0"], B["y0"], zc, B["x1"] - B["x0"], B["y1"] - B["y0"], pcb)
    cut = [cyl(PCB.CABLE_CUT[2], pcb, (PCB.CABLE_CUT[0], PCB.CABLE_CUT[1], zc), (0, 0, 1))]
    cut += [cyl(1.6, pcb, (x, y, zc), (0, 0, 1)) for x, y in PCB.MOUNT_HOLES]
    md_w, md_h = PCB.MDD3A_SIZE
    md_holes = {}
    for ref, (mx, my, _rot, _) in PCB.MDD3A_MOUNTS.items():
        md_holes[ref] = [(mx + sx * 43.18 / 2, my + sy * 36.58 / 2) for sx in (-1, 1) for sy in (-1, 1)]
        cut += [cyl(1.6, pcb, (x, y, zc), (0, 0, 1)) for x, y in md_holes[ref]]
    kit.add("carrier_pcb", carrier.cut(Part.makeCompound(cut)), 6, mass_g=e["carrier_pcb"]["mass_g"],
            kind="Carrier PCB rev 1")
    md_so = SPEC["two_deck"]["mdd3a_standoff_mm"]
    for ref, holes in md_holes.items():
        side = "L" if PCB.MDD3A_MOUNTS[ref][1] > 0 else "R"
        for i, (x, y) in enumerate(holes):
            joint_column_like(kit, f"mdd3a_{side}_{i}", x, y, zc, zct + md_so + pcb, int(md_so), 6, 8, thick=pcb,
                              bolt_stage=8)
    for i, (x, y) in enumerate(PCB.MOUNT_HOLES):
        joint_column_like(kit, f"carrier_{i}", x, y, ZD, zct, int(so), 7, 8)
    # Plug-in boards (stage 8). MDD3A: board on the standoffs, 6-way terminal block at its front edge (wires
    # enter from the front), input pins at its rear edge pointing up (Cytron datasheet figure 2; heights Assumption)
    for ref, (mx, my, _rot, _) in PCB.MDD3A_MOUNTS.items():
        side = "L" if my > 0 else "R"
        z = zct + md_so
        drv = box(mx - md_w / 2, my - md_h / 2, z, md_w, md_h, pcb)
        drv = drv.fuse(box(mx + md_w / 2 - 8.5, my - 15.25, z + pcb, 7.6, 30.5, 10.0))      # terminal block
        drv = drv.fuse(box(mx - md_w / 2 + 2.0, my - 7.6, z + pcb, 2.5, 15.2, 8.5))         # input pin header
        drv = drv.cut(Part.makeCompound([cyl(1.6, pcb, (x, y, z), (0, 0, 1)) for x, y in md_holes[ref]]))
        kit.add(f"driver_{side}", drv, 8, mass_g=e["motor_drivers"]["mass_g"] / 2, kind="Motor driver (MDD3A)")
    # ESP32-S3-DevKitC-1 in two 1x22 sockets (8.5 mm, Assumption), board on its own header plastic (2.5 mm)
    x0, y0, x1, y1 = PCB.DEVKIT_OUTLINE
    sock = Part.makeCompound([box(xr - 1.27, -26.67 - 1.27, zct, 2.54, 55.88, 8.5) for xr in (-44.7, -19.3)])
    kit.add("devkit_sockets", sock, 7, mass_g=0.0, kind="ESP32 sockets (on the carrier)")   # in carrier_pcb mass
    zb = zct + 8.5 + 2.5
    esp = box(x0, y0, zb, x1 - x0, y1 - y0, pcb)
    esp = esp.fuse(box((x0 + x1) / 2 - 9.0, y0, zb + pcb, 18.0, 25.5, 3.2))                # WROOM module, antenna end
    esp = esp.fuse(box((x0 + x1) / 2 - 11.0, y1 - 7.5, zb + pcb, 22.0, 7.5, 3.3))          # 2 USB-C sockets
    kit.add("esp32_s3", esp, 8, mass_g=e["controller"]["mass_g"], kind="ESP32-S3 board")
    # LM2596 module on 4 pin legs (3 mm), inductor and capacitors on top (Assumption envelope)
    ux, uy = PCB.PLACE["U2"][0], PCB.PLACE["U2"][1]
    reg = box(ux - 21.5, uy - 10.5, zct + 3.0, 43.0, 21.0, pcb)
    reg = reg.fuse(box(ux - 12.0, uy - 7.5, zct + 3.0 + pcb, 24.0, 15.0, 11.0))
    kit.add("regulator_5v", reg, 8, mass_g=e["logic_regulator"]["mass_g"], kind="5 V regulator")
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
           "Motor driver (MDD3A)": "#b03a2e", "5 V regulator": "#6a3d9a", "Battery protection board": "#1f6f5c",
           "Power switch": "#222222", "Carrier PCB rev 1": "#1d5c3a", "ESP32 sockets (on the carrier)": "#222222",
           "IMU (GY-521 MPU6050)": "#1f4e9a"}
ORDER = ["Bottom plate", "Top deck", "Motor bracket", "Geared motor with encoder", "65 mm wheel",
         "2 x 18650 holder (cells bought locally)", "Battery protection board", "Power switch",
         "IMU (GY-521 MPU6050)", "Carrier PCB rev 1", "ESP32 sockets (on the carrier)", "ESP32-S3 board",
         "Motor driver (MDD3A)", "5 V regulator"]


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
            "note": "Concept CAD (two-deck body D-022, carrier PCB D-023), not built or tested yet. Board and "
                    "hardware sizes are typical values (Assumption). Wires not drawn."}
    (OUT / "rover_viewer.json").write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")


main()
