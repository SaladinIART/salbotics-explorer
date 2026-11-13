"""Forklift pack concept (CP-11, D-021): a bent 2 mm steel mast on the front flange's pack grid, two 8 mm guide rods,
a fork carriage on two SC8UU linear bearing blocks, lifted by a T8 lead screw (2 mm lead) turned by an N20 gear motor.

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/build_forklift.py
Reads rover.json, features.py and out/rover_base.FCStd. Writes cad/rover/out/:
    forklift.FCStd / forklift.step       the pack on the base, forks down
    forklift_checks.json                 grid match, interference at the lowest and highest fork position, hole rules,
                                         masses and centres of mass of every pack part (sim/forklift_check.py reads them),
                                         the front laser's beam from the carriage (FYP Pro)
    quote/mast_flat.dxf, carriage_flat.dxf, nut_bracket_flat.dxf   flat patterns (layers CUT and BEND)
    forklift_parts_map.json              stage/kind of every part (render_steps.py draws the picture)
Concept CAD: bends are modelled square (flat patterns use the real bend allowance); bought parts (rods, bearing
blocks, lead screw and nut, coupler, motor) are simple shapes with typical sizes (Assumption).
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
HX, Z0 = G["hx"], G["z0"]
STEEL = SPEC["materials"][SPEC["body"]["material"]]["density_g_cm3"] / 1000.0
BA = QP.bend_allowance(SPEC)
M3, M4 = 3.2, 4.3

LIFT = 80.0                        # fork travel, mm
MAST_W = 64.0                      # mast width along y
ROD_X, ROD_Y, ROD_D = 142.0, 23.0, 8.0
SCREW_X, SCREW_D, LEAD = 130.5, 8.0, 2.0
BLOCK = {"len": 30.0, "w": 34.0, "depth": 22.0, "rod_to_face": 11.0, "holes_y": 24.0, "holes_z": 18.0,
         "mass_g": 35.0}           # SC8UU (Assumption: typical 3D-printer part)
CARR_H, CARR_W = 75.0, 100.0       # carriage plate
FORK_LEN, FORK_W, FORK_Y = 80.0, 12.0, 30.0
FORK_Z = 5.0                       # fork underside above the floor at the lowest position
BOLTS_YZ = [(y, z) for y in (-20.0, 20.0) for z in (28.0, 46.0)]
NUT = {"flange_d": 22.0, "flange_t": 3.5, "body_d": 10.2, "len": 15.0, "pcd": 16.0, "mass_g": 8.0}
COUPLER = {"d": 19.0, "len": 25.0, "mass_g": 8.0}
NB_LEG = 26.0                      # nut bracket leg height
MOTOR = {"w": 12.0, "h": 10.0, "len": 34.0, "mass_g": 10.0}   # N20 with gearbox, standing on the top arm
# FYP Pro's front laser sensor moves here when the forklift is fitted: the mast stands 0.4 mm in front of it on the
# deck bracket and blocks its beam. On the carriage it rides with the forks, between them, facing forward: it sees
# the load coming and keeps a short reading while the forks carry it. Board upright (25 mm tall, 10.7 mm wide),
# two M3 bolts in vertical slots (fit 14-26 mm hole spacing); board size and holes: Assumption (as the bracket).
FL = {"w": 25.0, "h": 10.7, "pcb": 1.6, "chip": 2.0, "mass_g": 1.5, "z": 31.0, "slot_c": 10.0, "slot_len": 6.0,
      "bolts_g": 2 * (1.0 + 0.4 + 0.6)}


def box(x0, y0, z0, dx, dy, dz):
    return Part.makeBox(dx, dy, dz, V(x0, y0, z0))


def cyl_z(x, y, z0, r, h):
    return Part.makeCylinder(r, h, V(x, y, z0), V(0, 0, 1))


def geometry():
    car_face = ROD_X + BLOCK["rod_to_face"]          # carriage plate's rear face (bearing blocks bolt to it)
    car_bot = FORK_Z                                  # carriage plate bottom (fork underside) at the lowest position
    car_top = car_bot + CARR_H
    nut_top_low = car_top + NUT["flange_t"]
    coupler_bot = nut_top_low + LIFT + 1.5
    top_arm = coupler_bot + COUPLER["len"]           # top arm underside
    return {"car_face": car_face, "car_bot": car_bot, "car_top": car_top, "coupler_bot": coupler_bot,
            "top_arm": top_arm, "mast_top": top_arm + T, "arm_end": ROD_X + ROD_D / 2 + 0.1 + 2 * T + 0.9}


def mast(g):
    """U plate: back on the flange face, bottom and top arms forward, holding the rods; screw passes the top arm."""
    back = box(HX, -MAST_W / 2, Z0, T, MAST_W, g["mast_top"] - Z0)
    arm_len = g["arm_end"] - HX
    bot = box(HX, -MAST_W / 2, Z0, arm_len, MAST_W, T)
    top = box(HX, -MAST_W / 2, g["top_arm"], arm_len, MAST_W, T)
    m = back.fuse(bot).fuse(top).removeSplitter()
    holes = [Part.makeCylinder(M3 / 2, 10, V(HX - 4, y, z), V(1, 0, 0)) for y, z in BOLTS_YZ]
    for zc in (Z0 - 1, g["top_arm"] - 1):
        holes += [cyl_z(ROD_X, s * ROD_Y, zc, (ROD_D + 0.2) / 2, T + 2) for s in (1, -1)]
    holes.append(cyl_z(SCREW_X, 0, g["top_arm"] - 1, 2.0, T + 2))          # motor shaft
    holes += [cyl_z(SCREW_X + dx, 0, g["top_arm"] - 1, 0.9, T + 2) for dx in (-4.5, 4.5)]  # N20 bracket M1.6
    return m.cut(Part.makeCompound(holes))


def carriage(g, dz):
    x0 = g["car_face"]
    plate = box(x0, -CARR_W / 2, g["car_bot"] + dz, T, CARR_W, CARR_H)
    forks = [box(x0, s * FORK_Y - FORK_W / 2, g["car_bot"] + dz, FORK_LEN + T, FORK_W, T) for s in (1, -1)]
    c = plate.fuse(forks[0]).fuse(forks[1]).removeSplitter()
    holes = []
    zb = g["car_bot"] + dz + 15.0 + BLOCK["len"] / 2
    for s in (1, -1):
        for hy in (-BLOCK["holes_y"] / 2, BLOCK["holes_y"] / 2):
            for hz in (-BLOCK["holes_z"] / 2, BLOCK["holes_z"] / 2):
                holes.append(Part.makeCylinder(M4 / 2, 10, V(x0 - 4, s * ROD_Y + hy, zb + hz), V(1, 0, 0)))
    for hz in (g["car_top"] + dz - 19.0, g["car_top"] + dz - 12.0):    # nut bracket bolts (above the blocks)
        for hy in (-6.0, 6.0):
            holes.append(Part.makeCylinder(M3 / 2, 10, V(x0 - 4, hy, hz), V(1, 0, 0)))
    e = (FL["slot_len"] - M3) / 2                                     # front laser: 2 vertical slots at y = 0
    for sz in (-1, 1):
        zs = g["car_bot"] + dz + FL["z"] + sz * FL["slot_c"]
        holes.append(box(x0 - 4, -M3 / 2, zs - e, 10, M3, 2 * e))
        holes += [Part.makeCylinder(M3 / 2, 10, V(x0 - 4, 0, zs + k * e), V(1, 0, 0)) for k in (-1, 1)]
    blocks = {}
    for s, tag in ((1, "L"), (-1, "R")):
        b = box(ROD_X - (BLOCK["depth"] - BLOCK["rod_to_face"]), s * ROD_Y - BLOCK["w"] / 2, zb - BLOCK["len"] / 2,
                BLOCK["depth"], BLOCK["w"], BLOCK["len"])
        blocks[f"bearing_{tag}"] = b.cut(cyl_z(ROD_X, s * ROD_Y, zb - BLOCK["len"], ROD_D / 2 + 0.05, 3 * BLOCK["len"]))
    return c.cut(Part.makeCompound(holes)), blocks, zb


def nut_bracket(g, dz):
    """Small L: leg bolted to the carriage's rear face above the blocks, arm back to the screw with the nut on top."""
    xr = g["car_face"]
    leg = box(xr - T, -12.0, g["car_top"] + dz - NB_LEG, T, 24.0, NB_LEG)
    arm_end = SCREW_X - NUT["pcd"] / 2 * math.cos(math.pi / 4) - M3 / 2 - 2 * T - 3.0
    arm = box(arm_end, -12.0, g["car_top"] + dz - T, xr - arm_end, 24.0, T)
    b = leg.fuse(arm).removeSplitter()
    holes = [cyl_z(SCREW_X, 0, g["car_top"] + dz - T - 1, (NUT["body_d"] + 0.3) / 2, T + 2)]
    holes += [cyl_z(SCREW_X + NUT["pcd"] / 2 * math.cos(a), NUT["pcd"] / 2 * math.sin(a), g["car_top"] + dz - T - 1,
                    M3 / 2, T + 2) for a in (math.pi / 4, 3 * math.pi / 4, 5 * math.pi / 4, 7 * math.pi / 4)]
    for hz in (g["car_top"] + dz - 19.0, g["car_top"] + dz - 12.0):
        for hy in (-6.0, 6.0):
            holes.append(Part.makeCylinder(M3 / 2, 10, V(xr - 6, hy, hz), V(1, 0, 0)))
    nut = cyl_z(SCREW_X, 0, g["car_top"] + dz, NUT["flange_d"] / 2, NUT["flange_t"]).fuse(
        cyl_z(SCREW_X, 0, g["car_top"] + dz - NUT["len"] + NUT["flange_t"], NUT["body_d"] / 2, NUT["len"] - NUT["flange_t"]))
    nut = nut.cut(cyl_z(SCREW_X, 0, g["car_top"] + dz - 20, SCREW_D / 2, 40))
    return b.cut(Part.makeCompound(holes)), nut, arm_end


def fork_laser(g, dz):
    """The front laser sensor on the carriage's front face (chip forward) and its 2 bolts with nuts behind the plate."""
    x0 = g["car_face"] + T
    zc = g["car_bot"] + dz + FL["z"]
    board = box(x0, -FL["h"] / 2, zc - FL["w"] / 2, FL["pcb"], FL["h"], FL["w"])
    board = board.fuse(box(x0 + FL["pcb"], -2.2, zc - 1.2, FL["chip"], 4.4, 2.4))
    board = board.cut(Part.makeCompound([Part.makeCylinder(M3 / 2, FL["pcb"] + 0.2, V(x0 - 0.1, 0, zc + sz * FL["slot_c"]),
                                                           V(1, 0, 0)) for sz in (-1, 1)]))
    bolts = []
    for sz in (-1, 1):
        z = zc + sz * FL["slot_c"]
        head = Part.makeCylinder(2.75, 3.0, V(x0 + FL["pcb"], 0, z), V(1, 0, 0))
        shank = Part.makeCylinder(1.5, 10.0, V(x0 + FL["pcb"] - 10.0, 0, z), V(1, 0, 0))
        nut = Part.makeCylinder(3.2, 2.9, V(g["car_face"] - 2.9, 0, z), V(1, 0, 0))      # washer + nut
        bolts.append(head.fuse(shank).fuse(nut))
    return board, bolts, (x0 + FL["pcb"] + FL["chip"], 0.0, zc)


def build(dz):
    """All pack parts with the forks raised by dz (0 = lowest)."""
    g = geometry()
    s, kinds, mass = {}, {}, {}
    s["mast"] = mast(g)
    kinds["mast"] = "Mast"
    rod_len = g["mast_top"] - Z0
    for sgn, tag in ((1, "L"), (-1, "R")):
        s[f"rod_{tag}"] = cyl_z(ROD_X, sgn * ROD_Y, Z0, ROD_D / 2, rod_len)
        kinds[f"rod_{tag}"] = "8 mm guide rod"
        mass[f"rod_{tag}"] = s[f"rod_{tag}"].Volume * STEEL
    c, blocks, zb = carriage(g, dz)
    s["carriage"] = c
    kinds["carriage"] = "Fork carriage"
    for n, b in blocks.items():
        s[n] = b
        kinds[n] = "SC8UU bearing block"
        mass[n] = BLOCK["mass_g"]
    nb, nut, arm_end = nut_bracket(g, dz)
    s["nut_bracket"] = nb
    kinds["nut_bracket"] = "Nut bracket"
    s["lead_nut"] = nut
    kinds["lead_nut"] = "T8 lead nut"
    mass["lead_nut"] = NUT["mass_g"]
    screw_bot = g["car_top"] - NUT["len"] + NUT["flange_t"] - 5.0
    screw_top = g["coupler_bot"] + COUPLER["len"] / 2
    s["lead_screw"] = cyl_z(SCREW_X, 0, screw_bot, SCREW_D / 2, screw_top - screw_bot)
    kinds["lead_screw"] = "T8 lead screw, 2 mm lead"
    mass["lead_screw"] = s["lead_screw"].Volume * STEEL * 0.85            # thread roots: about 85 % of a bar
    s["coupler"] = cyl_z(SCREW_X, 0, g["coupler_bot"], COUPLER["d"] / 2, COUPLER["len"])
    kinds["coupler"] = "3-8 mm flexible coupler"
    mass["coupler"] = COUPLER["mass_g"]
    s["lift_motor"] = box(SCREW_X - MOTOR["w"] / 2, -MOTOR["h"] / 2, g["mast_top"], MOTOR["w"], MOTOR["h"], MOTOR["len"])
    kinds["lift_motor"] = "N20 lift motor"
    mass["lift_motor"] = MOTOR["mass_g"]
    board, bolts, _ = fork_laser(g, dz)
    s["fork_laser"] = board
    kinds["fork_laser"] = "VL53L0X laser sensor"                 # FYP Pro's front sensor, moved here
    mass["fork_laser"] = FL["mass_g"]
    for j, b in enumerate(bolts):
        s[f"fork_laser_bolt_{j}"] = b
        kinds[f"fork_laser_bolt_{j}"] = "M3 x 10 bolt, nut, washer"
        mass[f"fork_laser_bolt_{j}"] = FL["bolts_g"] / 2
    for n in ("mast", "carriage", "nut_bracket"):
        mass[n] = s[n].Volume * STEEL
    return s, kinds, mass, g, {"rod_len_mm": round(rod_len, 1), "screw_len_mm": round(screw_top - screw_bot, 1),
                               "nut_arm_end_x": arm_end, "block_centre_z": zb}


def flats(g, extra):
    out = {}
    d = QP.Dxf()                                      # mast: arm - back - arm, u from the bottom arm's front edge
    arm_flat = g["arm_end"] - (HX + RO)
    back_flat = g["top_arm"] - (Z0 + RO) - RO + T     # back plate between the two bend tangents
    L = 2 * arm_flat + 2 * BA + back_flat
    feats = []
    for k, sign in ((0, 1), (1, -1)):                 # holes in each arm, measured from that arm's front edge
        base_u = 0.0 if k == 0 else L
        for y in (ROD_Y, -ROD_Y):
            feats.append((base_u + sign * (g["arm_end"] - ROD_X), y, ROD_D + 0.2))
    feats.append((L - (g["arm_end"] - SCREW_X), 0.0, 4.0))
    u0 = arm_flat + BA                                # back plate starts here (at z = Z0 + RO)
    feats += [(u0 + (z - (Z0 + RO)), y, M3) for y, z in BOLTS_YZ]
    d.polygon([(0, -MAST_W / 2), (L, -MAST_W / 2), (L, MAST_W / 2), (0, MAST_W / 2)])
    for u, v, dia in feats:
        d.circle((u, v), dia / 2)
    bends = [arm_flat, arm_flat + BA, L - arm_flat - BA, L - arm_flat]
    for u in bends:
        d.line((u, -MAST_W / 2), (u, MAST_W / 2), "BEND")
    d.write(OUT / "quote" / "mast_flat.dxf")
    out["mast"] = rules(feats, bends, L, MAST_W, "mast")
    d = QP.Dxf()                                      # carriage: plate with two fork tabs below, v across
    plate_flat = CARR_H - RO
    tab = FORK_LEN + T - RO
    Lc = plate_flat + BA + tab
    pts = [(0, -CARR_W / 2), (plate_flat, -CARR_W / 2), (plate_flat, CARR_W / 2), (0, CARR_W / 2)]
    d.polygon(pts)
    for s in (1, -1):
        y0, y1 = s * FORK_Y - FORK_W / 2, s * FORK_Y + FORK_W / 2
        d.polygon([(plate_flat, y0), (Lc, y0), (Lc, y1), (plate_flat, y1)])
    feats = []
    for s in (1, -1):
        for hy in (-BLOCK["holes_y"] / 2, BLOCK["holes_y"] / 2):
            for hz in (-BLOCK["holes_z"] / 2, BLOCK["holes_z"] / 2):
                feats.append((CARR_H - (15.0 + BLOCK["len"] / 2 + hz), s * ROD_Y + hy, M4))
    feats += [(dz, hy, M3) for dz in (19.0, 12.0) for hy in (-6.0, 6.0)]
    for u, v, dia in feats:
        d.circle((u, v), dia / 2)
    e, r = (FL["slot_len"] - M3) / 2, M3 / 2                          # front laser slots, along u
    for sz in (-1, 1):
        uc = CARR_H - (FL["z"] + sz * FL["slot_c"])
        d.line((uc - e, r), (uc + e, r))
        d.line((uc - e, -r), (uc + e, -r))
        d.arc((uc + e, 0.0), r, -90, 90)
        d.arc((uc - e, 0.0), r, 90, 270)
        feats += [(uc + k * e, 0.0, M3) for k in (-1, 1)]               # slot ends count for the hole rules
    for s in (1, -1):
        for u in (plate_flat, plate_flat + BA):
            d.line((u, s * FORK_Y - FORK_W / 2), (u, s * FORK_Y + FORK_W / 2), "BEND")
    d.write(OUT / "quote" / "carriage_flat.dxf")
    out["carriage"] = rules(feats, [plate_flat, plate_flat + BA], plate_flat, CARR_W, "carriage")
    out["carriage"]["flat_mm"] = [round(Lc, 2), CARR_W]
    d = QP.Dxf()                                      # nut bracket: leg + arm
    leg_flat = NB_LEG - RO
    arm_flat = (g["car_face"] - T - RO) - extra["nut_arm_end_x"]
    Ln = leg_flat + BA + arm_flat
    feats = [(NB_LEG - dz, hy, M3) for dz in (19.0, 12.0) for hy in (-6.0, 6.0)]
    sx = leg_flat + BA + (g["car_face"] - T - RO - SCREW_X)
    feats.append((sx, 0.0, NUT["body_d"] + 0.3))
    feats += [(sx + NUT["pcd"] / 2 * math.cos(a), NUT["pcd"] / 2 * math.sin(a), M3)
              for a in (math.pi / 4, 3 * math.pi / 4, 5 * math.pi / 4, 7 * math.pi / 4)]
    d.polygon([(0, -12.0), (Ln, -12.0), (Ln, 12.0), (0, 12.0)])
    for u, v, dia in feats:
        d.circle((u, v), dia / 2)
    for u in (leg_flat, leg_flat + BA):
        d.line((u, -12.0), (u, 12.0), "BEND")
    d.write(OUT / "quote" / "nut_bracket_flat.dxf")
    out["nut_bracket"] = rules(feats, [leg_flat, leg_flat + BA], Ln, 24.0, "nut_bracket")
    return out


def rules(feats, bends, length, width, name):
    to_bend = min(min(abs(u - b) for b in bends) - dia / 2 for u, v, dia in feats)
    to_edge = min(min(u, length - u, width / 2 - abs(v)) - dia / 2 for u, v, dia in feats if u <= length)
    return {"flat_mm": [round(length, 2), width], "holes": len(feats), "min_hole_to_bend_mm": round(to_bend, 2),
            "min_hole_to_edge_mm": round(to_edge, 2),
            "ok": to_bend >= SPEC["sheet"]["min_hole_to_bend_mm"] and to_edge >= 2 * T}


def com(shape):
    if shape.ShapeType == "Compound" or len(shape.Solids) != 1:
        return shape.BoundBox.Center
    return shape.Solids[0].CenterOfMass


def main():
    doc = App.openDocument(str(OUT / "rover_base.FCStd"))
    base = {o.Name: o.Shape for o in doc.Objects if hasattr(o, "Shape") and not o.Shape.isNull()}
    c = {"lift_mm": LIFT}
    grid = {(f["y"], f["z"]) for f in FT.plate_features(SPEC) if f["face"] == "flange_F" and f["what"] == "pack grid M3"}
    c["bolts_on_flange_grid"] = all((y, z) in grid for y, z in BOLTS_YZ)
    positions = {}
    for label, dz in (("low", 0.0), ("high", LIFT)):
        s, kinds, mass, g, extra = build(dz)
        clash = {}
        for n, a in s.items():
            for m, b in list(base.items()) + [(k, v) for k, v in s.items() if k != n]:
                if m == n or not a.BoundBox.intersect(b.BoundBox):
                    continue
                pair = tuple(sorted((n, m)))
                if pair in (("lead_nut", "lead_screw"), ("bearing_L", "rod_L"), ("bearing_R", "rod_R"),
                            ("coupler", "lead_screw"), ("mast", "rod_L"), ("mast", "rod_R")):
                    continue                          # these parts are meant to fit into each other
                v = a.common(b).Volume
                if v > 1e-3:
                    clash["/".join(pair)] = round(v, 3)
        positions[label] = {"overlaps_mm3": clash,
                            "parts": {n: {"kind": kinds[n], "mass_g": round(mass[n], 1),
                                          "com_mm": [round(v, 1) for v in com(s[n])]} for n in s},
                            "fork_top_z_mm": round(g["car_bot"] + dz + T, 1),
                            "fork_centre_x_mm": round(g["car_face"] + T + FORK_LEN / 2, 1),
                            "nut_to_coupler_gap_mm": round(g["coupler_bot"] - (g["car_top"] + dz + NUT["flange_t"]), 2)}
        if label == "low":
            low_shapes, low_kinds, low_g, low_extra = s, kinds, g, extra
    c["positions"] = positions
    wheels = [b for m, b in base.items() if m.startswith("wheel_")]
    c["min_gap_to_wheels_mm"] = round(min(sh.distToShape(w)[0] for sh in low_shapes.values() for w in wheels), 1)
    c["fork_floor_gap_mm"] = FORK_Z
    c["geometry"] = {k: round(v, 2) for k, v in low_g.items()}
    c["geometry"].update({k: round(v, 2) for k, v in low_extra.items()})
    (OUT / "quote").mkdir(exist_ok=True)
    c["flats"] = flats(low_g, low_extra)
    pm = positions["low"]["parts"]
    c["pack_mass_g"] = round(sum(p["mass_g"] for n, p in pm.items() if not n.startswith("fork_laser"))
                             + 25.0, 1)                               # + driver, switches, wires, bolts
    # FYP Pro's front laser on the carriage: its beam must be clear ahead (300 mm, 3 mm tube) at both fork heights
    others = dict(base)
    beam = {}
    for label, dz in (("low", 0.0), ("high", LIFT)):
        s_, *_ = build(dz)
        o = fork_laser(low_g, dz)[2]
        tube = Part.makeCylinder(1.5, 300.0, V(o[0] + 0.5, o[1], o[2]), V(1, 0, 0))
        parts_ = {**others, **{n: sh for n, sh in s_.items() if not n.startswith("fork_laser")}}
        beam[label] = {"origin_mm": [round(v, 1) for v in o],
                       "blocked_by": [m for m, b in parts_.items()
                                      if tube.BoundBox.intersect(b.BoundBox) and tube.common(b).Volume > 1e-3]}
    c["fork_laser"] = {"beam": beam, "beam_above_fork_top_mm": round(FL["z"] - T, 1),
                       "carriage_half_width_mm": CARR_W / 2,
                       "mass_g": round(FL["mass_g"] + FL["bolts_g"], 1),
                       "note": "FYP Pro part moved from the deck bracket; not in the pack or lifted mass (under 2 % "
                               "of the 300 g load)"}
    c["lifted_mass_g"] = round(sum(pm[n]["mass_g"] for n in ("carriage", "bearing_L", "bearing_R", "nut_bracket",
                                                            "lead_nut")), 1)
    c["all_pass"] = (c["bolts_on_flange_grid"] and not positions["low"]["overlaps_mm3"]
                     and not positions["high"]["overlaps_mm3"] and positions["high"]["nut_to_coupler_gap_mm"] >= 1.0
                     and c["min_gap_to_wheels_mm"] >= 5.0 and all(f["ok"] for f in c["flats"].values())
                     and not any(b["blocked_by"] for b in beam.values()))
    out = App.newDocument("forklift")
    for n, sh in list(base.items()) + list(low_shapes.items()):
        out.addObject("Part::Feature", n).Shape = sh
    out.recompute()
    out.saveAs(str(OUT / "forklift.FCStd"))
    Part.makeCompound(list(low_shapes.values())).exportStep(str(OUT / "forklift.step"))
    parts = json.loads((OUT / "parts_map.json").read_text(encoding="utf-8"))
    for n in low_shapes:
        parts[n] = {"stage": 9, "kind": low_kinds[n], "joint": None}
    (OUT / "forklift_parts_map.json").write_text(json.dumps(parts, indent=0), encoding="utf-8")
    (OUT / "forklift_checks.json").write_text(json.dumps(c, indent=1), encoding="utf-8")
    print(json.dumps({k: v for k, v in c.items() if k != "positions"}, indent=1))
    for lab in ("low", "high"):
        print(lab, positions[lab]["overlaps_mm3"], positions[lab]["fork_top_z_mm"], positions[lab]["nut_to_coupler_gap_mm"])


main()
