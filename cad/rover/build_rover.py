"""Rover base body CAD, CP-2 of product/rover/PLAN.md (D-021): 2 mm mild steel tray + top deck, motors, wheels, boards.

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/build_rover.py
Reads cad/rover/rover.json. Writes cad/rover/out/:
    rover_base.FCStd / .step    the base assembly
    rover_checks.json           overlaps, bend rules, hole-to-bend distances, pack grid, mass and centre of mass
    rover_viewer.json           meshes with an assembled pose and a laid-out ("in the box") pose for the 3D viewer

Frame: x forward, y left, z up, origin at the body centre on the ground. Sheet parts are modelled bent (flat plates
joined by quarter-round bends, inner radius from rover.json "sheet"); CP-3 unfolds them for the steel shop.

Parts:
  tray   one sheet: floor, 2 side walls with inward top lips, 2 end walls (front and rear). Corners left open.
  deck   flat top plate on the lips: the pack hole grid (M3 clearance, 20 mm pitch) and a cable hole.
Board sizes and masses are Assumptions from rover.json until CP-4 picks the parts.
"""
import json
import math
from itertools import combinations
from pathlib import Path

import FreeCAD as App
import Part

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
SPEC = json.loads((HERE / "rover.json").read_text(encoding="utf-8"))
V = App.Vector

S, B, F, D, MM = SPEC["sheet"], SPEC["body"], SPEC["frame"], SPEC["drive"], SPEC["motor_mount"]
T, RI = S["thickness_mm"], S["inner_bend_radius_mm"]
RO = RI + T
L, W = B["length_mm"], B["outer_width_mm"]
Z0 = S["ground_clearance_mm"]                  # floor underside
ZTOP = Z0 + B["wall_height_mm"]                # top of walls and lips
HX, HY = L / 2, W / 2
GAP = S["corner_gap_mm"]
LIP = S["lip_flange_mm"]
PITCH = SPEC["pack_interface"]["pitch_mm"]
M3 = 3.2
WHEEL_R = D["wheel_diameter_mm"] / 2
AXLE_Z = WHEEL_R
AX = MM["axle_x_mm"]
LIP_BOLT_Y = 70.0                             # deck-to-lip bolt line, 6.4 mm from the lip bend
STEEL = SPEC["materials"][B["material"]]["density_g_cm3"] / 1000.0   # g per mm3


def box(x0, y0, z0, dx, dy, dz):
    return Part.makeBox(dx, dy, dz, V(x0, y0, z0))


def cyl(r, h, base, axis):
    return Part.makeCylinder(r, h, V(*base), V(*axis))


def quarter(centre, axis, length, quad_box):
    """Bend: quarter of a tube (inner RI, outer RO) along `axis`, kept inside `quad_box`."""
    tube = cyl(RO, length, centre, axis).cut(cyl(RI, length, centre, axis))
    return tube.common(quad_box)


def stadium(cx, cz, length, height, y0, thick):
    """Slot along x in a plate normal to y (side wall)."""
    r = height / 2
    s = box(cx - length / 2 + r, y0, cz - r, length - height, thick, height)
    s = s.fuse(cyl(r, thick, (cx - length / 2 + r, y0, cz), (0, 1, 0)))
    return s.fuse(cyl(r, thick, (cx + length / 2 - r, y0, cz), (0, 1, 0)))


# ---------------------------------------------------------------- sheet parts
def build_tray():
    xf, yf = HX - RO, HY - RO                        # flat floor ends at the bend tangent lines
    zb = Z0 + RO                                     # wall flat starts here
    zl = ZTOP - RO                                   # lip bend starts here
    parts = [box(-xf, -yf, Z0, 2 * xf, 2 * yf, T)]   # floor
    holes, bends = [], []
    for sy in (1, -1):                               # side walls (left +y, right -y)
        yc = sy * yf
        qb = box(-xf, min(yc, yc + sy * RO), Z0, 2 * xf, RO, RO)
        parts.append(quarter((-xf, yc, zb), (1, 0, 0), 2 * xf, qb))
        y_wall = sy * (HY - T) if sy > 0 else -HY
        parts.append(box(-xf, y_wall, zb, 2 * xf, T, zl - zb))
        qb2 = box(-xf, min(yc, yc + sy * RO), zl, 2 * xf, RO, RO)
        parts.append(quarter((-xf, yc, zl), (1, 0, 0), 2 * xf, qb2))
        y_lip0 = yc - sy * (LIP - RO)                # lip inner edge
        parts.append(box(-xf, min(y_lip0, yc), ZTOP - T, 2 * xf, abs(yc - y_lip0), T))
        bends.append({"name": f"floor_to_side_{'L' if sy > 0 else 'R'}", "inner_radius": RI,
                      "flange_mm": ZTOP - Z0})
        bends.append({"name": f"side_to_lip_{'L' if sy > 0 else 'R'}", "inner_radius": RI, "flange_mm": LIP})
    ye = yf - GAP                                    # end walls stop short of the side walls (corner gap)
    for sx in (1, -1):                               # end walls (front +x, rear -x)
        xc = sx * xf
        qb = box(min(xc, xc + sx * RO), -ye, Z0, RO, 2 * ye, RO)
        parts.append(quarter((xc, -ye, zb), (0, 1, 0), 2 * ye, qb))
        x_wall = HX - T if sx > 0 else -HX
        parts.append(box(x_wall, -ye, zb, T, 2 * ye, ZTOP - zb))
        bends.append({"name": f"floor_to_{'front' if sx > 0 else 'rear'}", "inner_radius": RI,
                      "flange_mm": ZTOP - Z0})
    tray = parts[0].fuse(parts[1:]).removeSplitter()

    # --- holes: (shape, face, distance from the nearest bend tangent line to the hole edge)
    def add(shape, face, edge_to_bend):
        holes.append({"face": face, "edge_to_bend_mm": round(edge_to_bend, 2)})
        return shape
    cutters = []
    for sy in (1, -1):                               # side walls: motor boss holes, motor screws, wire window
        y0 = HY - T if sy > 0 else -HY
        for sx in (1, -1):
            x = sx * AX
            cutters.append(add(cyl(MM["output_boss_diameter_mm"] / 2 + 0.5, T, (x, y0, AXLE_Z), (0, 1, 0)),
                               "side", AXLE_Z - (MM["output_boss_diameter_mm"] / 2 + 0.5) - zb))
            for dx in (-MM["face_hole_spacing_mm"] / 2, MM["face_hole_spacing_mm"] / 2):
                cutters.append(add(cyl(M3 / 2, T, (x + dx, y0, AXLE_Z), (0, 1, 0)), "side",
                                   AXLE_Z - M3 / 2 - zb))
        cutters.append(add(stadium(0.0, 40.0, 100.0, 22.0, y0, T), "side",
                           min(40.0 - 11.0 - zb, zl - (40.0 + 11.0))))
    for sx, name in ((1, "front"), (-1, "rear")):     # end walls: pack grid (rear: switch cut-out instead of 2 holes)
        x0 = HX - T if sx > 0 else -HX
        for y in [PITCH * k for k in range(-3, 4)]:
            for z in (30.0, 50.0):
                if name == "rear" and abs(y + 40.0) < 1:
                    continue
                cutters.append(add(cyl(M3 / 2, T, (x0, y, z), (1, 0, 0)), name,
                                   min(z - M3 / 2 - zb, ye - (abs(y) + M3 / 2))))
        if name == "rear":
            cutters.append(add(box(x0, -40.0 - 9.5, 40.0 - 6.5, T, 19.0, 13.0), "rear_switch", 40.0 - 6.5 - zb))
    for x in [PITCH * k for k in range(-2, 3)]:      # floor: electronics grid
        for y in [PITCH * k for k in range(-3, 4)]:
            cutters.append(add(cyl(M3 / 2, T, (x, y, Z0), (0, 0, 1)), "floor",
                               min(xf - abs(x), yf - abs(y)) - M3 / 2))
    for sx in (1, -1):                               # floor: motor wire slots
        cutters.append(add(box(sx * 50.0 - 6.0, -30.0, Z0, 12.0, 60.0, T), "floor", xf - 56.0))
    for sy in (1, -1):                               # lips: deck bolts
        for x in (-80.0, -40.0, 0.0, 40.0, 80.0):
            cutters.append(add(cyl(M3 / 2, T, (x, sy * LIP_BOLT_Y, ZTOP - T), (0, 0, 1)), "lip",
                               yf - LIP_BOLT_Y - M3 / 2))
    tray = tray.cut(Part.makeCompound(cutters))
    return tray, bends, holes


def build_deck():
    deck = box(-HX, -HY, ZTOP, L, W, T)
    cutters, grid = [cyl(12.0, T, (0, 0, ZTOP), (0, 0, 1))], []
    for x in [PITCH * k for k in range(-5, 6)]:
        for y in [PITCH * k for k in range(-3, 4)]:
            if math.hypot(x, y) < 15.0:
                continue
            cutters.append(cyl(M3 / 2, T, (x, y, ZTOP), (0, 0, 1)))
            grid.append((x, y))
    for sy in (1, -1):
        for x in (-80.0, -40.0, 0.0, 40.0, 80.0):
            cutters.append(cyl(M3 / 2, T, (x, sy * LIP_BOLT_Y, ZTOP), (0, 0, 1)))
    return deck.cut(Part.makeCompound(cutters)), grid


# ---------------------------------------------------------------- bought parts (simple shapes)
def bought_parts():
    p, mass = {}, {}
    ml = D["motor_length_with_encoder_mm"]
    for sx, fx in ((1, "F"), (-1, "R")):
        for sy, fy in ((1, "L"), (-1, "R")):
            x = sx * AX
            y_in = sy * (HY - T)                     # gearbox face on the wall's inner face
            base = (x, y_in, AXLE_Z) if sy < 0 else (x, y_in - ml, AXLE_Z)
            p[f"motor_{fx}{fy}"] = cyl(MM["gearbox_diameter_mm"] / 2, ml, base, (0, 1, 0))
            mass[f"motor_{fx}{fy}"] = D["motor_mass_g"]
            y_w0 = sy * (HY + MM["hub_gap_mm"])
            wbase = (x, y_w0, AXLE_Z) if sy > 0 else (x, y_w0 - D["wheel_width_mm"], AXLE_Z)
            wheel = cyl(WHEEL_R, D["wheel_width_mm"], wbase, (0, 1, 0))
            shaft_len = HY + MM["hub_gap_mm"] + D["wheel_width_mm"] - (HY - T)
            sbase = (x, HY - T, AXLE_Z) if sy > 0 else (x, -(HY - T) - shaft_len, AXLE_Z)
            shaft = cyl(MM["shaft_diameter_mm"] / 2, shaft_len, sbase, (0, 1, 0))
            p[f"wheel_{fx}{fy}"] = wheel.cut(shaft)
            p[f"motor_{fx}{fy}_shaft"] = shaft
            mass[f"wheel_{fx}{fy}"] = D["wheel_mass_g"]
            mass[f"motor_{fx}{fy}_shaft"] = 0.0
    zf = Z0 + T
    e, b = SPEC["electronics"], SPEC["battery"]
    p["battery_holder"] = box(-38.5, -62.0, zf, 77.0, 41.0, 21.0)
    mass["battery_holder"] = b["series"] * b["cell_mass_g"] + b["holder_mass_g"]
    so = 6.0
    boards = {"esp32_s3": (-34.5, 25.0, 69.0, 26.0, 12.0, e["controller"]["mass_g"]),
              "driver_1": (-48.0, -18.0, 43.0, 40.0, 15.0, e["motor_drivers"]["mass_g"] / 2),
              "driver_2": (5.0, -18.0, 43.0, 40.0, 15.0, e["motor_drivers"]["mass_g"] / 2)}
    for n, (x0, y0, dx, dy, dz, m) in boards.items():
        p[n] = box(x0, y0, zf + so, dx, dy, dz)
        mass[n] = m
        for i, (cx, cy) in enumerate(((x0 + 3, y0 + 3), (x0 + dx - 3, y0 + 3), (x0 + 3, y0 + dy - 3),
                                      (x0 + dx - 3, y0 + dy - 3))):
            p[f"{n}_standoff_{i}"] = cyl(2.5, so, (cx, cy, zf), (0, 0, 1))
            mass[f"{n}_standoff_{i}"] = 1.0
    p["regulator_5v"] = box(38.0, 55.0, zf, 22.0, 17.0, 8.0)
    mass["regulator_5v"] = e["logic_regulator"]["mass_g"]
    p["bms"] = box(-60.0, 55.0, zf, 45.0, 16.0, 4.0)
    mass["bms"] = e["protection"]["mass_g"] * 0.5
    p["switch"] = box(-HX + T, -40.0 - 9.5, 40.0 - 6.5, 15.0, 19.0, 13.0)
    mass["switch"] = e["protection"]["mass_g"] * 0.5
    return p, mass


# ---------------------------------------------------------------- checks
def overlaps(shapes, allow=()):
    bad = {}
    for a, b in combinations(shapes, 2):
        if (a, b) in allow or (b, a) in allow:
            continue
        if not shapes[a].BoundBox.intersect(shapes[b].BoundBox):
            continue
        v = shapes[a].common(shapes[b]).Volume
        if v > 1.0:
            bad[f"{a} x {b}"] = round(v, 1)
    return bad


def main():
    OUT.mkdir(exist_ok=True)
    tray, bends, holes = build_tray()
    deck, grid = build_deck()
    parts, mass = bought_parts()
    shapes = {"tray": tray, "deck": deck, **parts}
    mass["tray"] = tray.Volume * STEEL
    mass["deck"] = deck.Volume * STEEL
    e = SPEC["electronics"]
    extra_g = e["wiring_and_connectors_g"] + e["fasteners_g"]   # spread: placed at the body centre

    c = {}
    c["overlaps_mm3"] = overlaps(shapes)
    c["bends"] = bends
    c["bends_ok"] = all(b["inner_radius"] >= T and b["flange_mm"] >= S["min_flange_mm"] for b in bends)
    worst_hole = min(holes, key=lambda h: h["edge_to_bend_mm"])
    c["hole_to_bend_min_mm"] = worst_hole
    c["holes_ok"] = worst_hole["edge_to_bend_mm"] >= S["min_hole_to_bend_mm"]
    xs = sorted({g[0] for g in grid})
    c["deck_grid_pitch_mm"] = round(xs[1] - xs[0], 3)
    c["deck_grid_holes"] = len(grid)
    c["grid_ok"] = abs(c["deck_grid_pitch_mm"] - PITCH) < 1e-6
    c["ground_clearance_mm"] = round(tray.BoundBox.ZMin, 2)
    c["wheels_on_ground"] = all(abs(shapes[n].BoundBox.ZMin) < 0.01 for n in shapes if n.startswith("wheel_"))
    c["track_mm"] = round(shapes["wheel_FL"].BoundBox.Center.y - shapes["wheel_FR"].BoundBox.Center.y, 2)
    c["wheelbase_mm"] = round(shapes["wheel_FL"].BoundBox.Center.x - shapes["wheel_RL"].BoundBox.Center.x, 2)
    c["geometry_matches_spec"] = (abs(c["track_mm"] - F["track_mm"]) < 0.01
                                  and abs(c["wheelbase_mm"] - F["wheelbase_mm"]) < 0.01)

    c["sheet_solids"] = {"tray": len(tray.Solids), "deck": len(deck.Solids)}
    total = sum(mass.values()) + extra_g
    com = V(0, 0, 0)
    for n, m in mass.items():
        if n in ("tray", "deck"):
            for s in shapes[n].Solids:
                com += s.CenterOfMass * (s.Volume * STEEL)
        else:
            com += shapes[n].BoundBox.Center * m
    com += V(0, 0, Z0 + 20.0) * extra_g
    com = com * (1.0 / total)
    sizing = json.loads((HERE.parents[1] / "sim" / "out" / "rover_sizing.json").read_text(encoding="utf-8"))
    cp1_total = sizing["configs"]["base"]["mass"]["total_g"]
    cp1_body = sizing["configs"]["base"]["mass"]["parts_g"]["body"]
    c["mass_g"] = {"tray": round(mass["tray"], 1), "deck": round(mass["deck"], 1),
                   "body_cad": round(mass["tray"] + mass["deck"], 1), "body_cp1": cp1_body,
                   "robot_cad": round(total, 1), "robot_cp1": cp1_total,
                   "robot_diff_pct": round(100 * (total - cp1_total) / cp1_total, 1)}
    c["mass_within_10pct"] = abs(c["mass_g"]["robot_diff_pct"]) <= 10.0
    c["com_mm"] = [round(com.x, 1), round(com.y, 1), round(com.z, 1)]
    c["com_within_10pct"] = abs(com.x) <= 0.1 * F["wheelbase_mm"] and abs(com.y) <= 0.1 * F["track_mm"]
    c["all_pass"] = (not c["overlaps_mm3"] and c["bends_ok"] and c["holes_ok"] and c["grid_ok"]
                     and c["wheels_on_ground"] and c["geometry_matches_spec"] and c["mass_within_10pct"]
                     and c["com_within_10pct"])

    doc = App.newDocument("rover_base")
    for n, s in shapes.items():
        doc.addObject("Part::Feature", n).Shape = s
    doc.recompute()
    doc.saveAs(str(OUT / "rover_base.FCStd"))
    Part.makeCompound(list(shapes.values())).exportStep(str(OUT / "rover_base.step"))
    (OUT / "rover_checks.json").write_text(json.dumps(c, indent=2), encoding="utf-8")
    write_viewer(shapes)
    print(json.dumps({k: c[k] for k in ("sheet_solids", "overlaps_mm3", "bends_ok", "holes_ok", "hole_to_bend_min_mm", "grid_ok",
                                        "ground_clearance_mm", "wheels_on_ground", "geometry_matches_spec",
                                        "mass_g", "com_mm", "all_pass")}, indent=1))


# ---------------------------------------------------------------- 3D viewer data
VIEW = [  # label, names, colour, count, in_kit, turn-flat rotation
    ("Steel tray, 2 mm, bent", ["tray"], "#5d6b75", 1, True, None),
    ("Top deck, pack hole grid", ["deck"], "#7f8d97", 1, True, None),
    ("Geared motor with encoder", ["motor_FL", "motor_FL_shaft"], "#2c7a4b", 4, True, None),
    ("Geared motor with encoder", ["motor_FR", "motor_FR_shaft"], "#2c7a4b", 0, True, None),
    ("Geared motor with encoder", ["motor_RL", "motor_RL_shaft"], "#2c7a4b", 0, True, None),
    ("Geared motor with encoder", ["motor_RR", "motor_RR_shaft"], "#2c7a4b", 0, True, None),
    ("65 mm wheel", ["wheel_FL"], "#2b2b2b", 4, True, ((1, 0, 0), 90)),
    ("65 mm wheel", ["wheel_FR"], "#2b2b2b", 0, True, ((1, 0, 0), 90)),
    ("65 mm wheel", ["wheel_RL"], "#2b2b2b", 0, True, ((1, 0, 0), 90)),
    ("65 mm wheel", ["wheel_RR"], "#2b2b2b", 0, True, ((1, 0, 0), 90)),
    ("2 x 18650 holder (cells bought locally)", ["battery_holder"], "#c8a227", 1, True, None),
    ("ESP32-S3 board", ["esp32_s3"], "#2a4f9a", 1, True, None),
    ("Motor driver", ["driver_1"], "#b03a2e", 2, True, None),
    ("Motor driver", ["driver_2"], "#b03a2e", 0, True, None),
    ("5 V regulator", ["regulator_5v"], "#6a3d9a", 1, True, None),
    ("Battery protection board", ["bms"], "#1f6f5c", 1, True, None),
    ("Power switch", ["switch"], "#222222", 1, True, None),
]


def write_viewer(shapes):
    pieces = list(VIEW)
    so = sorted(n for n in shapes if "_standoff_" in n)
    for i, n in enumerate(so):
        pieces.append(("Nylon standoff, 6 mm", [n], "#e8e8e8", len(so) if i == 0 else 0, True, None))
    tray_bb = shapes["tray"].BoundBox
    cx, cy, row_d = tray_bb.XMin, tray_bb.YMin - 50.0, 0.0
    out = []
    for idx, (label, names, colour, count, in_kit, turn) in enumerate(pieces):
        ss = [shapes[n] for n in names]
        bb = App.BoundBox()
        for s in ss:
            bb.add(s.BoundBox)
        centre = bb.Center
        rot = App.Rotation(V(*turn[0]), turn[1]) if turn else App.Rotation()
        comp = Part.makeCompound([s.copy() for s in ss])
        comp.Placement = App.Placement(V(), rot).multiply(comp.Placement)
        rb = comp.BoundBox
        if idx == 0:
            laid = centre
        elif idx == 1:                               # deck laid flat beside the tray
            laid = V(tray_bb.XMax + 30.0 + rb.XLength / 2, 0.0, rb.ZLength / 2)
        else:
            if cx + rb.XLength > tray_bb.XMax + 30.0 + L:
                cx, cy, row_d = tray_bb.XMin, cy - row_d - 15.0, 0.0
            laid = V(cx + rb.XLength / 2, cy - rb.YLength / 2, rb.ZLength / 2)
            cx += rb.XLength + 15.0
            row_d = max(row_d, rb.YLength)
        pts, tris = [], []
        for s in ss:
            p, t = s.tessellate(0.2)
            off = len(pts)
            pts += [[round(v.x - centre.x, 2), round(v.y - centre.y, 2), round(v.z - centre.z, 2)] for v in p]
            tris += [[a + off, b + off, c + off] for a, b, c in t]
        out.append({"label": label, "colour": colour, "count": count, "in_kit": in_kit,
                    "assembled": [round(centre.x, 2), round(centre.y, 2), round(centre.z, 2)],
                    "laid_out": [round(laid.x, 2), round(laid.y, 2), round(laid.z, 2)],
                    "laid_quat": [round(v, 6) for v in rot.Q], "pts": pts, "tris": tris})
    data = {"units": "mm", "up": "z", "pieces": out,
            "note": "Concept CAD, not built or tested yet. Board sizes are typical outlines. Screws, nuts and wires are not drawn."}
    (OUT / "rover_viewer.json").write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")


main()
