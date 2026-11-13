"""FYP Pro laser sensor bracket (CP-P5, D-023): one bent 2 mm steel part on the top deck's front, with three tabs
bent up 90 degrees that hold the 3 VL53L0X laser distance sensors facing front, front-left (+45 deg) and
front-right (-45 deg).

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/build_laser_bracket.py
Reads rover.json, features.py and out/rover_base.FCStd (and out/forklift.FCStd for the view check). Writes
cad/rover/out/:
    laser_bracket.FCStd / .step          the bracket and sensors on the base
    laser_checks.json                    grid match, beam directions and height, clearances, hole rules, mass
    quote/laser_bracket_flat.dxf         flat pattern (layers CUT and BEND) for the steel quote
    quote/laser_bracket.step             the bracket on its own
    laser_parts_map.json                 stage/kind of every part (render_steps.py draws the manual picture)
Base polygon and tabs: Claude's CP-P5 layout. Sensor board size and hole spacing are Assumptions (Cytron's VL53L0X
V2 listing has no drawing): the tab holes are slots so 14-26 mm hole spacing fits; measure before ordering steel.
With the forklift fitted, the front sensor moves to the fork carriage (the mast blocks it here); the bracket stays.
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
HX, ZD = G["hx"], G["zd"]
Z_TOP = ZD + T                       # deck top
STEEL = SPEC["materials"][SPEC["body"]["material"]]["density_g_cm3"] / 1000.0
M3 = 3.2

# Base polygon on the deck (robot x, y), counter-clockwise. Edges 1, 2, 3 carry tabs.
BASE = [(74.0, -34.0), (88.0, -34.0), (108.0, -14.0), (108.0, 14.0), (88.0, 34.0), (74.0, 34.0)]
TAB_EDGES = {1: "front-right", 2: "front", 3: "front-left"}    # edge i runs BASE[i] -> BASE[i+1]
TAB_H = 22.0                         # tab top above the deck top (outer)
INSET = 3.0                          # tab ends stop this far from the corners (bend relief)
BOLTS = [(80.0, -20.0), (80.0, 0.0), (80.0, 20.0)]            # deck grid holes used (bolt down, nut under the deck)
SENSOR = {"w": 25.0, "h": 10.7, "pcb": 1.6, "chip": 2.0, "mass_g": 1.5, "hole_dx": 10.0}   # Assumption (GY-530 type)
SENSOR_Z = Z_TOP + 12.0              # sensor board centre height (beam height above the deck: about 12 mm)
SLOT = {"centre": 10.0, "len": 6.0}  # slot centres +/-10 mm along the tab, 6 mm long: fits 14-26 mm hole spacing


def edge(i):
    a, b = BASE[i], BASE[(i + 1) % len(BASE)]
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    d = ((b[0] - a[0]) / L, (b[1] - a[1]) / L)
    n = (d[1], -d[0])                # outward normal for a counter-clockwise polygon
    return a, b, L, d, n


def build():
    shapes, kinds = {}, {}
    base = Part.Face(Part.makePolygon([V(x, y, Z_TOP) for x, y in BASE] + [V(*BASE[0], Z_TOP)])).extrude(V(0, 0, T))
    tabs, sensors, beams = [], {}, {}
    for i, name in TAB_EDGES.items():
        a, b, L, d, n = edge(i)
        s0, s1 = INSET, L - INSET
        p0 = (a[0] + d[0] * s0, a[1] + d[1] * s0)
        # tab: from the outer mould line inward by T, length s1 - s0, height TAB_H
        pts = [V(p0[0], p0[1], Z_TOP), V(p0[0] + d[0] * (s1 - s0), p0[1] + d[1] * (s1 - s0), Z_TOP)]
        pts += [V(pts[1].x - n[0] * T, pts[1].y - n[1] * T, Z_TOP), V(p0[0] - n[0] * T, p0[1] - n[1] * T, Z_TOP)]
        tab = Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(0, 0, TAB_H))
        mid = (a[0] + d[0] * L / 2, a[1] + d[1] * L / 2)
        slots = []
        for sgn in (-1, 1):
            c = (mid[0] + d[0] * sgn * SLOT["centre"], mid[1] + d[1] * sgn * SLOT["centre"])
            core = Part.makeBox(SLOT["len"] - M3, T + 0.2, M3, V(-(SLOT["len"] - M3) / 2, -0.1, -M3 / 2))
            ends = [Part.makeCylinder(M3 / 2, T + 0.2, V(sx * (SLOT["len"] - M3) / 2, -0.1, 0), V(0, 1, 0))
                    for sx in (-1, 1)]
            cutter = core.fuse(ends)
            ang = math.degrees(math.atan2(d[1], d[0]))
            cutter.Placement = App.Placement(V(c[0] - n[0] * T, c[1] - n[1] * T, SENSOR_Z),
                                             App.Rotation(V(0, 0, 1), ang))
            slots.append(cutter)
        tabs.append(tab.cut(Part.makeCompound(slots)))
        # sensor board on the tab's outer face, chip facing out
        ang = math.degrees(math.atan2(d[1], d[0]))
        board = Part.makeBox(SENSOR["w"], SENSOR["pcb"], SENSOR["h"], V(-SENSOR["w"] / 2, 0, -SENSOR["h"] / 2))
        board = board.fuse(Part.makeBox(4.4, SENSOR["chip"], 2.4, V(-2.2, SENSOR["pcb"], -1.2)))
        # Turn the board so its local +y (chip side) points along the outward normal n: a z-rotation by
        # atan2(-d1, -d0) maps local y to n (and local x to -d, which does not matter: the board is symmetric).
        board.Placement = App.Placement(V(mid[0], mid[1], SENSOR_Z),
                                        App.Rotation(V(0, 0, 1), math.degrees(math.atan2(-d[1], -d[0]))))
        sensors[f"laser_{name.replace('-', '_')}"] = board
        beams[name] = {"origin": [round(mid[0] + n[0] * (SENSOR["pcb"] + SENSOR["chip"]), 2),
                                  round(mid[1] + n[1] * (SENSOR["pcb"] + SENSOR["chip"]), 2), round(SENSOR_Z, 2)],
                       "dir_deg": round(math.degrees(math.atan2(n[1], n[0])), 1)}
    bracket = base.fuse(tabs).removeSplitter()
    bracket = bracket.cut(Part.makeCompound([Part.makeCylinder(M3 / 2, T, V(x, y, Z_TOP), V(0, 0, 1))
                                             for x, y in BOLTS]))
    shapes["laser_bracket"] = bracket
    kinds["laser_bracket"] = "Laser sensor bracket"
    for k, s in sensors.items():
        shapes[k] = s
        kinds[k] = "VL53L0X laser sensor"
    # hardware: 3 bolts down through bracket and deck, nuts under the deck (washers both sides), modelled simply
    for j, (x, y) in enumerate(BOLTS):
        head = Part.makeCylinder(3.2, 2.0 + 1.3, V(x, y, Z_TOP + T))
        shank = Part.makeCylinder(1.5, 10.0, V(x, y, Z_TOP + T - 10.0))
        nut = Part.makeCylinder(3.2, 2.4 + 1.3, V(x, y, ZD - 3.7))
        shapes[f"laser_bolt_{j}"] = head.fuse(shank).fuse(nut)
        kinds[f"laser_bolt_{j}"] = "M3 x 10 bolt, nut, washers"
    return shapes, kinds, beams


def flat_pattern():
    """Flat outline (u, v = robot x, y of the base) with the 3 tabs unfolded outward, reliefs and slots."""
    ba = QP.bend_allowance(SPEC)
    flap_end = -RO + ba + (TAB_H - RO)          # from the outer mould line, outward
    relief = RO + 0.5
    pts, bends, feats = [], [], []
    for i in range(len(BASE)):
        a, b, L, d, n = edge(i)
        pts.append(a)
        if i not in TAB_EDGES:
            continue

        def P(s, o):
            return (a[0] + d[0] * s + n[0] * o, a[1] + d[1] * s + n[1] * o)
        pts += [P(INSET - T, 0), P(INSET - T, -relief), P(INSET, -relief), P(INSET, flap_end),
                P(L - INSET, flap_end), P(L - INSET, -relief), P(L - INSET + T, -relief), P(L - INSET + T, 0)]
        for o in (-RO, -RO + ba):
            bends.append((P(INSET, o), P(L - INSET, o)))
        hole_o = -RO + ba + (SENSOR_Z - Z_TOP - RO)
        for sgn in (-1, 1):
            feats.append({"c": P(L / 2 + sgn * SLOT["centre"], hole_o), "d": d, "edge": i})
    d_ = QP.Dxf()
    d_.polygon(pts)
    for a, b in bends:
        d_.line(a, b, "BEND")
    r, s = M3 / 2, (SLOT["len"] - M3) / 2
    for f in feats:                               # slot along the tab (direction d), drawn with lines and arcs
        (cx, cy), (dx, dy) = f["c"], f["d"]
        nx, ny = -dy, dx
        e0 = (cx - dx * s, cy - dy * s)
        e1 = (cx + dx * s, cy + dy * s)
        d_.line((e0[0] + nx * r, e0[1] + ny * r), (e1[0] + nx * r, e1[1] + ny * r))
        d_.line((e0[0] - nx * r, e0[1] - ny * r), (e1[0] - nx * r, e1[1] - ny * r))
        ang = math.degrees(math.atan2(dy, dx))
        d_.arc(e1, r, ang - 90, ang + 90)
        d_.arc(e0, r, ang + 90, ang + 270)
    for x, y in BOLTS:
        d_.circle((x, y), M3 / 2)
    (OUT / "quote").mkdir(exist_ok=True)
    d_.write(OUT / "quote" / "laser_bracket_flat.dxf")
    # rules: slot edge to bend end line, bolt hole to base edge and to bend start lines
    to_bend = SENSOR_Z - Z_TOP - RO - r          # slot edge above the bend's end (upright flat side)
    to_bend_bolts = min(abs((x - edge(i)[0][0]) * edge(i)[4][0] + (y - edge(i)[0][1]) * edge(i)[4][1]) - RO - r
                        for x, y in BOLTS for i in TAB_EDGES)
    to_edge = min(min(abs((x - edge(i)[0][0]) * edge(i)[4][0] + (y - edge(i)[0][1]) * edge(i)[4][1])
                      for i in range(len(BASE))) - r for x, y in BOLTS)
    top_margin = TAB_H - (SENSOR_Z - Z_TOP) - r
    poly = Part.Face(Part.makePolygon([V(u, v, 0) for u, v in pts] + [V(*pts[0], 0)]))
    area = poly.Area - len(BOLTS) * math.pi * r * r - len(feats) * (math.pi * r * r + 2 * s * M3)
    return {"outline_points": len(pts), "bend_allowance_mm": round(ba, 3), "slots": len(feats),
            "min_slot_to_bend_mm": round(to_bend, 2), "min_bolt_to_bend_mm": round(to_bend_bolts, 2),
            "min_hole_to_edge_mm": round(min(to_edge, top_margin), 2), "flat_mass_g": round(area * T * STEEL, 1),
            "flat_bbox_mm": [round(poly.BoundBox.XLength, 1), round(poly.BoundBox.YLength, 1)]}


def main():
    shapes, kinds, beams = build()
    doc = App.openDocument(str(OUT / "rover_base.FCStd"))
    base = {o.Name: o.Shape for o in doc.Objects if hasattr(o, "Shape") and not o.Shape.isNull()}
    c = {}
    grid = {(f["x"], f["y"]) for f in FT.deck_features(SPEC) if f["what"] == "pack grid M3"}
    c["bolts_on_deck_grid"] = all(b in grid for b in BOLTS)
    clash = {}
    for n, s in shapes.items():
        for m, b in base.items():
            if m == "top_deck" and n.startswith("laser_bolt"):
                continue                                  # bolts pass through the deck holes by design
            if s.BoundBox.intersect(b.BoundBox):
                v = s.common(b).Volume
                if v > 1e-3:
                    clash[f"{n}/{m}"] = round(v, 3)
    c["overlaps_mm3"] = clash
    c["inside_deck"] = all(x <= HX and abs(y) <= G["hy"] for x, y in BASE)
    c["beams"] = beams
    dirs = sorted(b["dir_deg"] for b in beams.values())
    c["beam_dirs_ok"] = dirs == [-45.0, 0.0, 45.0]
    c["beam_height_above_deck_mm"] = round(SENSOR_Z - Z_TOP, 1)
    # nothing of the base may sit in the first 300 mm of each beam (a 3 mm tube along the axis)
    blocked = {}
    for name, bm in beams.items():
        o, a = bm["origin"], math.radians(bm["dir_deg"])
        tube = Part.makeCylinder(1.5, 300.0, V(o[0] + 0.5 * math.cos(a), o[1] + 0.5 * math.sin(a), o[2]),
                                 V(math.cos(a), math.sin(a), 0))
        hits = [m for m, b in base.items() if tube.BoundBox.intersect(b.BoundBox) and tube.common(b).Volume > 1e-3]
        if hits:
            blocked[name] = hits
    c["beams_clear_of_base"] = blocked
    fk = OUT / "forklift.FCStd"
    c["beams_blocked_by_forklift"] = {}
    if fk.exists():
        fdoc = App.openDocument(str(fk))
        fparts = {o.Name: o.Shape for o in fdoc.Objects if hasattr(o, "Shape") and not o.Shape.isNull()
                  and o.Name not in base}
        for name, bm in beams.items():
            o, a = bm["origin"], math.radians(bm["dir_deg"])
            tube = Part.makeCylinder(1.5, 300.0, V(o[0] + 0.5 * math.cos(a), o[1] + 0.5 * math.sin(a), o[2]),
                                     V(math.cos(a), math.sin(a), 0))
            hits = [m for m, b in fparts.items() if tube.BoundBox.intersect(b.BoundBox) and tube.common(b).Volume > 1e-3]
            if hits:
                c["beams_blocked_by_forklift"][name] = hits
        # The front sensor stands 0.4 mm from the mast (its bolt heads would hit it) and the forklift blocks its beam,
        # so with the forklift it moves onto the fork carriage (build_forklift.py: fork_laser). The bracket stays.
        mast = fparts["mast"]
        rest = [n for n in shapes if n != "laser_front"]
        c["with_forklift"] = {
            "front_sensor_gap_to_mast_mm": round(shapes["laser_front"].distToShape(mast)[0], 2),
            "bracket_and_side_sensors_min_gap_mm": round(min(shapes[n].distToShape(b)[0] for n in rest
                                                             for b in fparts.values()), 2),
            "front_sensor": "moves to the fork carriage (forklift_checks.json: fork_laser)"}
        App.closeDocument(fdoc.Name)
    flat = flat_pattern()
    c["flat"] = flat
    c["holes_ok"] = (min(flat["min_slot_to_bend_mm"], flat["min_bolt_to_bend_mm"]) >= SPEC["sheet"]["min_hole_to_bend_mm"]
                     and flat["min_hole_to_edge_mm"] >= 2 * T)
    cad = shapes["laser_bracket"].Volume * STEEL
    c["mass_g"] = {"bracket": round(cad, 1), "sensors": 3 * SENSOR["mass_g"],
                   "hardware": round(3 * (1.0 + 0.4 + 0.6) + 6 * (0.8 + 0.4 + 0.3), 1), "wires": 3.0}
    c["mass_g"]["total"] = round(sum(c["mass_g"].values()), 1)
    c["flat_mass_diff_pct"] = round(100 * (flat["flat_mass_g"] - cad) / cad, 2)
    c["all_pass"] = (c["bolts_on_deck_grid"] and not clash and c["inside_deck"] and c["beam_dirs_ok"]
                     and not blocked and c["holes_ok"] and abs(c["flat_mass_diff_pct"]) <= 10.0)   # CAD bends are sharp
    out = App.newDocument("laser_bracket")
    for n, s in list(base.items()) + list(shapes.items()):
        out.addObject("Part::Feature", n).Shape = s
    out.recompute()
    out.saveAs(str(OUT / "laser_bracket.FCStd"))
    Part.makeCompound(list(shapes.values())).exportStep(str(OUT / "laser_bracket.step"))
    shapes["laser_bracket"].exportStep(str(OUT / "quote" / "laser_bracket.step"))
    parts = json.loads((OUT / "parts_map.json").read_text(encoding="utf-8"))
    for n in shapes:
        parts[n] = {"stage": 9, "kind": kinds[n], "joint": None}
    (OUT / "laser_parts_map.json").write_text(json.dumps(parts, indent=0), encoding="utf-8")
    (OUT / "laser_checks.json").write_text(json.dumps(c, indent=2), encoding="utf-8")
    print(json.dumps(c, indent=1))


main()
