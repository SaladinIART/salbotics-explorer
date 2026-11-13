"""Line follower pack (CP-10, D-021): one bent 2 mm steel sensor bracket on the front flange's pack grid, carrying
4 single IR line modules (analogue outputs) and an ADS1115 I2C converter.

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/build_line_pack.py
Reads rover.json, features.py and out/rover_base.FCStd. Writes cad/rover/out/:
    line_pack.FCStd / line_pack.step   the pack on the base
    line_pack_checks.json              grid match, sensor height and position, interference, hole rules, mass
    quote/line_bracket_flat.dxf        flat pattern (layers CUT and BEND)
    line_parts_map.json                stage/kind of every part (render_steps.py draws the lesson picture)
Why the pack talks I2C: the pack header has SDA/SCL and GPIO 41, 42, 47, none of which can read an analogue
voltage (the ESP32-S3's ADC pins are GPIO 1-20, all used by the base). The ADS1115 reads the 4 sensors and sends the
numbers over I2C.
Module sizes are Assumptions (Cytron "IR Line Tracking Module", 9 Nov listing has no drawing): checked at CP-9/10.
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
M3 = 3.2

# Bracket (Claude's CP-10 layout)
WIDTH = 84.0                    # along y
UP_TOP = G["flange_top"]        # upright top flush with the flange top
SHELF_LEN = 38.0                # shelf flat length ahead of the bend tangent
BOLTS_YZ = [(y, z) for y in (-20.0, 20.0) for z in (28.0, 46.0)]   # front flange pack grid holes used
SENSOR_Y = [30.0, 10.0, -10.0, -30.0]                              # sensor 0 = leftmost (y > 0 is left)
MOD = {"len": 32.0, "w": 14.0, "pcb": 1.6, "hole_from_back": 4.0, "led_from_front": 5.0, "led_drop": 6.0,
       "mass_g": 3.0}           # Assumption: typical single IR line module
ADS = {"x": 28.0, "y": 17.0, "z": 3.0, "mass_g": 3.0}             # ADS1115 breakout on foam tape (Assumption)


def bracket():
    """L profile in the x-z plane: upright on the flange face (x = HX..HX+T), bend at the bottom, shelf forward."""
    zc = Z0 + RO                            # bend centre height: shelf underside sits at Z0
    xc = HX + RO                            # bend centre x
    up = Part.makeBox(T, WIDTH, UP_TOP - zc, V(HX, -WIDTH / 2, zc))
    shelf = Part.makeBox(SHELF_LEN, WIDTH, T, V(xc, -WIDTH / 2, Z0))
    ring = Part.makeCylinder(RO, WIDTH, V(xc, -WIDTH / 2, zc), V(0, 1, 0)).cut(
        Part.makeCylinder(RI, WIDTH, V(xc, -WIDTH / 2, zc), V(0, 1, 0)))
    quad = Part.makeBox(RO, WIDTH, RO, V(xc - RO, -WIDTH / 2, zc - RO))
    b = up.fuse(shelf).fuse(ring.common(quad)).removeSplitter()
    holes = [Part.makeCylinder(M3 / 2, 10, V(HX - 4, y, z), V(1, 0, 0)) for y, z in BOLTS_YZ]
    hx = xc + 6.4 + M3 / 2                  # module bolt: hole edge 6.4 mm from the bend tangent
    holes += [Part.makeCylinder(M3 / 2, 10, V(hx, y, Z0 - 4), V(0, 0, 1)) for y in SENSOR_Y]
    return b.cut(Part.makeCompound(holes)), hx, xc


def build():
    br, hole_x, xc = bracket()
    shapes = {"line_bracket": br}
    kinds = {"line_bracket": "Sensor bracket"}
    led = []
    for i, y in enumerate(SENSOR_Y):
        x0 = hole_x - MOD["hole_from_back"]
        pcb = Part.makeBox(MOD["len"], MOD["w"], MOD["pcb"], V(x0, y - MOD["w"] / 2, Z0 - MOD["pcb"]))
        lx = x0 + MOD["len"] - MOD["led_from_front"]
        heads = Part.makeCompound([Part.makeCylinder(2.5, MOD["led_drop"], V(lx, y + dy, Z0 - MOD["pcb"] - MOD["led_drop"]),
                                                     V(0, 0, 1)) for dy in (-3.2, 3.2)])
        shapes[f"ir_{i}"] = pcb.fuse(heads).cut(Part.makeCylinder(M3 / 2, 10, V(hole_x, y, Z0 - 5), V(0, 0, 1)))
        kinds[f"ir_{i}"] = "IR line module"
        led.append((lx, y, Z0 - MOD["pcb"] - MOD["led_drop"]))
    zmid = (Z0 + RO + UP_TOP) / 2
    shapes["ads1115"] = Part.makeBox(ADS["z"], ADS["x"], ADS["y"], V(HX + T, -ADS["x"] / 2, zmid - ADS["y"] / 2))
    kinds["ads1115"] = "ADS1115 converter"
    return shapes, kinds, led, hole_x, xc


def flat_pattern(hole_x, xc):
    """u along the flat from the upright's top edge, v across (y)."""
    ba = QP.bend_allowance(SPEC)
    up_flat = UP_TOP - (Z0 + RO)
    length = up_flat + ba + SHELF_LEN
    feats = [{"kind": "circle", "u": UP_TOP - z, "v": y, "d": M3, "hu": M3 / 2, "hv": M3 / 2} for y, z in BOLTS_YZ]
    feats += [{"kind": "circle", "u": up_flat + ba + (hole_x - xc), "v": y, "d": M3, "hu": M3 / 2, "hv": M3 / 2}
              for y in SENSOR_Y]
    d = QP.Dxf()
    d.polygon([(0, -WIDTH / 2), (length, -WIDTH / 2), (length, WIDTH / 2), (0, WIDTH / 2)])
    for f in feats:
        d.feature(f)
    for u in (up_flat, up_flat + ba):
        d.line((u, -WIDTH / 2), (u, WIDTH / 2), "BEND")
    (OUT / "quote").mkdir(exist_ok=True)
    d.write(OUT / "quote" / "line_bracket_flat.dxf")
    bend_lo, bend_hi = up_flat, up_flat + ba
    to_bend = min(min(abs(f["u"] - bend_lo), abs(f["u"] - bend_hi)) - M3 / 2 for f in feats)
    to_edge = min(min(f["u"], length - f["u"], WIDTH / 2 - abs(f["v"])) - M3 / 2 for f in feats)
    area = length * WIDTH - len(feats) * math.pi * (M3 / 2) ** 2
    return {"flat_mm": [round(length, 2), WIDTH], "bend_allowance_mm": round(ba, 3), "holes": len(feats),
            "min_hole_to_bend_mm": round(to_bend, 2), "min_hole_to_edge_mm": round(to_edge, 2),
            "flat_mass_g": round(area * T * STEEL, 1)}


def main():
    shapes, kinds, led, hole_x, xc = build()
    doc = App.openDocument(str(OUT / "rover_base.FCStd"))
    base = {o.Name: o.Shape for o in doc.Objects if hasattr(o, "Shape") and not o.Shape.isNull()}
    c = {}
    grid = {(f["y"], f["z"]) for f in FT.plate_features(SPEC) if f["face"] == "flange_F" and f["what"] == "pack grid M3"}
    c["bolts_on_flange_grid"] = all((y, z) in grid for y, z in BOLTS_YZ)
    clash = {}
    for n, s in shapes.items():
        for m, b in base.items():
            if s.BoundBox.intersect(b.BoundBox):
                v = s.common(b).Volume
                if v > 1e-3:
                    clash[f"{n}/{m}"] = round(v, 3)
    c["overlaps_mm3"] = clash
    wheels = [b for m, b in base.items() if m.startswith("wheel_")]
    c["min_gap_to_wheels_mm"] = round(min(s.distToShape(w)[0] for s in shapes.values() for w in wheels), 1)
    c["sensor_face_height_mm"] = round(min(z for _, _, z in led), 2)
    c["sensor_x_mm"] = round(led[0][0], 1)
    c["sensor_ahead_of_front_axle_mm"] = round(led[0][0] - G["axle_x"], 1)
    c["sensor_y_mm"] = SENSOR_Y
    c["sensor_pitch_mm"] = SENSOR_Y[0] - SENSOR_Y[1]
    ab = shapes["ads1115"].BoundBox                   # the PACK ribbon plugs into its header, on the top edge
    c["ads1115_header_mm"] = [round(ab.XMax, 1), round(ab.Center.y, 1), round(ab.ZMax, 1)]
    c["height_ok"] = 4.0 <= c["sensor_face_height_mm"] <= 10.0     # module works at about 5-10 mm (listing)
    flat = flat_pattern(hole_x, xc)
    c["flat"] = flat
    c["holes_ok"] = (flat["min_hole_to_bend_mm"] >= SPEC["sheet"]["min_hole_to_bend_mm"]
                     and flat["min_hole_to_edge_mm"] >= 2 * T)
    cad_bracket = shapes["line_bracket"].Volume * STEEL
    hw_g = 4 * 1.0 + 4 * 0.4 + 16 * 0.15 + 4 * (1.0 + 0.4 + 0.3)   # 4 flange bolts+nuts+washers, 4 module bolts (Assumption)
    c["mass_g"] = {"bracket": round(cad_bracket, 1), "modules": 4 * MOD["mass_g"], "ads1115": ADS["mass_g"],
                   "hardware": round(hw_g, 1), "wires": 5.0}
    c["mass_g"]["pack"] = round(sum(c["mass_g"].values()), 1)
    c["flat_mass_diff_pct"] = round(100 * (flat["flat_mass_g"] - cad_bracket) / cad_bracket, 2)
    c["all_pass"] = (c["bolts_on_flange_grid"] and not clash and c["height_ok"] and c["holes_ok"]
                     and c["min_gap_to_wheels_mm"] >= 5.0 and abs(c["flat_mass_diff_pct"]) <= 2.0)
    out = App.newDocument("line_pack")
    for n, s in list(base.items()) + list(shapes.items()):
        out.addObject("Part::Feature", n).Shape = s
    out.recompute()
    out.saveAs(str(OUT / "line_pack.FCStd"))
    Part.makeCompound(list(shapes.values())).exportStep(str(OUT / "line_pack.step"))
    shapes["line_bracket"].exportStep(str(OUT / "quote" / "line_bracket.step"))
    parts = json.loads((OUT / "parts_map.json").read_text(encoding="utf-8"))
    for n in shapes:
        parts[n] = {"stage": 9, "kind": kinds[n], "joint": None}
    (OUT / "line_parts_map.json").write_text(json.dumps(parts, indent=0), encoding="utf-8")
    (OUT / "line_pack_checks.json").write_text(json.dumps(c, indent=2), encoding="utf-8")
    print(json.dumps(c, indent=1))


main()
