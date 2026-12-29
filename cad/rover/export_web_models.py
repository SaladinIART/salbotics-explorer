"""Web models of the Explorer 6 and the Gecko for the "Steel Robot Kit 3D" page, in the page's kit.json piece format.

    "C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/export_web_models.py
Reads out/rover2.FCStd (+ rover2_parts_map.json) and out/crawler.FCStd; writes out/web/e6.json and out/web/gecko.json
(build output). Each piece: label (customer words), pack, in_kit, count, colour, its centre as "assembled" (and as
"laid_out": these robots have no box view), and its triangles around that centre at 0.1 mm. A coarse tessellation
keeps the Explorer 6 small enough for a phone; its two boards are drawn as blocks, and its cables come from
out/e6_routes.json (drawn straight between their clips, the right side mirrored).
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import FreeCAD as App
import MeshPart
import Part

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
sys.path.insert(0, str(HERE))
import render_steps as RS  # noqa: E402

TOL = 1.5                                                  # mm linear deflection
ANG = 0.7                                                  # rad angular deflection (a few facets per small hole)

# customer labels: Explorer 6 from the parts map's kinds (renamed where internal), Gecko by name prefix
E6_RENAME = {"Knee actuator (L16)": "Knee actuator", "Brain (ESP32-S3 carrier)": "ESP32-S3 brain carrier",
             "Drive board": "Drive board (RP2040)", "Differential bar": "Balance bar",
             "Differential link": "Balance bar link", "Differential bracket": "Balance bar bracket",
             "Rocker bearing block": "Clamp post", "Pivot bearing 61905": "Pivot bearing (25 x 42 x 9)",
             "Bogie bearing 6201": "Bogie bearing (12 x 32 x 10)", "Ball bearing": "Kingpin bearing (8 x 22 x 7)",
             "Motor driver (MDD3A)": "Motor driver", "Fasteners": "Screws, nuts, washers, dowels",
             "Pin, bolt, ball joint": "Pins and spacers"}
# name prefix -> (customer label, counted): parts the map's kinds lump together
E6_NAMES = [("bogie_tube", "Bogie tube", 1), ("bogie_sw", "Tube joint plate", 1), ("bogie_tsp", "Tube crush spacer", 1),
            ("bogie_bolt", "Bogie pivot bolt", 1), ("bogie_nut", "Bogie pivot nut", 1), ("front_arm_tube", "Front arm tube", 1),
            ("front_arm_tsp", "Tube crush spacer", 1), ("front_sw", "Tube joint plate", 1), ("front_dbl_b", "Front arm doubler", 1),
            ("rocker_tube", "Rear arm tube", 1), ("rocker_tsp", "Tube crush spacer", 1), ("rocker_sw", "Tube joint plate", 1),
            ("rocker_root", "Rear arm root doubler", 1), ("motor_shaft", "Wheel motor", 0), ("actuator_rod", "Knee actuator", 0),
            ("damper_rod", "Oil damper", 0), ("kingpin_nut", "Kingpin", 0), ("horn_ball", "Ball joint", 1), ("bar_ball", "Ball joint", 1),
            ("horn_R", "Servo horn", 1), ("horn_F", "Servo horn", 1), ("steer_clamp", "Servo horn", 1)]
BY_SOLIDS = ("Standoffs", "Inline cable plugs", "Pins and spacers", "Tray locating pins")
BLOCKS = ("drive_board", "brain")                             # KiCad STEP boards: every component becomes its box
CABLE = {"MOT": ("Motor cable", "#d35400"), "SRV": ("Servo cable", "#2471a3"), "KNEE": ("Knee actuator cable", "#7d3c98"),
         "ANG": ("Angle sensor cable", "#1e8449"), "SW": ("Knee home switch cable", "#b7950b")}
GECKO = [("wheel", "60 mm wheel", "#2b2b2b"), ("motor", "N20 gearmotor", "#2c7a4b"), ("bracket", "Motor bracket", "#c99a2e"),
         ("plate", "Chassis plate (3 mm aluminium)", "#a9b2bb"), ("magnet", "N52 magnet", "#6a3d9a"),
         ("keeper", "Magnet keeper (steel)", "#6b7a86"), ("module_holder", "Magnet module holder", "#2f8f9d"),
         ("module_spacers", "Module spacers", "#c4c9cf"), ("carrier_stack", "Motor drivers and ESP32", "#1e7f5c"),
         ("carrier", "ESP32-S3 brain carrier", "#1d5c3a"), ("pack", "2S battery pack", "#3a6ea5"),
         ("payload", "Camera (200 g)", "#1f4e9a")]


def blocks(s):
    """A board as boxes: the PCB and every component over 20 mm3 (its bounding box)."""
    out = []
    for q in s.Solids or [s]:
        b = q.BoundBox
        if b.XLength * b.YLength * b.ZLength > 20.0:
            out.append(Part.makeBox(b.XLength, b.YLength, b.ZLength, App.Vector(b.XMin, b.YMin, b.ZMin)))
    return Part.makeCompound(out)


def tube(a, b, r, n=6):
    d = b - a
    d = d * (1.0 / d.Length)
    u = d.cross(App.Vector(0, 0, 1) if abs(d.z) < 0.9 else App.Vector(1, 0, 0)).normalize()
    w = d.cross(u)
    ring = [u * (r * math.cos(2 * math.pi * k / n)) + w * (r * math.sin(2 * math.pi * k / n)) for k in range(n)]
    pts = [a + q for q in ring] + [b + q for q in ring]
    return pts, [t for k in range(n) for t in ((k, (k + 1) % n, n + k), ((k + 1) % n, n + (k + 1) % n, n + k))]


def cables():
    rt = json.loads((OUT / "e6_routes.json").read_text(encoding="utf-8"))
    d, out = rt["rules"]["cable_d_mm"]["value"], []
    for tag, ch in rt["clips"].items():
        kind = tag.split("-")[0]
        lab, col = CABLE[kind]
        for sy in (1, -1):
            if sy < 0 and kind == "SW":                       # one home switch, on the left knee
                continue
            P = [App.Vector(c["xyz"][0], sy * c["xyz"][1], c["xyz"][2]) for c in ch]
            pts, tris = [], []
            for a, b in zip(P, P[1:]):
                q, t = tube(a, b, d[kind] / 2)
                tris += [[i + len(pts) for i in x] for x in t]
                pts += q
            c = P[len(P) // 2]
            out.append({"label": lab, "in_kit": True, "pack": "base", "count": 1, "colour": col, "n": 1,
                        "assembled": [round(v, 1) for v in c], "laid_out": [round(v, 1) for v in c], "laid_quat": [0, 0, 0, 1],
                        "pts": [[round(p.x - c.x, 1), round(p.y - c.y, 1), round(p.z - c.z, 1)] for p in pts], "tris": tris})
    return out


def pieces(doc_path, label_of, extra=()):
    doc = App.openDocument(str(doc_path))
    out = []
    for o in doc.Objects:
        if not hasattr(o, "Shape") or o.Shape.isNull():
            continue
        lab, col, n = label_of(o.Name)
        s = blocks(o.Shape) if o.Name.startswith(BLOCKS) else o.Shape
        fast = o.Name.startswith("fast_")
        m = MeshPart.meshFromShape(Shape=s, LinearDeflection=TOL, AngularDeflection=1.1 if fast else ANG, Relative=False)
        pts, tris = m.Topology
        if not tris:
            continue
        bb = o.Shape.BoundBox
        c = (bb.Center.x, bb.Center.y, bb.Center.z)
        out.append({"label": lab, "in_kit": True, "pack": "base", "count": 1, "colour": col,
                    "n": len(o.Shape.Solids) if lab in BY_SOLIDS else n,
                    "assembled": [round(v, 1) for v in c], "laid_out": [round(v, 1) for v in c],
                    "laid_quat": [0, 0, 0, 1],
                    "pts": [[round(p.x - c[0], 1), round(p.y - c[1], 1), round(p.z - c[2], 1)] for p in pts],
                    "tris": [list(t) for t in tris]})
    App.closeDocument(doc.Name)
    out += extra
    counts = {}
    for p in out:
        counts[p["label"]] = counts.get(p["label"], 0) + p.pop("n")
    hw = json.loads((OUT / "rover2_hardware.json").read_text(encoding="utf-8"))
    if "Screws, nuts, washers, dowels" in counts:            # pieces, not solids
        counts["Screws, nuts, washers, dowels"] = hw["pieces_drawn"]
    seen = set()
    for p in out:                                          # the parts list counts each label once, on its first piece
        p["count"] = 0 if p["label"] in seen else counts[p["label"]]
        seen.add(p["label"])
    return out


def main():
    (OUT / "web").mkdir(exist_ok=True)
    pm = json.loads((OUT / "rover2_parts_map.json").read_text(encoding="utf-8"))

    def e6(name):
        kind = pm.get(name, {}).get("kind", "Pin, bolt, ball joint")
        nm = next(((lab, n) for k, lab, n in E6_NAMES if name.startswith(k)), None)
        if nm:
            return nm[0], RS.colour_of(kind), nm[1]
        if kind == "Corner head pad":
            return kind, "#9aa3ad", 1
        return E6_RENAME.get(kind, kind), {"Inline cable plugs": "#f39c12", "Clamp post": "#9aa3ad", "Battery hatch": "#a9b2bb",
               "Electronics shelf": "#a9b2bb", "Battery tray": "#c99a2e", "Battery tray handle": "#e67e22"}.get(E6_RENAME.get(kind, kind), RS.colour_of(kind)), 1

    def gecko(name):
        return next(((lab, col, 1) for k, lab, col in GECKO if name.startswith(k)), ("Part", "#999999", 1))

    for fname, src, fn, title, extra in (("e6.json", "rover2.FCStd", e6, "Explorer 6", cables()),
                                         ("gecko.json", "crawler.FCStd", gecko, "Gecko", [])):
        ps = pieces(OUT / src, fn, extra)
        data = {"robot": title, "pieces": ps}
        path = OUT / "web" / fname
        path.write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")
        print(fname, len(ps), "pieces", sum(len(p["tris"]) for p in ps), "triangles",
              round(path.stat().st_size / 1e6, 2), "MB")


if __name__ == "__main__":
    main()
