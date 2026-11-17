"""Web models of the Explorer 6 and the Gecko for the "Steel Robot Kit 3D" page, in the page's kit.json piece format.

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/export_web_models.py
Reads out/rover2.FCStd (+ rover2_parts_map.json) and out/crawler.FCStd; writes out/web/e6.json and out/web/gecko.json
(build output). Each piece: label (customer words), pack, in_kit, count, colour, its centre as "assembled" (and as
"laid_out": these robots have no box view), and its triangles around that centre at 0.1 mm. A coarse tessellation
keeps the Explorer 6 small enough for a phone.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import FreeCAD as App
import MeshPart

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
             "Rocker bearing block": "Rocker bearing block"}
GECKO = [("wheel", "60 mm wheel", "#2b2b2b"), ("motor", "N20 gearmotor", "#2c7a4b"), ("bracket", "Motor bracket", "#c99a2e"),
         ("plate", "Chassis plate (3 mm aluminium)", "#a9b2bb"), ("magnet", "N52 magnet", "#6a3d9a"),
         ("keeper", "Magnet keeper (steel)", "#6b7a86"), ("module_holder", "Magnet module holder", "#2f8f9d"),
         ("module_spacers", "Module spacers", "#c4c9cf"), ("carrier_stack", "Motor drivers and ESP32", "#1e7f5c"),
         ("carrier", "ESP32-S3 brain carrier", "#1d5c3a"), ("pack", "2S battery pack", "#3a6ea5"),
         ("payload", "Camera (200 g)", "#1f4e9a")]


def pieces(doc_path, label_of):
    doc = App.openDocument(str(doc_path))
    out = []
    for o in doc.Objects:
        if not hasattr(o, "Shape") or o.Shape.isNull():
            continue
        lab, col = label_of(o.Name)
        m = MeshPart.meshFromShape(Shape=o.Shape, LinearDeflection=TOL, AngularDeflection=ANG, Relative=False)
        pts, tris = m.Topology
        if not tris:
            continue
        bb = o.Shape.BoundBox
        c = (bb.Center.x, bb.Center.y, bb.Center.z)
        out.append({"label": lab, "in_kit": True, "pack": "base", "count": 1, "colour": col,
                    "assembled": [round(v, 1) for v in c], "laid_out": [round(v, 1) for v in c],
                    "laid_quat": [0, 0, 0, 1],
                    "pts": [[round(p.x - c[0], 1), round(p.y - c[1], 1), round(p.z - c[2], 1)] for p in pts],
                    "tris": [list(t) for t in tris]})
    App.closeDocument(doc.Name)
    counts = {}
    for p in out:
        counts[p["label"]] = counts.get(p["label"], 0) + 1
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
        return E6_RENAME.get(kind, kind), RS.colour_of(kind)

    def gecko(name):
        return next(((lab, col) for k, lab, col in GECKO if name.startswith(k)), ("Part", "#999999"))

    for fname, src, fn, title in (("e6.json", "rover2.FCStd", e6, "Explorer 6"),
                                  ("gecko.json", "crawler.FCStd", gecko, "Gecko")):
        ps = pieces(OUT / src, fn)
        data = {"robot": title, "pieces": ps}
        path = OUT / "web" / fname
        path.write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")
        print(fname, len(ps), "pieces", sum(len(p["tris"]) for p in ps), "triangles",
              round(path.stat().st_size / 1e6, 2), "MB")


if __name__ == "__main__":
    main()
