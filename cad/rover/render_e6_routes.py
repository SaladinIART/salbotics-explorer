"""Explorer 6 cable-route picture (CP-H3), left side at rest.

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/render_e6_routes.py
Reads out/rover2.FCStd and out/e6_routes.json; writes out/rover2_img/e6_routes.png and manual_e6/img/e6_routes.png.
"""
from __future__ import annotations

import json
import math
import shutil
import sys
from pathlib import Path

import FreeCAD as App
import MeshPart
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import render_steps as RS  # noqa: E402

OUT = HERE / "out"
COL = {"MOT": "#d35400", "SRV": "#2471a3", "KNEE": "#7d3c98", "ANG": "#1e8449", "SW": "#b7950b"}
HIDE = ("wheel", "deck", "hatch_posts", "servo_F_L", "brain", "elec_shelf", "bogie_ring_out", "sensor_cap_bogie")


def tube(a, b, r, n=8):
    d = b - a
    d = d / np.linalg.norm(d)
    u = np.cross(d, [0, 0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0, 0])
    u /= np.linalg.norm(u)
    w = np.cross(d, u)
    ring = [r * (math.cos(2 * math.pi * k / n) * u + math.sin(2 * math.pi * k / n) * w) for k in range(n)]
    pts = np.array([a + q for q in ring] + [b + q for q in ring])
    tris = [t for k in range(n) for t in ((k, (k + 1) % n, n + k), ((k + 1) % n, n + (k + 1) % n, n + k))]
    return pts, np.array(tris)


def main():
    doc = App.openDocument(str(OUT / "rover2.FCStd"))
    pieces = []
    for o in doc.Objects:
        if not hasattr(o, "Shape") or o.Shape.isNull() or o.Name.endswith("_Rt") or o.Name.startswith(HIDE):
            continue
        if o.Name.startswith("fast_") or o.Shape.BoundBox.YMax < 0:
            continue
        m = MeshPart.meshFromShape(Shape=o.Shape, LinearDeflection=1.0, AngularDeflection=0.6, Relative=False)
        p, t = m.Topology
        pieces.append((np.array([[q.x, q.y, q.z] for q in p]), np.array(t, dtype=int), "#b9c0c7", True))
    rt = json.loads((OUT / "e6_routes.json").read_text(encoding="utf-8"))
    d = rt["rules"]["cable_d_mm"]["value"]
    labels = []
    for tag, ch in rt["clips"].items():
        k = tag.split("-")[0]
        P = [np.array(c["xyz"]) for c in ch]
        for a, b in zip(P, P[1:]):
            pts, tris = tube(a, b, d[k] / 2)
            pieces.append((pts, tris, COL[k], False))
        labels.append((P[-1], {"MOT-RL": "Rear motor", "SRV-RL": "Rear servo", "KNEE-L": "Knee actuator", "SW-HOME": "Knee home switch",
                               "MOT-FL": "Front motor", "SRV-FL": "Front servo", "ANG-BOG-L": "Bogie angle sensor",
                               "MOT-ML": "Middle motor"}[tag]))
    plt, fig, ax = RS.new_fig("Explorer 6: the left side's cables", "Drawn from the CAD. Wheels, deck and fasteners hidden. Cables are "
                              "drawn straight between their clips.")
    proj, lo, hi = RS.render(ax, pieces, "iso")
    RS.place_labels(ax, [(proj(p), t) for p, t in labels], lo, hi)
    f = OUT / "rover2_img" / "e6_routes.png"
    fig.savefig(f, bbox_inches="tight", pad_inches=0.2)
    shutil.copy(f, HERE.parents[1] / "product" / "rover" / "manual_e6" / "img" / "e6_routes.png")
    print("wrote", f.name)


if __name__ == "__main__":
    main()
