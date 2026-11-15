"""Self-righting concept (CP-T3, plan T): a "turtle shell" cover and the lighter roll-hoop version, for the off-road
robot. Concept CAD only, for the owner's decision: nothing here is on the quote pack.

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/build_shell.py
        -> out/shell.step, out/shell_checks.json

The shapes come from sim/righting_check.py (run it first): the lowest circular arc whose only rest pose is on the
wheels, with the CoM 5 mm off any way. Two versions:
  shell  1.5 mm polycarbonate, the arc extruded along the robot (replaces the box deck cover), on 4 struts
  hoops  two 12 x 2 mm steel flat-bar hoops over the axles, on 4 struts each pair; the box cover stays
Struts are 12 x 2 mm flat bar from the deck's outer edge up to the arc (Design, not detailed: no holes or bends).
Checked here: the volume (mass) of each part and that nothing overlaps the off-road pack (out/offroad.step: plate,
axle, tyres, cover; robot frame, tyres on the ground).
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import FreeCAD as App
import Part

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / "out"
V = App.Vector
RC = json.loads((ROOT / "sim" / "out" / "righting_check.json").read_text(encoding="utf-8"))
A = {k: v["value"] for k, v in RC["assumptions"].items()}
STEEL, PC = A["steel_density"] / 1000.0, A["pc_density"] / 1000.0           # g/mm3
BAR_W, BAR_T = A["hoop_bar_mm"]
DECK_Z = A["deck_top_mm"]
DECK_HW = A["body_half_width_mm"]
X0, X1 = -112.0, 113.0                                                     # the box cover's length (build_offroad)


def arc_solid(zc, r, beta, t, x0, x1):
    """A curved strip: the circle's arc (outer radius r) from beta below the centre on one side over the top to the
    other, t thick (inward), from x0 to x1 along the robot."""
    a0, a1 = -beta, 180.0 + beta
    outer = Part.makeCylinder(r, x1 - x0, V(x0, 0, zc), V(1, 0, 0), 360)
    inner = Part.makeCylinder(r - t, x1 - x0, V(x0, 0, zc), V(1, 0, 0), 360)
    ring = outer.cut(inner)
    # keep the span: a wedge from the axis through the two end angles (built as a prism of the 2D sector)
    pts = [V(x0 - 1, 0, zc)]
    for i in range(0, 41):
        a = math.radians(a0 + (a1 - a0) * i / 40)
        pts.append(V(x0 - 1, 2 * r * math.cos(a), zc + 2 * r * math.sin(a)))
    pts.append(V(x0 - 1, 0, zc))
    face = Part.Face(Part.makePolygon(pts))
    wedge = face.extrude(V(x1 - x0 + 2, 0, 0))
    return ring.common(wedge).removeSplitter()


def strut(x, side, zc, r, t_arc):
    """A 12 x 2 mm flat bar standing on the deck's outer edge, up to the arc's inside."""
    y = side * (DECK_HW - BAR_T / 2)
    z_top = zc + math.sqrt((r - t_arc) ** 2 - y * y)
    return Part.makeBox(BAR_W, BAR_T, z_top - DECK_Z + 1.0, V(x - BAR_W / 2, y - BAR_T / 2, DECK_Z)).common(
        Part.makeCylinder(r - t_arc, 400, V(-200, 0, zc), V(1, 0, 0)))


def main():
    off = Part.read(str(OUT / "offroad.step"))
    sh, hp = RC["pc"], RC["hoops"]
    parts = {}
    # shell (polycarbonate), replaces the box cover
    t = A["shell_t_pc_mm"]
    parts["shell_pc"] = arc_solid(sh["zc_mm"], sh["r_mm"], sh["beta_deg"], t, X0, X1)
    for i, (x, s) in enumerate(((X0 + 20, 1), (X0 + 20, -1), (X1 - 20, 1), (X1 - 20, -1))):
        parts[f"shell_strut_{i}"] = strut(x, s, sh["zc_mm"], sh["r_mm"], t)
    # hoops (steel), the cover stays
    for i, x in enumerate((75.0, -75.0)):
        parts[f"hoop_{i}"] = arc_solid(hp["zc_mm"], hp["r_mm"], hp["beta_deg"], BAR_T, x - BAR_W / 2, x + BAR_W / 2)
        for j, s in enumerate((1, -1)):
            parts[f"hoop_strut_{i}{j}"] = strut(x, s, hp["zc_mm"], hp["r_mm"], BAR_T)
    c = {"source": "sim/out/righting_check.json (shapes) and out/offroad.step (clash check)",
         "shell_pc": {k: sh[k] for k in ("zc_mm", "r_mm", "beta_deg", "top_mm", "width_mm", "lowest_edge_mm")},
         "hoops": {k: hp[k] for k in ("zc_mm", "r_mm", "beta_deg", "top_mm", "width_mm", "lowest_edge_mm")}}
    m_shell = parts["shell_pc"].Volume * PC
    m_shell_struts = sum(parts[f"shell_strut_{i}"].Volume for i in range(4)) * STEEL
    m_hoops = sum(parts[f"hoop_{i}"].Volume for i in range(2)) * STEEL
    m_hoop_struts = sum(v.Volume for k, v in parts.items() if k.startswith("hoop_strut")) * STEEL
    c["mass_g"] = {"shell_pc": round(m_shell, 1), "shell_struts_steel": round(m_shell_struts, 1),
                   "hoops_steel": round(m_hoops, 1), "hoop_struts_steel": round(m_hoop_struts, 1),
                   "sums_shell_pc": round(RC["pc"]["added_g"] + A["cover_mass_g"] - A["shell_mounts_g"], 1)}
    # clash with the off-road pack (the shell replaces the cover: skip the cover for it)
    clash = {}
    for n, p in parts.items():
        for k, s in enumerate(off.Solids):
            if not p.BoundBox.intersect(s.BoundBox):
                continue
            v = p.common(s).Volume
            if v > 1e-3:
                clash[f"{n}/offroad_solid_{k}"] = round(v, 3)
    # the cover is one of the pack's solids: which overlaps come from it (allowed for the shell only)
    cover = [k for k, s in enumerate(off.Solids) if abs(s.BoundBox.ZMax - A["cover_top_mm"]) < 0.6]
    c["cover_solid"] = cover
    c["clashes"] = {k: v for k, v in clash.items()
                    if not (k.startswith("shell") and int(k.rsplit("_", 1)[1]) in cover)}
    c["struts_ok"] = all(p.Volume > 0 for n, p in parts.items() if "strut" in n)
    c["all_pass"] = not c["clashes"] and c["struts_ok"]
    c["_note"] = ("Concept only. Struts not detailed (no holes, bends or fixing to the deck). The hoop version keeps "
                  "the box cover; the shell replaces it (the shell is open at both ends: end caps would close it).")
    comp = Part.makeCompound(list(parts.values()))
    comp.exportStep(str(OUT / "shell.step"))
    (OUT / "shell_checks.json").write_text(json.dumps(c, indent=1), encoding="utf-8")
    print(json.dumps(c, indent=1))


main()
