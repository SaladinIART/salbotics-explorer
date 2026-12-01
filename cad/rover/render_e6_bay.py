"""Explorer 6 electronics bay pictures (CP-E2): the body with the deck off, and the battery tray lifted out.

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/render_e6_bay.py
Reads out/rover2.FCStd; writes out/rover2_img/e6_bay.png and e6_bay_tray_out.png (internal design pictures).
"""
from __future__ import annotations

import sys
from pathlib import Path

import FreeCAD as App
import MeshPart

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import render_steps as RS  # noqa: E402

OUT = HERE / "out"
COL = {"tray": "#b9c0c7", "drive_board": "#1e7f5c", "brain": "#1d5c3a", "elec_shelf": "#a9b2bb",
       "mdd3a": "#c0392b", "bec": "#8e44ad", "switch_": "#2b2b2b", "battery_tray": "#c99a2e", "motor_pack": "#3a6ea5",
       "control_pack": "#5d8fc9", "tray_handle": "#e67e22", "standoffs_drive": "#d4ac0d", "standoffs_shelf": "#d4ac0d",
       "standoffs_brain": "#d4ac0d", "standoffs_mdd3a": "#d4ac0d", "pin_tray": "#555555",
       "wall_doubler": "#8a939b", "rocker_block": "#9aa3ad", "rocker_shaft": "#555555", "diff_bracket": "#9aa3ad",
       "plug_bracket": "#dddddd", "inline_plugs": "#f39c12"}
LABELS = {"drive_board": "Drive board (RP2040), floor", "inline_plugs_L": "Arm cable plugs on their bracket", "elec_shelf": "Electronics shelf (2 mm aluminium)",
          "brain": "Brain carrier (ESP32-S3), on the shelf", "mdd3a_1": "Motor drivers (MDD3A x4), on the walls",
          "bec": "6 V servo supply", "battery_tray": "Battery tray (lifts out)", "control_pack": "Control pack 2S",
          "motor_pack": "Motor pack 3S2P", "switch_motor": "Switches, rear wall", "tray_handle": "Tray handle"}


def colour(name):
    return next((c for k, c in sorted(COL.items(), key=lambda kv: -len(kv[0])) if name.startswith(k)), None)


def main():
    import numpy as np

    doc = App.openDocument(str(OUT / "rover2.FCStd"))
    meshes = {}
    for o in doc.Objects:
        c = colour(o.Name)
        if c is None or not hasattr(o, "Shape") or o.Shape.isNull():
            continue
        m = MeshPart.meshFromShape(Shape=o.Shape, LinearDeflection=0.6, AngularDeflection=0.5, Relative=False)
        pts, tris = m.Topology
        meshes[o.Name] = (np.array([[p.x, p.y, p.z] for p in pts]), np.array(tris, dtype=int), c)
    lift = ("battery_tray", "motor_pack", "control_pack", "tray_handle")
    (OUT / "rover2_img").mkdir(exist_ok=True)
    for fname, dz, title in (("e6_bay.png", 0.0, "Explorer 6: the electronics bay, deck off"),
                             ("e6_bay_tray_out.png", 140.0, "Explorer 6: the battery tray lifted out through the hatch")):
        plt, fig, ax = RS.new_fig(title, "Drawn from the CAD (CP-E2). Body walls grey; wires not drawn yet (CP-E6).")
        pieces = []
        for n, (pts, tris, c) in meshes.items():
            p = pts + np.array([0, 0, dz]) if n.startswith(lift) else pts
            pieces.append((p, tris, c, n == "tray"))
        proj, lo, hi = RS.render(ax, pieces, "top_iso")
        labels = []
        for n, text in LABELS.items():
            if n in meshes:
                p = meshes[n][0]
                c = p.mean(axis=0) + (np.array([0, 0, dz]) if n.startswith(lift) else 0)
                labels.append((proj(c), text))
        RS.place_labels(ax, labels, lo, hi)
        fig.savefig(OUT / "rover2_img" / fname, bbox_inches="tight", pad_inches=0.2)
        plt.close(fig)
        print("wrote", fname)


if __name__ == "__main__":
    main()
