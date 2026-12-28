"""A picture of the optional map module: on the robot, and taken apart (CP-L7, D-049).

    "C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/render_map_module.py
Reads out/rover2.FCStd and build_map_module.py; writes product/rover/map_img/map_module.png.
"""
import sys
from pathlib import Path

import FreeCAD as App
import matplotlib
import MeshPart
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build_map_module as M  # noqa: E402
import render_e6_views as R  # noqa: E402

COL = {"base": "#e08a2e", "housing": "#f0a94a", "nut_strip_L": "#e08a2e", "nut_strip_Rt": "#e08a2e", "lidar": "#2b3036", "electronics": "#3c8f5a", "screws": "#7d8790"}
APART = {"base": 0, "housing": 62, "nut_strip_L": -40, "nut_strip_Rt": -40, "lidar": 100, "electronics": 24, "screws": 0}
NAMES = {"lidar": "lidar", "housing": "housing (printed)", "electronics": "Wi-Fi board, regulator", "base": "base (printed), 4 screws", "nut_strip_L": "2 nut strips, under the deck"}


def tri(s):
    p, t = MeshPart.meshFromShape(Shape=s, LinearDeflection=0.3, AngularDeflection=0.3, Relative=False).Topology
    return np.array([[q.x, q.y, q.z] for q in p])[np.array(t)]


def main():
    mod = {k: tri(s) for k, s in M.parts().items()}
    right, up = (0.62, 0.78, 0.0), (-0.36, 0.29, 0.89)          # seen from the front right, above
    f = np.cross(right, up)
    up = np.cross(f / np.linalg.norm(f), np.array(right) / np.linalg.norm(right))
    whole = R.zrender(R.load() + [(t, R.hexrgb(COL[k])) for k, t in mod.items()], right, up, 2.4)
    apart = {k: t + np.array([0, 0, APART[k]]) for k, t in mod.items()}
    ex = R.zrender([(t, R.hexrgb(COL[k])) for k, t in apart.items()], right, up, 6.0)
    fig, ax = plt.subplots(1, 2, figsize=(13, 6.2), gridspec_kw={"width_ratios": [1.5, 1]})
    for a, im in zip(ax, (whole, ex)):
        R.put(a, im)
        u0, v0, u1, v1 = im[1]
        a.set_xlim(u0, u1)
        a.set_ylim(v0, v1)
        a.set_aspect("equal")
        a.axis("off")
    B = np.array(right) / np.linalg.norm(right), up
    u1 = ex[1][2]
    for k, name in NAMES.items():
        c = apart[k].reshape(-1, 3)
        mid = (c.min(axis=0) + c.max(axis=0)) / 2
        ax[1].annotate(name, (float(mid @ B[0]), float(mid @ B[1])), (u1 + 8, float(mid @ B[1])), fontsize=10, va="center",
                       arrowprops={"arrowstyle": "-", "color": R.INK, "lw": 0.7})
    ax[1].set_xlim(ex[1][0], u1 + 95)
    ax[0].set_title("On the robot", fontsize=11)
    ax[1].set_title("Taken apart", fontsize=11)
    out = HERE.parents[1] / "product" / "rover" / "map_img" / "map_module.png"
    fig.savefig(out, dpi=110, bbox_inches="tight", facecolor="white")
    print(out)


if __name__ == "__main__":
    main()
