"""Before and after pictures of the CAD mistakes M1 to M7 (product/rover/E6_MANUFACTURING.md): cuts through the same
place in the old and the new CAD, drawn to the same scale. Red: two parts in the same place.

    "C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/render_fixes.py OLD.FCStd [FOLDER]
OLD.FCStd is the CAD before the fixes: build_rover2.py of commit 61583b6 writes it (generated CAD is not committed).
M7 alone (the servo arm, D-051): add --m7; its OLD.FCStd is the CAD of commit fa3689d.
The new CAD is out/rover2.FCStd. Writes product/rover/fix_img/*.png, and with FOLDER the first two
pictures there as single panels.
"""
import math
import sys
from pathlib import Path

import FreeCAD as App
import matplotlib
import numpy as np
import Part

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.collections import PolyCollection  # noqa: E402

HERE = Path(__file__).resolve().parent
OUT = HERE.parents[1] / "product" / "rover" / "fix_img"
V = App.Vector
RED, INK = "#d8262c", "#1b2126"
AXES = {"x": (V(1, 0, 0), lambda q: (q.y, q.z)), "y": (V(0, 1, 0), lambda q: (q.x, q.z)), "z": (V(0, 0, 1), lambda q: (q.x, q.y))}


def cut(shape, axis, at):
    n, uv = AXES[axis]
    face = Part.makePlane(900, 900, n * at - (V(1, 1, 1) - n) * 450, n) if axis == "z" else \
        Part.Face(Part.makePolygon([n * at + a * i + b * j for i, j in ((-450, -450), (450, -450), (450, 450), (-450, 450), (-450, -450))
                                    for a, b in [[w for w in (V(1, 0, 0), V(0, 1, 0), V(0, 0, 1)) if abs(w.dot(n)) < 0.5]]]))
    # solid by solid: a cut through a whole set of screws at once can lose a face
    got = [f for b in (shape.Solids or [shape]) for f in b.common(face).Faces]
    return Part.makeCompound(got), uv


def paint(ax, sec, uv, colour, z, edge=0.8, **kw):
    for f in sec.Faces:
        p, t = f.tessellate(0.02)
        ax.add_collection(PolyCollection([[uv(p[i]) for i in tri] for tri in t], facecolors=colour, edgecolors=colour, linewidths=0.2, zorder=z, **kw))
        for w in f.Wires:
            q = np.array([uv(c) for c in w.discretize(Deflection=0.02)])
            ax.plot(q[:, 0], q[:, 1], color=INK, lw=edge, zorder=z + 0.5, solid_joinstyle="round")


def panel(ax, doc, parts, axis, at, box, title, drawn_in=()):
    """parts: [(object names, colour, label or None, label place, arrow end)]; drawn_in: two objects that are meant to
    share space (a screw in a shaft that is drawn solid), so not painted red"""
    secs = []
    for names, col, *_ in parts:
        for n in names:
            o = doc.getObject(n)
            if o is None:                                     # a part that only the new CAD has
                continue
            s, uv = cut(o.Shape, axis, at)
            secs.append((n, s))
            paint(ax, s, uv, col, 2)
    bad = 0.0
    for i, (a, _) in enumerate(secs):
        for b, _ in secs[i + 1:]:
            if {a, b} == set(drawn_in):
                continue
            for p in doc.getObject(a).Shape.Solids:               # the shared volume of each two solids, then its cut
                for q in doc.getObject(b).Shape.Solids:
                    if p.BoundBox.intersect(q.BoundBox):
                        c = p.common(q)
                        if c.Volume > 0.3:
                            c, uv = cut(c, axis, at)
                            paint(ax, c, uv, RED, 6, 0.5)
                            bad += c.Area
    ax.set_xlim(box[0], box[1])
    ax.set_ylim(box[2], box[3])
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for s in ax.spines.values():
        s.set_color("#9aa3ad")
    ax.set_title(title, fontsize=13, fontweight="bold", color=RED if title.startswith("Before") else "#0b6b5d")
    return bad


def label(ax, text, at, to, colour=INK, size=10):
    ax.annotate(text, to, at, fontsize=size, color=colour, ha="center", va="center", zorder=20,
                bbox={"boxstyle": "round,pad=0.25", "fc": "white", "ec": "#c3cad0", "lw": 0.6},
                arrowprops={"arrowstyle": "-", "color": colour, "lw": 0.9})


def pair(name, old, new, parts, axis, at, box, labels_old, labels_new, note, web=None, drawn_in=()):
    w = 6.0                                                   # inches a panel; the height follows the box
    h = w * (box[3] - box[2]) / (box[1] - box[0])
    fig, ax = plt.subplots(1, 2, figsize=(2 * w + 0.6, h + 0.9))
    b0 = panel(ax[0], old, parts, axis, at, box, "Before", drawn_in)
    b1 = panel(ax[1], new, parts, axis, at, box, "After", drawn_in)
    for a, ls in zip(ax, (labels_old, labels_new)):
        for args in ls:
            label(a, *args)
    fig.text(0.5, 0.12 / (h + 0.9), note, ha="center", fontsize=10, color="#4a545c")
    fig.subplots_adjust(left=0.015, right=0.985, top=1 - 0.4 / (h + 0.9), bottom=0.42 / (h + 0.9), wspace=0.03)
    OUT.mkdir(exist_ok=True)
    fig.savefig(OUT / f"{name}.png", dpi=110, facecolor="white")
    plt.close(fig)
    if web:                                                   # one file a panel, larger text, for the project's website
        for doc, ls, ti in ((old, labels_old, "before"), (new, labels_new, "after")):
            f1, a1 = plt.subplots(figsize=(w, h))
            panel(a1, doc, parts, axis, at, box, "", drawn_in)
            for args in ls:
                label(a1, *args, size=13)
            for sp in a1.spines.values():
                sp.set_visible(False)
            f1.subplots_adjust(left=0, right=1, top=1, bottom=0)
            f1.savefig(Path(web) / f"{name}_{ti}.png", dpi=170, facecolor="white")
            plt.close(f1)
    print(name, "overlap in the cut, mm2: before", round(b0, 1), "after", round(b1, 1))


def m7(old_path, web=None):
    old, new = App.openDocument(old_path), App.openDocument(str(HERE / "out" / "rover2.FCStd"))
    p = [(["head_pad_R_L"], "#cfd6dd"), (["bearing_head_b_R_L"], "#e3c98a"), (["servo_plate_R_L"], "#cfd6dd"), (["servo_R_L"], "#7c8894"),
         (["kingpin_R_L"], "#8b959d"), (["horn_R_L"], "#7fb2d9"), (["steer_clamp_R_L"], "#f0a94a"), (["fast_kn_R_J38_L"], "#59636d")]
    lb = [("servo", (226, 191), (243, 189)), ("steering bolt", (226, 161), (248, 164)), ("bearing", (274, 157), (258, 162))]
    pair("m7_servo_arm", old, new, p, "x", -240.4, (210, 290, 155, 194),
         lb + [("ends where the\nteeth begin: no grip", (271, 182), (252.8, 179), RED), ("hex tip where its\nown screw must go", (227, 172), (248.5, 170.5), RED)],
         lb + [("bought 25-tooth disc\non the teeth", (279.5, 184), (260, 180), "#0b6b5d"), ("clamp grips the\nbolt's round head", (221.5, 172), (241.5, 169.5), "#0b6b5d"), ("the servo's\nown screw", (273, 173), (251, 176.6), "#0b6b5d")],
         "Cut through one steering corner, seen from behind. The disc and the clamp turn with the wheel. One screw closes the clamp (not in this cut).",
         web, drawn_in=("fast_kn_R_J38_L", "servo_R_L"))


def main(old_path, web=None):
    old, new = App.openDocument(old_path), App.openDocument(str(HERE / "out" / "rover2.FCStd"))
    GREY, BLUE, ORANGE, STEEL, GREEN = "#b9c2ca", "#7fb2d9", "#f0a94a", "#8b959d", "#a9cdb0"
    # M1: along the bogie's pivot axis (z = 145)
    p = [(["bogie_L"], GREY), (["bogie_ring_in_L", "bogie_ring_out_L"], GREEN), (["bearing_bogie_a_L", "bearing_bogie_b_L"], BLUE),
         (["sensor_cap_bogie_L"], ORANGE), (["bogie_bolt_L"], STEEL)]
    lb = [("outer bearing", (150, 199), (133, 183)), ("printed cap", (91, 199), (100, 189)), ("hub rings", (91, 164), (97, 175)), ("pivot bolt", (150, 164), (124, 172))]
    pair("m1_bogie_cap", old, new, p, "z", 145.0, (80, 160, 160, 209), lb + [("1 mm into\nthe bearing", (120, 206), (110, 187.6), RED)],
         lb + [("relieved over\nthe bearing", (120, 206), (110, 188.8), "#0b6b5d")], "Cut along the pivot axis, seen from above. Red: two parts in the same place.", web)
    # M2, M3, M4: along the balance bar's pivot bolt (y = 0)
    p = [(["deck"], GREY), (["diff_bracket"], GREEN), (["diff_bar"], BLUE), (["sensor_cap_diff"], ORANGE), (["fast_body_J16"], STEEL)]
    lb = [("deck", (36, 241), (40, 245.6)), ("bracket", (36, 250), (43, 249)), ("balance bar", (36, 257), (52, 255.5)), ("pivot bolt", (72, 241.5), (62.5, 242.5))]
    pair("m2_m4_balance_bar", old, new, p, "y", 0.02, (28, 98, 238, 279), lb + [("bolt in\nsolid metal", (84, 250), (61.5, 247), RED), ("bolt through\nthe cap's roof", (84, 264), (61.4, 266), RED)],
         lb + [("hole in the deck,\nthread in the bracket", (81, 249), (62, 247.5), "#0b6b5d"), ("room for the magnet,\nboard above it", (81, 265), (62, 271), "#0b6b5d")],
         "Cut through the middle of the robot, seen from the side. The angle sensor's board is drawn as part of the cap.", web)
    # M3: the bracket from above
    p = [(["diff_bracket"], GREEN)]
    pair("m3_bracket", old, new, p, "z", 249.0, (38, 82, -21, 21), [("a plain block:\nno holes at all", (60, 0), (60, 0), RED)],
         [("M4 thread for\nthe pivot bolt", (60, 11), (60, 1.6), "#0b6b5d"), ("4 x M3 thread", (60, -12), (71, -12), "#0b6b5d")], "The bracket from above. It is now also in the laser files, where it was missing.")
    # M6: one countersunk screw in the bogie plate
    x = 120.0
    p = [(["bogie_L"], GREY), (["bogie_ring_in_L", "bogie_ring_out_L"], GREEN), (["fast_bogie_J05_L"], STEEL)]
    lb = [("arm plate", (165, 129.6), (165, 127)), ("hub ring", (174, 129.6), (174, 127)), ("screw", (181, 123.2), (176, 123.2))]
    pair("m6_countersink", old, new, p, "x", x, (159, 184, 117, 131), lb + [("no countersink: the head\nis in solid metal", (167.5, 118.3), (163.8, 121), RED)],
         lb + [("countersink cut", (167.5, 118.3), (164, 120.6), "#0b6b5d")], "Cut through one M3 countersunk screw of the bogie hub, one of 66.")
    # P1: the wheel plate's bend, 1 x and 1.5 x the thickness
    fig, ax = plt.subplots(1, 2, figsize=(10.5, 4.8))
    t = 7.0
    for a, r, ti, c in ((ax[0], 7.0, "As drawn: 7 mm radius", RED), (ax[1], 10.5, "By the supplier's table: 10.5 mm", "#0b6b5d")):
        s = [(math.cos(w), math.sin(w)) for w in np.linspace(math.pi / 2, math.pi, 40)]
        cx, cy = r + t, -(r + t)
        poly = [(60, 0)] + [(cx + (r + t) * u, cy + (r + t) * v) for u, v in s] + [(0, -50), (t, -50)] + [(cx + r * u, cy + r * v) for u, v in s[::-1]] + [(60, -t)]
        a.fill(*zip(*poly), fc=GREY, ec=INK, lw=1.0)
        a.add_patch(plt.Circle((cx, cy), r, fill=False, ls="--", color=c))
        a.annotate("", (cx - r * 0.707, cy + r * 0.707), (cx, cy), arrowprops={"arrowstyle": "-|>", "color": c})
        a.text(cx + 1, cy - r - 2, f"R {r:g}", color=c, fontsize=12, va="top")
        a.set_title(ti, fontsize=13, fontweight="bold", color=c)
        a.set_xlim(-6, 64)
        a.set_ylim(-52, 6)
        a.set_aspect("equal")
        a.axis("off")
    fig.text(0.5, 0.03, "The wheel plate's bend, 7 mm 5052-H32. NOT changed in the CAD: a shop has to say what it can bend.", ha="center", fontsize=10, color="#4a545c")
    fig.savefig(OUT / "p1_bend_radius.png", dpi=110, facecolor="white")


if __name__ == "__main__":
    args = [a for a in sys.argv[1:3] if a != "--m7"]
    m7(*args) if "--m7" in sys.argv else main(*args)
