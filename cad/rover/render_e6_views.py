"""Explorer 6 general-arrangement drawings (front, top, left side; third angle) and a shaded picture, from the CAD.

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/render_e6_views.py [output folder]
Reads out/rover2.FCStd, out/rover2_parts_map.json, out/rover2_checks.json and out/e6_routes.json. Writes explorer6_front / _top /
_side / _general_arrangement .png (and the sheet as .pdf) and explorer6_hero.png. A z-buffer removes hidden parts; outlines are
drawn where the part or the surface changes. Dimensions are the CAD's own numbers.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import FreeCAD as App
import MeshPart
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import export_web_models as EW  # noqa: E402
import render_steps as RS  # noqa: E402

OUT = HERE / "out"
CHK = json.loads((OUT / "rover2_checks.json").read_text(encoding="utf-8"))
INK, DIM = "#1b2126", "#8a3b12"


def hexrgb(h):
    return np.array([int(h[i:i + 2], 16) for i in (1, 3, 5)]) / 255.0


def load():
    """[(triangles Nx3x3, rgb)] of every drawn part and cable."""
    pm = json.loads((OUT / "rover2_parts_map.json").read_text(encoding="utf-8"))
    doc = App.openDocument(str(OUT / "rover2.FCStd"))
    parts = []
    for o in doc.Objects:
        if not hasattr(o, "Shape") or o.Shape.isNull():
            continue
        s = EW.blocks(o.Shape) if o.Name.startswith(EW.BLOCKS) else o.Shape
        fast = o.Name.startswith("fast_")
        m = MeshPart.meshFromShape(Shape=s, LinearDeflection=0.8 if fast else 0.3, AngularDeflection=0.7 if fast else 0.3, Relative=False)
        p, t = m.Topology
        if not t:
            continue
        kind = pm.get(o.Name, {}).get("kind", "")
        col = {"Battery hatch": "#b4bcc4", "Inline cable plugs": "#f39c12", "Corner head pad": "#9aa3ad"}.get(kind, RS.colour_of(kind))
        P = np.array([[q.x, q.y, q.z] for q in p])
        parts.append((P[np.array(t)], hexrgb(col)))
    for c in EW.cables():
        P = np.array(c["pts"]) + np.array(c["assembled"])
        parts.append((P[np.array(c["tris"])], hexrgb(c["colour"])))
    return parts


def zrender(parts, right, up, px, lo=None, hi=None, ink=True):
    """-> (image HxWx3, (u0, v0, u1, v1) mm). right, up: unit vectors of the paper; px: pixels a mm."""
    right, up = (np.array(a, float) / np.linalg.norm(a) for a in (right, up))
    f = np.cross(right, up)                                   # towards the viewer
    light = f * 0.75 + up * 0.5 - right * 0.35
    light /= np.linalg.norm(light)
    B = np.stack([right, up, f])
    Q = [t @ B.T for t, _ in parts]
    al = np.concatenate([q.reshape(-1, 3) for q in Q])
    u0, v0 = al[:, 0].min() - 2, al[:, 1].min() - 2
    u1, v1 = al[:, 0].max() + 2, al[:, 1].max() + 2
    W, H = int((u1 - u0) * px) + 1, int((v1 - v0) * px) + 1
    Z = np.full((H, W), -1e9)
    ID = np.full((H, W), -1, int)
    NR = np.zeros((H, W, 3), np.float32)
    for i, (q, _) in enumerate(zip(Q, parts)):
        n = np.cross(q[:, 1] - q[:, 0], q[:, 2] - q[:, 0])
        ln = np.linalg.norm(n, axis=1)
        for k in np.nonzero(ln > 1e-9)[0]:
            t, nn = q[k], n[k] / ln[k]
            if abs(nn[2]) < 1e-3:
                continue
            x, y = (t[:, 0] - u0) * px, (v1 - t[:, 1]) * px
            a, b = max(int(np.ceil(x.min() - 0.5)), 0), min(int(np.floor(x.max() - 0.5)), W - 1)
            c, d = max(int(np.ceil(y.min() - 0.5)), 0), min(int(np.floor(y.max() - 0.5)), H - 1)
            if a > b or c > d:
                continue
            X, Y = np.meshgrid(np.arange(a, b + 1) + 0.5, np.arange(c, d + 1) + 0.5)
            den = (y[1] - y[2]) * (x[0] - x[2]) + (x[2] - x[1]) * (y[0] - y[2])
            if abs(den) < 1e-9:
                continue
            w0 = ((y[1] - y[2]) * (X - x[2]) + (x[2] - x[1]) * (Y - y[2])) / den
            w1 = ((y[2] - y[0]) * (X - x[2]) + (x[0] - x[2]) * (Y - y[2])) / den
            w2 = 1 - w0 - w1
            z = w0 * t[0, 2] + w1 * t[1, 2] + w2 * t[2, 2]
            m = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6) & (z > Z[c:d + 1, a:b + 1] + 1e-4)
            if m.any():
                Z[c:d + 1, a:b + 1][m] = z[m]
                ID[c:d + 1, a:b + 1][m] = i
                NR[c:d + 1, a:b + 1][m] = nn if nn[2] > 0 else -nn
    Lp = B @ light
    shade = 0.62 + 0.38 * np.clip(NR @ Lp, 0, 1)
    cols = np.stack([c for _, c in parts])
    img = np.ones((H, W, 3))
    on = ID >= 0
    img[on] = np.clip(cols[ID[on]] * shade[on][:, None] * 0.82 + 0.18, 0, 1)
    if ink:
        e = np.zeros((H, W), bool)
        for ax in (0, 1):
            s0 = [slice(None), slice(None)]
            s1 = [slice(None), slice(None)]
            s0[ax], s1[ax] = slice(0, -1), slice(1, None)
            s0, s1 = tuple(s0), tuple(s1)
            ch = (ID[s0] != ID[s1]) | ((NR[s0] * NR[s1]).sum(axis=2) < 0.82) | (np.abs(Z[s0] - Z[s1]) > 6.0)
            ch &= on[s0] | on[s1]
            e[s0] |= ch
        img[e] = img[e] * 0.12 + 0.88 * hexrgb(INK)
    H2, W2 = H // 2 * 2, W // 2 * 2                           # 2 x 2 average: smooth edges
    img = img[:H2, :W2].reshape(H2 // 2, 2, W2 // 2, 2, 3).mean(axis=(1, 3))
    return img, (u0, v1 - H2 / px, u0 + W2 / px, v1)


def dim_h(ax, x0, x1, y, text, ext=None):
    for x in (x0, x1):
        if ext is not None:
            ax.plot([x, x], [ext, y + (4 if y > ext else -4)], color=DIM, lw=0.5)
    ax.annotate("", (x0, y), (x1, y), arrowprops={"arrowstyle": "<|-|>", "color": DIM, "lw": 0.7, "mutation_scale": 7, "shrinkA": 0, "shrinkB": 0})
    ax.text((x0 + x1) / 2, y + 4, text, ha="center", va="bottom", fontsize=8, color=DIM)


def dim_v(ax, y0, y1, x, text, ext=None):
    for y in (y0, y1):
        if ext is not None:
            ax.plot([ext, x + (4 if x > ext else -4)], [y, y], color=DIM, lw=0.5)
    ax.annotate("", (x, y0), (x, y1), arrowprops={"arrowstyle": "<|-|>", "color": DIM, "lw": 0.7, "mutation_scale": 7, "shrinkA": 0, "shrinkB": 0})
    ax.text(x - 4, (y0 + y1) / 2, text, ha="right", va="center", rotation=90, fontsize=8, color=DIM)


def put(ax, im, dx=0.0, dy=0.0):
    img, (u0, v0, u1, v1) = im
    ax.imshow(img, extent=(u0 + dx, u1 + dx, v0 + dy, v1 + dy), interpolation="bilinear", zorder=1)


def facts():
    L = CHK["layout_mm"]
    ax, (lg, wd, ht) = L["axles_x"], L["overall_mm"]
    d = 2 * L["axle_z"]
    return {"axles": ax, "L": lg, "W": wd, "H": ht, "track": 2 * L["wheel_y"], "d": d, "floor": L["tray_floor_z"], "deck": L["deck_top_z"],
            "body_w": 2 * L["body_half_width"], "mass": CHK["mass"]["total_g"] / 1000}


def side_dims(ax, F, im, dx=0.0, dy=0.0):
    u0, v0, u1, v1 = im[1]
    X = {k: -v + dx for k, v in F["axles"].items()}           # the front is on the left
    b = F["d"] / 2
    x0, x1 = X["F"] - b, X["R"] + b
    dim_h(ax, X["F"], X["M"], dy - 38, f"{F['axles']['F'] - F['axles']['M']:.0f}", dy + b)
    dim_h(ax, X["M"], X["R"], dy - 38, f"{F['axles']['M'] - F['axles']['R']:.0f}", dy + b)
    dim_h(ax, x0, x1, dy - 78, f"{F['L']:.0f}", dy + b)
    xr = u1 + dx + 34
    dim_v(ax, dy, dy + F["floor"], xr, f"{F['floor']:.0f} belly", x1 - b)
    dim_v(ax, dy, dy + F["H"], xr + 38, f"{F['H']:.0f}", x1 - b)
    ax.text(X["M"], dy + b, f"Ø{F['d']:.0f}", ha="center", va="center", fontsize=8, color="white", zorder=5)
    ax.plot([x0 - 20, x1 + 20], [dy, dy], color=INK, lw=0.8)


def front_dims(ax, F, im, dx=0.0, dy=0.0):
    u0, v0, u1, v1 = im[1]
    t = F["track"] / 2
    dim_h(ax, -t + dx, t + dx, dy - 38, f"{F['track']:.0f} track", dy)
    dim_h(ax, -F["W"] / 2 + dx, F["W"] / 2 + dx, dy - 78, f"{F['W']:.0f}", dy + 40)
    ax.plot([u0 + dx - 20, u1 + dx + 20], [dy, dy], color=INK, lw=0.8)


def top_dims(ax, F, im, dx=0.0, dy=0.0):
    u0, v0, u1, v1 = im[1]
    dim_v(ax, -F["body_w"] / 2 + dy, F["body_w"] / 2 + dy, u1 + dx + 34, f"{F['body_w']:.0f} body tray", -F["axles"]["R"] + dx - 60)
    dim_v(ax, -F["W"] / 2 + dy, F["W"] / 2 + dy, u1 + dx + 72, f"{F['W']:.0f}", -F["axles"]["R"] + dx)


def single(name, title, im, dims, F, folder, plt):
    u0, v0, u1, v1 = im[1]
    x0, x1, y0, y1 = u0 - 60, u1 + 120, v0 - 110, v1 + 60
    fig, ax = plt.subplots(figsize=((x1 - x0) / 62, (y1 - y0) / 62), dpi=200)
    put(ax, im)
    dims(ax, F, im)
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.text(x0 + 8, y1 - 8, title, fontsize=13, weight="bold", color=INK, va="top")
    ax.text(x0 + 8, y0 + 8, "Salbotics Explorer 6. Concept CAD, not built. Dimensions in mm, from the CAD. Cables drawn straight between clips.",
            fontsize=7, color="#5f6b73")
    fig.savefig(folder / f"explorer6_{name}.png", bbox_inches="tight", pad_inches=0.1, facecolor="white")
    plt.close(fig)


def sheet(S, T, FR, F, folder, plt):
    """Third angle: the left side is the main view; the robot's front view on its left, the top view above it."""
    fig = plt.figure(figsize=(16.54, 11.69), dpi=160)         # A3
    ax = fig.add_axes([0.02, 0.02, 0.96, 0.96])
    sx = S[1]
    gap = 150.0
    fx = sx[0] - gap - FR[1][2]
    ty = sx[3] + 90.0 - T[1][1]
    put(ax, S)
    side_dims(ax, F, S)
    put(ax, FR, fx, 0)
    front_dims(ax, F, FR, fx, 0)
    put(ax, T, 0, ty)
    top_dims(ax, F, T, 0, ty)
    for x, y, t in ((sx[0], -118, "LEFT SIDE (front at left)"), (FR[1][0] + fx, -118, "FRONT"), (T[1][0], T[1][3] + ty + 14, "TOP")):
        ax.text(x, y, t, fontsize=10, weight="bold", color=INK)
    X0, X1, Y0 = FR[1][0] + fx - 50, sx[2] + 130, -290.0
    Y1 = Y0 + (X1 - X0) * (11.69 * 0.96) / (16.54 * 0.96)
    Y1 = max(Y1, T[1][3] + ty + 50)
    X1 = max(X1, X0 + (Y1 - Y0) * 16.54 / 11.69)
    # facts panel, left of the top view
    tx, yy = X0 + 40, T[1][3] + ty - 10
    ax.text(tx, yy, "Explorer 6", fontsize=26, weight="bold", color=INK, va="top")
    ax.text(tx, yy - 62, "\n".join([
        "Six-wheel rocker-bogie robot with a powered knee", "in each rocker and four steered corners.", "",
        f"Overall            {F['L']:.0f} x {F['W']:.0f} x {F['H']:.0f} mm", f"Wheels             6 x Ø{F['d']:.0f} mm, all driven",
        f"Steering           4 corners, ±60°", f"Mass               {F['mass']:.1f} kg (calculated)",
        "Design step        150 mm kerb (calculated)", "Body lift          +29 / -34 mm (calculated)"]),
        fontsize=10.5, color=INK, va="top", family="DejaVu Sans Mono", linespacing=1.5)
    # title block
    bx0, bx1, by0, by1 = X1 - 560, X1 - 14, Y0 + 14, Y0 + 122
    ax.plot([bx0, bx1, bx1, bx0, bx0], [by0, by0, by1, by1, by0], color=INK, lw=1.0)
    ax.plot([bx0, bx1], [by0 + 62, by0 + 62], color=INK, lw=0.6)
    ax.plot([bx0 + 280, bx0 + 280], [by0, by0 + 62], color=INK, lw=0.6)
    ax.text(bx0 + 10, by1 - 8, "SALBOTICS EXPLORER 6: GENERAL ARRANGEMENT", fontsize=10.5, weight="bold", va="top", color=INK)
    ax.text(bx0 + 10, by1 - 30, "Concept CAD. Not built, not measured.", fontsize=8.5, va="top", color=DIM)
    ax.text(bx0 + 10, by0 + 54, "Design decisions: M. Solehuddin\nAI-assisted CAD and calculations\nsalbotics.uk", fontsize=8, va="top", color=INK)
    ax.text(bx0 + 290, by0 + 54, "Third-angle projection, mm\nDo not scale. 2 Dec 2026\nCables straight between clips", fontsize=8, va="top", color=INK)
    ax.plot([X0 + 4, X1 - 4, X1 - 4, X0 + 4, X0 + 4], [Y0 + 4, Y0 + 4, Y1 - 4, Y1 - 4, Y0 + 4], color=INK, lw=1.4)
    ax.set_xlim(X0, X1)
    ax.set_ylim(Y0, Y1)
    ax.set_aspect("equal")
    ax.axis("off")
    for e in ("png", "pdf"):
        fig.savefig(folder / f"explorer6_general_arrangement.{e}", facecolor="white")
    plt.close(fig)


def hero(parts, folder, plt):
    a, e = np.radians(-38.0), np.radians(24.0)
    f = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    right = np.cross([0, 0, 1.0], f)
    right /= np.linalg.norm(right)
    img, (u0, v0, u1, v1) = zrender(parts, right, np.cross(f, right), 4.0)
    w, h = u1 - u0, v1 - v0
    H = max(h + 190, (w + 80) * 627 / 1200)
    W = H * 1200 / 627
    fig = plt.figure(figsize=(12, 6.27), dpi=200)
    ax = fig.add_axes([0, 0, 1, 1])
    cx, cy = (u0 + u1) / 2, (v0 + v1) / 2
    ax.imshow(img, extent=(u0, u1, v0, v1), interpolation="bilinear")
    x0, y0 = cx - W * 0.56, cy - H * 0.47
    ax.set_xlim(x0, x0 + W)
    ax.set_ylim(y0, y0 + H)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.text(x0 + W * 0.035, y0 + H * 0.93, "Explorer 6", fontsize=30, weight="bold", color=INK, va="top")
    ax.text(x0 + W * 0.037, y0 + H * 0.825, "Six-wheel rocker-bogie robot, powered knees\nConcept CAD, not built", fontsize=11.5, color="#48535b", va="top", linespacing=1.5)
    ax.text(x0 + W * 0.965, y0 + H * 0.05, "salbotics.uk", fontsize=11.5, color=DIM, ha="right")
    fig.savefig(folder / "explorer6_hero.png", facecolor="white")
    plt.close(fig)


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    folder = Path(sys.argv[1]) if len(sys.argv) > 1 else OUT / "rover2_img"
    folder.mkdir(parents=True, exist_ok=True)
    parts, F = load(), facts()
    print("parts", len(parts), "triangles", sum(len(t) for t, _ in parts), flush=True)
    S = zrender(parts, (-1, 0, 0), (0, 0, 1), 5.0)            # from the left: the front is on the left
    T = zrender(parts, (-1, 0, 0), (0, -1, 0), 5.0)           # from above
    FR = zrender(parts, (0, 1, 0), (0, 0, 1), 5.0)            # from the front
    print("views", [tuple(round(v, 1) for v in im[1]) for im in (S, T, FR)], flush=True)
    single("side", "Left side", S, side_dims, F, folder, plt)
    single("top", "Top", T, top_dims, F, folder, plt)
    single("front", "Front", FR, front_dims, F, folder, plt)
    sheet(S, T, FR, F, folder, plt)
    hero(parts, folder, plt)
    print("wrote", folder)


if __name__ == "__main__":
    main()
