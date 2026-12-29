"""Pictures for the Explorer 6 assembly manual, in the style of a model-kit booklet, drawn from the CAD.

    "C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/e6_manual_draw.py check         every part and screw used exactly once?
    "C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/e6_manual_draw.py draw [n/m]    step pictures (n/m: every m-th step, to run side by side)
Reads out/rover2.FCStd and the screw records in out/rover2_checks.json; steps in e6_manual_steps.py. Writes out/manual/ (not
committed): one PNG a step, small part pictures, steps.json for e6_manual_docx.py. Run build_rover2.py first.
"""
from __future__ import annotations

import collections
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE)]
import FreeCAD as App  # noqa: E402
import Part  # noqa: E402
import numpy as np  # noqa: E402
import vtk  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402
from vtk.util import numpy_support as ns  # noqa: E402

import e6_manual_steps as M  # noqa: E402

OUT = HERE / "out" / "manual"
OLD, EDGE = "#e4e7ea", (.08, .09, .1)
YEL, RED, BLUE, STEEL, GREEN, ORANGE = "#f2b134", "#e4572e", "#7fb2e5", "#4a90c2", "#3c9d5d", "#e4572e"

# name prefix (longest wins) -> (label in the parts box, colour)
LABEL = {
    "tray": ("body tray", "#9fb4c7"), "wall_doubler": ("wall plate", "#4a90c2"), "rocker_block": ("clamp post", "#5fb3b3"),
    "rocker_shaft": ("pivot shaft", "#c9a0dc"), "pivot_grommet": ("rubber ring", "#444b52"), "deck": ("deck", "#9fb4c7"),
    "diff_bracket": ("bar bracket", "#5fb3b3"), "deck_hatch": ("hatch", "#9fb4c7"), "hatch_posts": ("hatch post", "#e59866"),
    "elec_shelf": ("shelf", "#9fb4c7"), "standoffs_brain": ("post M3 x 10", YEL), "brain": ("brain board", GREEN),
    "nose_bracket": ("laser bracket", "#e59866"), "tof_": ("laser sensor", "#9b6fc4"), "grid_bracket_front": ("front bracket (F)", "#e59866"),
    "grid_bracket_rear": ("rear bracket (R)", "#e59866"), "grid_": ("floor sensor", "#9b6fc4"), "battery_tray": ("battery tray", "#9fb4c7"),
    "motor_pack": ("motor pack", "#4a90c2"), "control_pack": ("control pack", "#5fb3b3"), "tray_handle": ("handle", "#e59866"),
    "rocker": ("rear arm plate", "#d8b365"), "rocker_ring": ("hub ring", "#5fb3b3"), "rocker_doubler": ("hub plate", "#4a90c2"),
    "rocker_root": ("root plate", "#e59866"), "rocker_tube": ("tube", "#8fc1a9"), "rocker_tsp": ("sleeve", RED),
    "rocker_sw_a": ("side plate a", "#4a90c2"), "rocker_sw_b": ("side plate b", "#4a90c2"), "spacer_knee_rear:0": ("large sleeve", RED),
    "spacer_knee_rear:1": ("pin sleeve", RED), "spacer_knee_rear:2": ("ring 4 mm", RED), "spacer_knee_front": ("ring 4 mm", RED),
    "bearing_rocker": ("bearing 61905", BLUE), "bearing_front": ("bearing 61905", BLUE), "front_arm": ("front arm plate", "#8fc1a9"),
    "front_ring": ("hub ring", "#5fb3b3"), "front_doubler": ("hub plate", "#4a90c2"), "front_arm_tube": ("tube", "#d8b365"),
    "front_arm_tsp": ("sleeve", RED), "front_sw_a": ("side plate a", "#4a90c2"), "front_sw_b": ("side plate b", "#4a90c2"),
    "front_dbl_b": ("end plate", "#e59866"), "spacer_shaft:0": ("ring 6 mm", RED), "spacer_shaft": ("ring 1 mm", RED),
    "bogie": ("bogie plate", "#e59866"), "bogie_ring_in": ("inner ring", "#5fb3b3"), "bogie_ring_out": ("outer ring", "#4a90c2"),
    "bogie_tube": ("tube", "#8fc1a9"), "bogie_tsp": ("sleeve", RED), "bogie_sw": ("side plate", "#4a90c2"),
    "bearing_bogie": ("bearing 6201", BLUE), "head_F": ("corner plate F", "#d8b365"), "head_M": ("corner plate M", "#d8b365"),
    "head_R": ("corner plate R", "#d8b365"), "head_doubler": ("lower seat plate", "#4a90c2"), "head_pad": ("upper seat plate", "#5fb3b3"),
    "standoffs": ("post M3 x 20", YEL), "bearing_head": ("bearing 608", BLUE), "spacer_kingpin:1": ("sleeve 4 mm", RED),
    "spacer_kingpin:0": ("ring 2 mm", RED), "knuckle": ("wheel plate", "#4a90c2"), "motor_": ("wheel motor", GREEN), "motor_shaft": (None, "#b9bec3"),
    "pin_tray": ("battery pin", YEL), "standoffs_drive": ("post M3 x 8", YEL), "drive_board": ("drive board", GREEN),
    "standoffs_imu": ("nylon post 5 mm", YEL), "imu": ("tilt sensor", "#9b6fc4"), "standoffs_grid_hub": ("nylon post 5 mm", YEL),
    "grid_hub": ("sensor hub", "#9b6fc4"), "bec": ("servo supply", "#c0504d"), "relay_k1": ("relay K1 (big)", "#444b52"),
    "relay_k2": ("relay K2 (small)", "#6b747c"), "plug_bracket": ("plug bracket", "#e59866"), "inline_plugs": ("cable plugs (set)", "#6b747c"),
    "standoffs_shelf": ("post M3 x 35", YEL), "standoffs_mdd3a": ("post M3 x 6", YEL), "mdd3a": ("motor driver", GREEN),
    "switch_motor": ("motor switch", "#444b52"), "switch_control": ("control switch", "#444b52"), "reset_button": ("RESET button", "#3465a4"),
    "estop:0": ("emergency stop", "#d62828"), "estop:1": (None, "#e9c46a"), "estop:2": ("its ring nut", YEL), "estop:3": ("its contact block", "#6b747c"),
    "pin_knee_rear": ("rear knee pin", "#c9a0dc"), "horn_ball": ("ball joint", YEL), "diff_bar": ("balance bar", "#c0504d"),
    "sensor_cap_diff": ("angle sensor", "#9b6fc4"), "sensor_cap_bogie": ("angle sensor", "#9b6fc4"), "bar_ball": ("ball joint", YEL),
    "link": ("link", "#c0504d"), "bogie_bolt": ("bogie bolt", "#c9a0dc"), "bogie_nut:0": ("washer M10", YEL), "bogie_nut:1": ("nut M10", YEL),
    "bogie_nut:2": ("thin nut M10", YEL), "pin_knee_front": ("front knee pin", "#c9a0dc"), "pin_damper_top": ("damper pin, top", "#c9a0dc"),
    "pin_damper_bottom": ("damper pin, bottom", "#c9a0dc"), "actuator": ("knee actuator", "#9b6fc4"), "actuator_rod": (None, "#b9bec3"),
    "damper": ("oil damper", "#e9c46a"), "damper_rod": (None, "#b9bec3"), "kingpin": ("shoulder bolt 8 x 20", YEL), "kingpin_nut": ("thin nut M6", YEL),
    "hub": ("wheel hub", "#c9a0dc"), "horn": ("servo disc", BLUE), "steer_clamp": ("steering clamp", "#e59866"), "servo_plate": ("servo plate", "#5fb3b3"), "servo_": ("steering servo", "#3465a4"),
    "wheel": ("wheel 130 mm", "#50575e"),
}
UNIT_LABEL = {"A": ("unit A: body tray", "#9fb4c7"), "B1": ("unit B1: deck", "#9fb4c7"), "B2": ("unit B2: hatch", "#9fb4c7"), "C": ("unit C: brain shelf", GREEN),
              "E": ("unit E: batteries", "#4a90c2"), "F": ("unit F: rear arm", "#d8b365"), "G": ("unit G: front arm", "#8fc1a9"), "H": ("unit H: bogie", "#e59866"),
              "J:R": (None, "#d8b365"), "J:F": (None, "#e59866"), "J:M": (None, "#e59866"), "K": ("unit K: wheel motor", GREEN), "9": (None, "#c9a0dc"), "12": (None, "#c9a0dc"),
              "L1": ("unit L1: disc and clamp", "#e59866"), "L2": (None, "#5fb3b3"), "L3": ("unit L: steering servo", "#3465a4"),
              "D1": ("unit D1: lasers", "#e59866"), "D2": ("unit D2: floor sensors", "#e59866")}
KEYS = {"ISO 4762 M3": "hex key 2.5 mm", "ISO 4762 M4": "hex key 3 mm", "ISO 7380-1 M3": "hex key 2 mm", "ISO 7380-1 M4": "hex key 2.5 mm",
        "ISO 10642 M3": "hex key 2 mm", "ISO 10642 M4": "hex key 2.5 mm", "ISO 7379 8": "hex key 4 mm", "DIN 471 25": "circlip pliers",
        "ISO 4032 M8": "13 mm spanner"}
HEADS = {"ISO 4762": "screw", "ISO 7380-1": "round-head screw", "ISO 10642": "flat-head screw"}

DOC = App.openDocument(str(HERE / "out" / "rover2.FCStd"))
SH = {o.Label: o.Shape for o in DOC.Objects if hasattr(o, "Shape") and not o.Shape.isNull()}
PARTS = {(n, i) for n, s in SH.items() if not n.startswith("fast_") for i in range(len(s.Solids))}


def look(name, piece=None):
    """(label, colour) of a part; a piece's own entry first, then the longest name prefix."""
    base = re.sub(r"_(L|Rt)$", "", name)
    own = f"{re.sub(r'_[FMR]$', '', base)}:{piece}"
    if own in LABEL:
        return LABEL[own]
    for k in sorted((q for q in LABEL if ":" not in q), key=len, reverse=True):
        if base == k or base.startswith(k if k.endswith("_") else k + "_"):
            return LABEL[k]
    raise KeyError(name)


# ---------------------------------------------------------------- screws: every solid of the fast_ groups to its record
def screw_rows():
    rows = json.loads((HERE / "out" / "rover2_checks.json").read_text(encoding="utf-8"))["fasteners"]["rows"]
    out = []
    for r in rows:
        if "drawn as" in r["what"] or "drawn in" in r["what"]:
            continue
        for sd in ("L", "Rt") if r["side"] == "L+Rt" else (r["side"],):
            m = -1 if (r["side"] == "L+Rt" and sd == "Rt") else 1
            p, a = r["head_p"], r["axis"]
            q = dict(r, p=np.array((p[0], m * p[1], p[2])), a=np.array((a[0], m * a[1], a[2]), float), solids=[])
            q["s"] = sd if sd in ("L", "Rt") else ("L" if p[1] > 1 else "Rt" if p[1] < -1 else "mid")
            g = r["group"]
            q["lab"] = f"fast_body_{r['joint']}" if g == "body" else (f"fast_dowel_{r['joint']}_{sd}" if g in ("L", "Rt") else f"fast_{g}_{r['joint']}_{sd}")
            out.append(q)
    left = []
    for lab in [n for n in SH if n.startswith("fast_")]:
        mine = [r for r in out if r["lab"] == lab]
        for i, so in enumerate(SH[lab].Solids):
            c = np.array(tuple(so.BoundBox.Center))
            best = None
            for r in mine:
                d = c - r["p"]
                t = float(d @ r["a"])
                off = float(np.linalg.norm(d - t * r["a"]))
                far = max(0.0, -t - 5.0, t - 50.0) + (abs(t) * .02)
                if off < 1.2 and (best is None or far < best[0]):
                    best = (far, r, t)
            if best is None:
                left.append((lab, i))
            else:
                r, t = best[1], best[2]
                nut = r["end"] in ("nut", "nyloc") and r["stack_mm"] and t > r["stack_mm"] and so.BoundBox.DiagonalLength < 14
                r["solids"].append((lab, i, "nut" if nut else "head"))
    assert not left, f"screw pieces without a record: {left[:5]}"
    for r in [q for q in out if not q["solids"]]:             # the middle corners' dowels: in the records, not drawn in the CAD
        assert r["what"].startswith("dowel") and r["own"][0] == "head_M", r["what"]
        n = f"fast_undrawn_{r['s']}_{len(SH)}"
        L = float(re.search(r"x (\d+)", r["item"]).group(1))
        SH[n] = Part.makeCompound([Part.makeCylinder(1.5, L, App.Vector(*(r["p"] + r["a"] * .25)), App.Vector(*r["a"]))])
        r["solids"].append((n, 0, "head"))
    return out


ROWS = screw_rows()


def pick(e, s, c):
    """The screw records one S() entry means, for a side and a corner (None: all)."""
    txt = e["text"].format(c=c or "", s=s or "")
    res = []
    for r in ROWS:
        if not re.fullmatch(e["joint"], r["joint"]) or (s and r["s"] != s):
            continue
        if txt.startswith("=") and r["what"] != txt[1:] or not txt.startswith("=") and txt not in r["what"]:
            continue
        if c and r["what"].startswith("dowel") and r["own"][0] != f"head_{c}":
            continue
        if e["only"] in ("inner", "outer") and (abs(r["p"][1]) < 135) != (e["only"] == "inner"):
            continue
        res.append(r)
    assert res, (e, s, c)
    return res


def combos(st):
    return [(s, c) for s in st.get("ss", (None,)) for c in st.get("cs", (None,))]


def pieces(st, s, c, moves=True):
    """Everything a step adds for one side and corner: [(cad name, solid, move, colour, label, kind, record)]."""
    res = []
    for e in st["new"]:
        if e["k"] == "part":
            n = e["name"].format(s=s, c=c)
            for i in ([e["piece"]] if e["piece"] is not None else range(len(SH[n].Solids))):
                lab, col = look(n, i)
                res.append((n, i, e["move"], e["col"] or col, lab, "part", None))
        elif e["k"] == "screw":
            for r in pick(e, s, c):
                for lab, i, w in r["solids"]:
                    if e["only"] in ("head", "nut") and w != e["only"]:
                        continue
                    mv = -r["a"] * e["head"] if w == "head" else r["a"] * e["nut"]
                    res.append((lab, i, tuple(mv), YEL, None, w, r))
        elif e["k"] == "unit":
            col = UNIT_LABEL[e["letter"]][1]
            for n, i, _m, cc, _l, k, r in unit(e["letter"], s, c):
                res.append((n, i, e["move"], cc if st.get("cols") else (col if k in ("part", "unit") else "#d9dde0"), None, "unit", r))
    return res


BYID = {st["id"]: st for st in M.STEPS}


def unit(letter, s, c):
    let, _, cor = letter.partition(":")
    res = []
    for st in M.STEPS:
        if st["id"] != let and not (let.isalpha() and st["id"][0] == let):
            continue
        cc = cor or c
        if "cs" in st and cc and cc not in st["cs"]:
            continue
        for a, b in combos(st):
            if (s and a and a != s) or (cc and b and b != cc):
                continue
            res += pieces(st, a, b)
    return res


def all_pieces(st):
    return [p for s, c in combos(st) for p in pieces(st, s, c)]


def check():
    seen, placed = collections.Counter(), collections.Counter()
    for st in M.STEPS:
        for n, i, _m, _c, _l, k, _r in all_pieces(st):
            if k == "unit":
                placed[(n, i)] += 1
            elif st.get("fromunits") and seen[(n, i)]:
                placed[(n, i)] += 1
            else:
                seen[(n, i)] += 1
    every = PARTS | {(r[0], r[1]) for q in ROWS for r in q["solids"]}
    miss, twice = sorted(every - set(seen)), [k for k, v in seen.items() if v > 1]
    shop = {(p[0], p[1]) for st in M.STEPS if st["id"][0].isalpha() for p in all_pieces(st)}
    start = {(p[0], p[1]) for p in unit("A", None, None)}
    lost = sorted(shop - start - set(placed))
    again = [k for k, v in placed.items() if v > (2 if k in {(p[0], p[1]) for i in ("9", "12", "L1") for p in all_pieces(BYID[i])} else 1)]
    print("solids in the CAD", len(every), "| missing", len(miss), miss[:12], "| used twice", len(twice), twice[:12])
    print("workshop solids never fitted to the robot", len(lost), lost[:12], "| fitted twice", len(again), again[:8])
    print("screws, dowels and clips", len(ROWS))
    return not (miss or twice or lost or again)


# ---------------------------------------------------------------- drawing
_mesh = {}


def mesh(name, i):
    if (name, i) not in _mesh:
        so = name if not isinstance(name, str) else SH[name].Solids[i]
        v, f = so.tessellate(0.1)
        p, f = np.array([(q.x, q.y, q.z) for q in v]), np.array(f)
        pd, pts, ca = vtk.vtkPolyData(), vtk.vtkPoints(), vtk.vtkCellArray()
        pts.SetData(ns.numpy_to_vtk(p, deep=1))
        ca.SetCells(len(f), ns.numpy_to_vtkIdTypeArray(np.hstack([np.full((len(f), 1), 3), f]).astype(np.int64).ravel(), deep=1))
        pd.SetPoints(pts)
        pd.SetPolys(ca)
        cl = vtk.vtkCleanPolyData()
        cl.SetInputData(pd)
        cl.ToleranceIsAbsoluteOn()
        cl.SetAbsoluteTolerance(1e-4)
        cl.Update()
        b = so.BoundBox
        _mesh[(name, i)] = (cl.GetOutput(), np.array([[b.XMin, b.YMin, b.ZMin], [b.XMax, b.YMax, b.ZMax]]))
    return _mesh[(name, i)]


class Scene:
    def __init__(self, view, size):
        self.v = np.array(view, float) / np.linalg.norm(view)
        self.size, self.pts, self.lines = size, [], []
        self.ren = vtk.vtkRenderer()
        self.ren.SetBackground(1, 1, 1)
        self.right = np.cross((0, 0, 1), self.v)
        self.right /= np.linalg.norm(self.right)
        self.up = np.cross(self.v, self.right)

    def add(self, name, i, move=(0, 0, 0), col=OLD, edge=2.4, fit=True, home=True):
        pd, bb = mesh(name, i)
        tf = vtk.vtkTransform()
        tf.Translate(*[float(k) for k in move])
        m = vtk.vtkPolyDataMapper()
        m.SetInputData(pd)
        m.ScalarVisibilityOff()
        m.SetResolveCoincidentTopologyToPolygonOffset()
        m.SetRelativeCoincidentTopologyPolygonOffsetParameters(1.2, 2)
        a = vtk.vtkActor()
        a.SetMapper(m)
        a.SetUserTransform(tf)
        q = a.GetProperty()
        q.SetColor(*[int(col[j:j + 2], 16) / 255 for j in (1, 3, 5)])
        q.SetInterpolationToFlat()
        q.SetAmbient(.64)
        q.SetDiffuse(.42)
        q.SetSpecular(0)
        self.ren.AddActor(a)
        fe = vtk.vtkFeatureEdges()
        fe.SetInputData(pd)
        fe.SetFeatureAngle(28)
        fe.BoundaryEdgesOff()
        fe.NonManifoldEdgesOff()
        fe.ManifoldEdgesOff()
        fe.ColoringOff()
        si = vtk.vtkPolyDataSilhouette()
        si.SetInputData(pd)
        si.SetDirectionToSpecifiedVector()
        si.SetVector(*(-self.v))
        si.SetEnableFeatureAngle(0)
        si.BorderEdgesOff()
        for flt, w in ((fe, edge * .65), (si, edge)):
            self._line(flt.GetOutputPort(), w, EDGE, tf)
        if fit:
            for mv in ((move, (0, 0, 0)) if home else (move,)):
                c = bb + np.array(mv, float)
                self.pts += [(c[x][0], c[y][1], c[z][2]) for x in (0, 1) for y in (0, 1) for z in (0, 1)]

    def _line(self, port, w, col, tf=None):
        em = vtk.vtkPolyDataMapper()
        em.SetInputConnection(port)
        em.ScalarVisibilityOff()
        ea = vtk.vtkActor()
        ea.SetMapper(em)
        if tf is not None:
            ea.SetUserTransform(tf)
        p = ea.GetProperty()
        p.SetColor(*col)
        p.LightingOff()
        self.ren.AddActor(ea)
        self.lines.append((p, w))

    def dash(self, a, b, step=7.0, w=2.6):
        a, b = np.array(a, float), np.array(b, float)
        n = max(1, int(np.linalg.norm(b - a) / step))
        app = vtk.vtkAppendPolyData()
        for k in range(0, n, 2):
            ls = vtk.vtkLineSource()
            ls.SetPoint1(*(a + (b - a) * k / n))
            ls.SetPoint2(*(a + (b - a) * min(1, (k + 1) / n)))
            ls.Update()
            app.AddInputData(ls.GetOutput())
        app.Update()
        self._line(app.GetOutputPort(), w, (.89, .34, .18))

    def render(self, margin=1.07, ss=2):
        W, H = self.size
        P = np.array(self.pts)
        u, w = P @ self.right, P @ self.up
        self.half = max((w.max() - w.min()) / 2, (u.max() - u.min()) / 2 * H / W) * margin
        d = P @ self.v
        foc = self.right * (u.min() + u.max()) / 2 + self.up * (w.min() + w.max()) / 2 + self.v * (d.min() + d.max()) / 2
        cam = self.ren.GetActiveCamera()
        cam.ParallelProjectionOn()
        cam.SetFocalPoint(*foc)
        cam.SetPosition(*(foc + self.v * 3000))
        cam.SetViewUp(0, 0, 1)
        cam.SetParallelScale(self.half)
        cam.SetClippingRange(1500, 4500)
        self.ren.AutomaticLightCreationOff()
        for dr, k in ((self.up + self.right * -.5 + self.v * .6, 1.0), (self.right, .35), (-self.up, .25)):
            li = vtk.vtkLight()
            li.SetPositional(0)
            li.SetPosition(*(foc + dr * 1000))
            li.SetFocalPoint(*foc)
            li.SetIntensity(k)
            self.ren.AddLight(li)
        rw = vtk.vtkRenderWindow()
        rw.SetOffScreenRendering(1)
        rw.SetMultiSamples(8)
        rw.SetSize(W * ss, H * ss)
        rw.AddRenderer(self.ren)
        for p, wd in self.lines:
            p.SetLineWidth(wd * ss)
        rw.Render()
        g = vtk.vtkWindowToImageFilter()
        g.SetInput(rw)
        g.ReadFrontBufferOff()
        g.Update()
        im = g.GetOutput()
        x, y, _ = im.GetDimensions()
        a = ns.vtk_to_numpy(im.GetPointData().GetScalars()).reshape(y, x, -1)[::-1, :, :3].astype("uint8")
        self.im = Image.fromarray(a).resize((W, H), Image.LANCZOS)
        self.dr, self.foc = ImageDraw.Draw(self.im), foc
        rw.Finalize()
        return self

    def px(self, p):
        W, H = self.size
        k = H / 2 / self.half
        return np.array(((np.dot(p, self.right) - self.foc @ self.right) * k + W / 2, H / 2 - (np.dot(p, self.up) - self.foc @ self.up) * k))

    def arrow(self, a, b, w=15):
        p, q = np.array(a, float), np.array(b, float)
        d = q - p
        n_ = np.linalg.norm(d)
        d /= n_
        n = np.array((-d[1], d[0]))
        h = min(n_ * .55, w * 2.2)
        pts = [p + n * w / 2, q - d * h + n * w / 2, q - d * h + n * w * 1.2, q, q - d * h - n * w * 1.2, q - d * h - n * w / 2, p - n * w / 2]
        self.dr.polygon([tuple(k) for k in pts], fill=ORANGE)
        self.dr.line([tuple(k) for k in pts + pts[:1]], fill="white", width=3)


def boxes(items):
    b = np.array([mesh(n, i)[1] + np.array(m, float) for n, i, m in items])
    return np.array([b[:, 0].min(0), b[:, 1].max(0)])


def corners8(b):
    return [(b[x][0], b[y][1], b[z][2]) for x in (0, 1) for y in (0, 1) for z in (0, 1)]


def step_scene(st, robot, size=(1700, 1460)):
    s, c = combos(st)[0]
    new = pieces(st, s, c)
    at = {(p[0], p[1]): np.array(next((v for k, v in st.get("at", {}).items() if p[0].startswith(k)), (0, 0, 0)), float) for p in new}
    new = [(p[0], p[1], tuple(np.array(p[2], float) + at[p[0], p[1]]), *p[3:]) for p in new]
    old = list(robot) if st["base"] == "robot" else []
    for b in ([] if st["base"] == "robot" else st["base"]):
        x = BYID[b]
        cc = c if c in x.get("cs", ()) else x.get("cs", (None,))[0]
        for a in x.get("ss", (None,)) if "ss" in x and s is None else ((s,) if "ss" in x else (None,)):
            old += [(p[0], p[1]) for p in pieces(x, a, cc if "cs" in x else None)]
    for u in st.get("start", []):
        old += [(p[0], p[1]) for p in unit(u, s, c)]
    mine = {(p[0], p[1]) for p in new}
    sc = Scene(st["view"], size)
    new_all = new
    if st.get("bar"):
        new_all = [p for ss_ in st["ss"] for p in pieces(st, ss_, None)]
        mine = {(p[0], p[1]) for p in new_all}
    for k in dict.fromkeys(old):
        if k not in mine and not k[0].startswith(tuple(st.get("hide", ["?"]))):
            # "show": fitted parts that must be in the picture; "tint": the fitted part the text talks about
            sc.add(k[0], k[1], (0, 0, 0), look(*k)[1] if k[0] in st.get("tint", ()) else OLD, edge=1.7,
                   fit=k[0] in st.get("show", ()) or (st["base"] != "robot" and not st.get("start") and st["id"][0] in "ABCDEFGHKL"))
    for n, i, mv, col, _l, _k, _r in new_all:
        sc.add(n, i, mv, col, home=not st.get("at"))
    if st.get("bar"):
        sc.add(Part.makeCylinder(12.5, 290, App.Vector(0, -145, 195), App.Vector(0, 1, 0)), 0, (0, 0, 105), "#c9a0dc")
    # pull-out lines: along each screw, and one for each moved part or unit
    groups = {}
    for n, i, mv, _c, lab, k, r in new_all:
        go = np.array(mv, float) - at.get((n, i), 0)
        if np.linalg.norm(go) < 5:
            continue
        key = ("s", id(r), k) if r is not None and k != "unit" else ("u", tuple(mv)) if k == "unit" else ("p", n if lab and lab not in ("tube",) else n, tuple(mv))
        groups.setdefault(key, []).append((n, i, mv))
    for key, it in groups.items():
        home, away = boxes([(n, i, at.get((n, i), (0, 0, 0))) for n, i, _m in it]), boxes(it)
        sc.dash(away.mean(0), home.mean(0), w=1.8 if key[0] == "s" else 2.6)
    sc.render()
    big = [(k, v) for k, v in groups.items() if k[0] in "pu"]
    seen, gone = set(), lambda q: np.array(q[0][2], float) - at.get((q[0][0], q[0][1]), 0)
    for key, it in sorted(big, key=lambda kv: -np.linalg.norm(np.ptp(boxes(kv[1]), axis=0))):
        d = tuple(np.round(gone(it) / np.linalg.norm(gone(it)), 1))
        if d in seen or len(seen) >= st.get("arrows", 2):
            continue
        seen.add(d)
        away = np.array([sc.px(p) for p in corners8(boxes(it))])
        v = sc.px(np.zeros(3)) - sc.px(gone(it))
        L = np.linalg.norm(v)
        if L < 25:
            continue
        v /= L
        n = np.array((-v[1], v[0]))
        W, H = sc.size
        best = None
        if st.get("arrow_at"):
            m = np.array(st["arrow_at"], float)
            sc.arrow(m - v * 65, m + v * 65)
            continue
        ln = min(max(L * .8, 70), 150)
        for off in range(40, 620, 20):                       # the nearest empty place beside the moved part
            for sg in (1, -1):
                for sl in (0, -.35, .35):
                    m = away.mean(0) + n * sg * off + v * sl * L
                    a, b = m - v * ln / 2, m + v * ln / 2
                    if not all(20 < q[0] < W - 20 and 20 < q[1] < H - 20 for q in (a, b)):
                        continue
                    crop = np.asarray(sc.im.crop([int(t) for t in (*(np.minimum(a, b) - 18), *(np.maximum(a, b) + 18))]))
                    bad = float((crop < 235).any(2).mean())
                    if best is None or bad < best[0] - .02:
                        best = (bad, a, b)
            if best and best[0] < .01:
                break
        if best is None:
            continue
        if best[0] < 1e5:
            sc.arrow(best[1], best[2])
    if st.get("mark"):
        for r in ROWS:
            if r["joint"] == st["mark"]:
                x, y = sc.px(r["p"])
                sc.dr.ellipse([x - 20, y - 20, x + 20, y + 20], outline=ORANGE, width=6)
    return sc


def thumb(key, items, view=(1, 1.25, .62)):
    f = OUT / "parts" / (re.sub(r"[^A-Za-z0-9]+", "_", key) + ".png")
    if not f.exists():
        sc = Scene(view, (330, 230))
        for n, i, mv, col in items:
            sc.add(n, i, mv, col, edge=1.5, home=False)
        sc.render(1.12)
        a = np.asarray(sc.im).astype(float) * np.array((0xEA, 0xF2, 0xFA)) / 255      # on the parts box's own blue
        Image.fromarray(a.astype("uint8")).save(f)
    return f.name


def item_name(it):
    m = re.match(r"(ISO \d+(?:-1)?|DIN \d+) (.*)", it)
    if not m:
        return it
    std, size = m.groups()
    if std in HEADS:
        return f"{HEADS[std]} {size}"
    return {"ISO 8734": "dowel " + size.replace(" m6", ""), "DIN 471": "circlip for 25 mm", "ISO 4032": "nut " + size,
            "ISO 6799": "clip " + size.replace("e-clip ", "") + " mm"}.get(std, it)


def parts_box(st):
    """What to lay out for ONE unit of the step: [(picture, count, label)]; the counts come from the CAD."""
    s, c = combos(st)[0]
    res, tools = [], []
    cnt, first = collections.Counter(), {}
    for e in st["new"]:
        if e["k"] == "part":
            n = e["name"].format(s=s, c=c)
            only = e["piece"] is not None
            lab, col = look(n, e["piece"])
            if not lab:
                continue
            if st.get("fromunits"):
                u = "D1" if n.startswith(("nose", "tof")) else "D2" if n.startswith("grid") else None
                if u:
                    k = "D1" if u == "D1" else n if "bracket" in n else None
                    if k and k not in first:
                        res.append((thumb("unit_" + k, [(q[0], q[1], (0, 0, 0), q[3]) for q in pieces(BYID[u], None, None)
                                                         if u == "D1" or ("front" in n or "_F" in n) == ("front" in q[0] or "_F" in q[0])]), 1, UNIT_LABEL[u][0].split(":")[0] + ": " + ("lasers" if u == "D1" else "front" if "front" in n else "rear")))
                        first[k] = 1
                    continue
            many = len(SH[n].Solids) if not only and re.match(r"standoffs|.*_tsp|hatch_posts|pin_tray", n) else 1
            cnt[lab] += many
            pcs = [e["piece"]] if only else ([0] if many > 1 else range(len(SH[n].Solids)))
            extra = {"motor": "motor_shaft", "actuator": "actuator_rod", "damper": "damper_rod"}.get(re.sub(r"(_[FMR])?_(L|Rt)$", "", n))
            it = [(n, i, (0, 0, 0), col) for i in pcs]
            if extra:
                it += [(n.replace(n.split("_")[0], extra, 1), 0, (0, 0, 0), "#b9bec3")]
            if n == "estop" and e["piece"] == 0:
                it += [(n, 1, (0, 0, 0), "#e9c46a")]
            first.setdefault(lab, ("part_" + re.sub(r"_(L|Rt)$", "", n) + ("" if e["piece"] is None else str(e["piece"])), it))
        elif e["k"] == "unit":
            lab = UNIT_LABEL[e["letter"]][0]
            if lab:
                ps = unit(e["letter"], s, c)
                extra = {"F": ["J:R", "9"], "G": ["12"], "H": ["J:F", "J:M"], "L3": ["L2"]}.get(e["letter"], [])
                for x in extra:
                    ps = ps + unit(x, s, c)
                res.append((thumb("unit_" + e["letter"], [(p[0], p[1], (0, 0, 0), p[3]) for p in ps]), 1, lab))
        elif e["k"] == "text":
            res.append((None, e["n"], e["text"]))
        else:
            for r in pick(e, s, c):
                k = (r["item"], r["nut"] if e["only"] != "head" else None, r["washers"], e["only"] if e["only"] in ("head", "nut") else "")
                cnt[k] += 1
                sp = [(l_, i, w) for l_, i, w in r["solids"] if e["only"] not in ("head", "nut") or w == e["only"]]
                first.setdefault(k, (f"screw_{r['item']}_{r['nut']}_{r['washers']}_{e['only'] or ''}", [(l_, i, tuple(r["a"] * (7 if w == "nut" else 0)), YEL) for l_, i, w in sp]))
                t = next((v for q, v in KEYS.items() if re.match(re.escape(q) + r"\b", r["item"])), None) if r["joint"] != "J21" else None
                if t and e["only"] != "nut":
                    tools.append(t)
                if r["nut"] and e["only"] != "head":
                    tools.append("5.5 mm spanner" if "M3" in r["nut"] else "7 mm spanner")
    out = []
    for k, n in cnt.items():
        key, it = first[k]
        if isinstance(k, tuple):
            if k[3] == "nut":
                lab = "lock nut M4 + washer"
            else:
                lab = item_name(k[0]) if st["id"] != "24" else "thumb screw M4 x 10"
                bits = ([f"{k[2]} washer" + ("s" if k[2] > 1 else "")] if k[2] else []) + ([("lock nut" if "10511" in k[1] else "nut")] if k[1] else [])
                if k[0].startswith("ISO 4032"):
                    bits = ["1 washer"]
                lab += (" + " + " + ".join(bits)) if bits else ""
            v = (1, 1.25, .62)
        else:
            lab, v = k, (1, 1.25, .62)
        out.append((thumb(key, it, v), n, lab))
    return res[:0] + out + res, list(dict.fromkeys(tools))


def placed_before():
    """For each build step: what already stands on the robot."""
    robot = [(p[0], p[1]) for p in unit("A", None, None)]
    res = {}
    for st in M.STEPS:
        if st["id"][0].isalpha():
            continue
        res[st["id"]] = list(robot)
        if st["base"] == "robot":
            robot += [(p[0], p[1]) for p in all_pieces(st)]
    res["done"] = robot
    return res


def draw(k=0, m=1, ids=None):
    (OUT / "parts").mkdir(parents=True, exist_ok=True)
    before = placed_before()
    for j, st in enumerate(M.STEPS):
        if (ids and st["id"] not in ids) or (not ids and j % m != k):
            continue
        sc = step_scene(st, before.get(st["id"], []))
        if st.get("view2"):
            both = Image.new("RGB", (1700, 1460), "white")
            for y, v in ((0, st["view"]), (740, st["view2"])):
                both.paste(step_scene(dict(st, view=v), before.get(st["id"], []), (1700, 720)).im, (0, y))
            sc.im = both
        ink = np.where((np.asarray(sc.im) < 250).any(2).any(1))[0]      # cut the empty bands above and below
        im = sc.im.crop((0, max(0, ink[0] - 25), 1700, min(1460, ink[-1] + 25)))
        im.quantize(256, method=Image.Quantize.MAXCOVERAGE, dither=Image.Dither.NONE).save(OUT / f"step_{st['id']}.png", optimize=True)
        print("step", st["id"], flush=True)


def whole(robot, name, view, size, hide=()):
    sc = Scene(view, size)
    for n, i in dict.fromkeys(robot):
        if hide and n.startswith(tuple(hide)):
            continue
        col = YEL if n.startswith("fast_") else look(n, i)[1]
        sc.add(n, i, (0, 0, 0), col, edge=1.8)
    sc.render(1.04).im.save(OUT / name)


def screw_chart():
    """Every screw size, side on, all at one scale: 20 pixels a millimetre."""
    PX, res = 20, []
    sizes = {}
    for r in [q for q in ROWS if q["joint"] != "J21"]:          # the hatch gets thumb screws
        sizes.setdefault(r["item"], []).append(r)
    from fasteners import BUTTON, CSK, SHCS
    for it, rs in sorted(sizes.items(), key=lambda kv: (kv[0].split(" M")[-1][:1], kv[0].split(" ")[1], [int(q) for q in re.findall(r"x (\d+)", kv[0])])):
        m = re.match(r"(ISO 4762|ISO 7380-1|ISO 10642|ISO 8734) (?:M)?(\d) x (\d+)", it)
        if not m:
            continue
        std, d, L = m.group(1), int(m.group(2)), int(m.group(3))
        hd, hk = {"ISO 4762": SHCS, "ISO 7380-1": BUTTON, "ISO 10642": CSK, "ISO 8734": {3: (3, 0)}}[std][d]
        under = L - hk if std == "ISO 10642" else L
        W, H = int((hk + under + 1) * PX), int(10 * PX)
        im = Image.new("RGB", (W, H), "white")
        dr, y = ImageDraw.Draw(im), H / 2
        x0, xh = PX * .5, PX * .5 + hk * PX
        if std == "ISO 10642":
            dr.polygon([(x0, y - hd * PX / 2), (xh, y - d * PX / 2), (xh, y + d * PX / 2), (x0, y + hd * PX / 2)], fill=YEL, outline="#111", width=4)
        elif std == "ISO 7380-1":
            dr.chord([x0, y - hd * PX / 2, x0 + 2 * hk * PX, y + hd * PX / 2], 90, 270, fill=YEL, outline="#111", width=4)
        elif hk:
            dr.rectangle([x0, y - hd * PX / 2, xh, y + hd * PX / 2], fill=YEL, outline="#111", width=4)
        dr.rectangle([xh, y - d * PX / 2, xh + under * PX, y + d * PX / 2], fill=YEL, outline="#111", width=4)
        if std != "ISO 8734":
            for q in np.arange(xh + 14, xh + under * PX - 8, 10):
                dr.line([q, y - d * PX / 2 + 5, q + 5, y + d * PX / 2 - 5], fill="#9a6a00", width=2)
        f = f"chart_{std}_{d}_{L}.png".replace(" ", "")
        im.save(OUT / f)
        res.append(dict(file=f, mm=W / PX, label=item_name(it), item=it, qty=len(rs)))
    return res


def groups():
    """One picture for each workshop unit, for the overview pages."""
    for u, sel in {"A": ["A"], "B": ["B"], "C": ["C"], "D": ["D1", "D2"], "E": ["E"], "F": ["F", "J:R"], "G": ["G"], "H": ["H", "J:F", "J:M"], "J": ["J:F"], "K": ["K"], "L": ["L2", "L3"]}.items():
        sc = Scene((1, 1.25, .62), (560, 380))
        s, c = ("L" if u in "FGHJKL" else None), ("F" if u in "KL" else None)
        for x in sel:
            for n, i, _m, col, _l, _k, _r in unit(x, s, c):
                sc.add(n, i, (0, 0, 0), col, edge=1.4, home=False)
        sc.render(1.08).im.save(OUT / f"unit_{u}.png")


def book():
    """steps.json: everything the Word file needs, with counts from the CAD."""
    (OUT / "parts").mkdir(parents=True, exist_ok=True)
    before = placed_before()
    whole(before["done"], "cover.png", (1, 1.15, .7), (1900, 1300))
    whole(before["done"], "done_rear.png", (-1, 1.1, .75), (1500, 1000))
    whole(before["done"], "side.png", (0.001, 1, .02), (1700, 800))
    groups()
    res = []
    for st in M.STEPS:
        box, tools = parts_box(st)
        n = len(combos(st))
        res.append(dict(id=st["id"], title=st["title"], make=n, sides="ss" in st, corners="".join(st.get("cs", "")), box=box, tools=tools + [t for t in st.get("tools", []) if t not in tools],
                        **{k: st.get(k) for k in ("note", "warn", "stop", "glue", "torque", "start")}))
    totals = collections.Counter()
    for r in ROWS:
        totals[r["item"]] += 1
        if r["nut"]:
            totals[r["nut"]] += 1
    json.dump(dict(steps=res, units=M.UNITS, chart=screw_chart(), totals=totals), open(OUT / "steps.json", "w", encoding="utf-8"), indent=1)
    print("steps", len(res))


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "check"
    if what == "check":
        sys.exit(0 if check() else 1)
    if what == "book":
        book()
    elif what == "draw":
        arg = sys.argv[2] if len(sys.argv) > 2 else "0/1"
        if re.fullmatch(r"\d+/\d+", arg):
            draw(*[int(q) for q in arg.split("/")])
        else:
            draw(ids=arg.split(","))
