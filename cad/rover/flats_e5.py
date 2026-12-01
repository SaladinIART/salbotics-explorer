"""Explorer 6 real bends and laser files (CP-E5b), for build_rover2.py.

1. bend(): rounds a square-bent part's bend edges (inner radius r, outer r + t), so the 3D parts carry their real
   bends; reliefs are cut by the part builders.
2. The laser files are written from the 3D parts themselves: each flat plate's big face, and each bent part's flanges
   (mapped through its bend allowance), give the outline and every hole as the 3D CAD has it (CP-E3 clearance, dowel
   and slot holes, CP-E4 oblong holes, CP-E5a seats). One hole schedule, so the DXF cannot drift from the CAD.
   - Reamed holes are cut as pilots (REAM: finished -> laser size); holes drilled on assembly are left out.
   - Instances that are the same blank (also turned over) share one file; parts whose dowels differ left and right
     get two files.
"""
from __future__ import annotations

import math

import FreeCAD as App
import Part

V = App.Vector

# finished size -> laser pilot (Design, CP-E3 / E5a: reamed after cutting)
REAM = {16.0: 15.5, 8.0: 7.5, 7.98: 7.5, 6.0: 5.5, 3.0: 2.8, 12.0: 11.5, 42.0: 41.0, 25.0: 24.0, 32.0: 31.0, 22.0: 21.5, 10.0: 9.5}   # CP-P1b: the pivot seats and the clamp bore are bored after


def _line_edges(shape, axis, at, keep=None):
    """Straight edges parallel to axis ('x', 'y', 'z') through the point `at` (the other two coordinates)."""
    i = "xyz".index(axis)
    out = []
    for e in shape.Edges:
        if "Line" not in e.Curve.TypeId:
            continue
        a, b = e.Vertexes[0].Point, e.Vertexes[-1].Point
        d = [abs(b[k] - a[k]) for k in range(3)]
        if d[i] < 1e-6 or any(d[k] > 1e-6 for k in range(3) if k != i):
            continue
        if all(abs(a[k] - at[k]) < 1e-4 for k in range(3) if k != i):
            mid = (a + b) * 0.5
            if keep is None or keep(mid):
                out.append(e)
    return out


def bend(shape, bends, t):
    """bends: (axis, outer point, inner point, r, keep) -> the square bend corners rounded: outer r + t, inner r."""
    for axis, outer, inner, r, keep in bends:
        try:
            eo = _line_edges(shape, axis, outer, keep)
            if eo:
                shape = shape.makeFillet(r + t, eo)
            ei = _line_edges(shape, axis, inner, keep)
            if ei:
                shape = shape.makeFillet(r, ei)
        except Exception as exc:                              # a failed fillet keeps the square corner (reported)
            print("bend fillet failed:", axis, outer, exc)
            return shape, False
    return shape, True


# ---------------------------------------------------------------- face features -> 2D
def _feat(wire, uv):
    """A wire mapped to 2D: ('c', centre, d) for a full circle, else ('p', points)."""
    es = wire.Edges
    if len(es) == 1 and "Circle" in es[0].Curve.TypeId and es[0].isClosed():
        c = uv(es[0].Curve.Center)
        return ("c", c, round(2 * es[0].Curve.Radius, 3))
    pts = [uv(p) for p in wire.discretize(Deflection=0.02)]
    return ("p", pts)


def face_features(shape, normal, plane_pt, uv, outer=False):
    """Inner wires (holes) of the faces of `shape` lying on the plane (point, normal), mapped by uv; with outer=True
    also the outer wire of the largest such face."""
    n = V(*normal)
    p0 = V(*plane_pt)
    inner, best = [], None
    for f in shape.Faces:
        if "Plane" not in f.Surface.TypeId:
            continue
        try:
            fn = f.normalAt(0, 0)
        except Exception:
            continue
        if abs(abs(fn.dot(n)) - 1) > 1e-6 or abs((f.CenterOfMass - p0).dot(n)) > 1e-3:
            continue
        ow = f.OuterWire
        for w in f.Wires:
            if not w.isSame(ow):
                inner.append(_feat(w, uv))
        if best is None or f.Area > best.Area:
            best = f
    out_f = _feat(best.OuterWire, uv) if (outer and best is not None) else None
    return inner, out_f


def pilot(feats, skip_d=None, ream=True):
    """Reamed holes cut as pilots; holes drilled on assembly (skip_d) left out. Returns (features, reamed list)."""
    out, reamed = [], []
    for f in feats:
        if f[0] == "c":
            d = f[2]
            if skip_d is not None and abs(d - skip_d) < 0.01:
                continue
            for fin, pl in (REAM.items() if ream else ()):
                if abs(d - fin) < 0.011:
                    reamed.append(fin)
                    f = ("c", f[1], pl)
                    break
        out.append(f)
    return out, reamed


def area(f):
    if f[0] == "c":
        return math.pi * f[2] ** 2 / 4
    p = f[1]
    return abs(sum(p[i][0] * p[i - 1][1] - p[i - 1][0] * p[i][1] for i in range(len(p)))) / 2


def bbox(f):
    if f[0] == "c":
        (u, v), r = f[1], f[2] / 2
        return u - r, v - r, u + r, v + r
    us, vs = [q[0] for q in f[1]], [q[1] for q in f[1]]
    return min(us), min(vs), max(us), max(vs)


def write(d, feats):
    for f in feats:
        if f[0] == "c":
            d.circle(f[1], f[2] / 2)
        else:
            p = f[1]
            for a, b in zip(p, p[1:] + p[:1]):
                if math.dist(a, b) > 1e-6:
                    d.line(a, b)


def signature(outline, feats):
    """Same blank (also turned over or turned round) -> same signature."""
    def key(fs, su, sv):
        out = []
        for f in fs:
            u0, v0, u1, v1 = bbox(f)
            cu, cv = su * (u0 + u1) / 2, sv * (v0 + v1) / 2
            out.append((f[0], round(cu, 1), round(cv, 1), round(u1 - u0, 1), round(v1 - v0, 1)))
        return tuple(sorted(out))
    u0, v0, u1, v1 = bbox(outline)
    cu, cv = (u0 + u1) / 2, (v0 + v1) / 2

    def shift(f):
        if f[0] == "c":
            return ("c", (f[1][0] - cu, f[1][1] - cv), f[2])
        return ("p", [(q[0] - cu, q[1] - cv) for q in f[1]])
    fs = [shift(f) for f in feats]
    return min(key(fs, su, sv) for su in (1, -1) for sv in (1, -1)), (round(u1 - u0, 1), round(v1 - v0, 1))


def to_edge(outline_pts, feats):
    """Smallest distance from any feature to the outline (2D)."""
    poly = Part.makePolygon([V(u, v, 0) for u, v in outline_pts] + [V(*outline_pts[0], 0)])
    m = 1e9
    for f in feats:
        if f[0] == "c":
            m = min(m, poly.distToShape(Part.Vertex(V(f[1][0], f[1][1], 0)))[0] - f[2] / 2)
        else:
            w = Part.makePolygon([V(u, v, 0) for u, v in f[1]] + [V(*f[1][0], 0)])
            m = min(m, poly.distToShape(w)[0])
    return round(m, 2)


def _wire2d(f):
    if f[0] == "c":
        return Part.makeCircle(f[2] / 2, V(f[1][0], f[1][1], 0))
    return Part.makePolygon([V(u, v, 0) for u, v in f[1]] + [V(*f[1][0], 0)])


def min_web(outline_pts, feats, pockets):
    """CP-M5: the narrowest web from any pocket to the outline or to any other feature (2D)."""
    poly = Part.makePolygon([V(u, v, 0) for u, v in outline_pts] + [V(*outline_pts[0], 0)])
    m = 1e9
    for p in pockets:
        wp = _wire2d(p)
        m = min(m, poly.distToShape(wp)[0])
        for f in feats:
            if f is not p:
                m = min(m, wp.distToShape(_wire2d(f))[0])
    return round(m, 2)


def add_strips(outline_pts, flanges):
    """CP-M3b: a flat outline with each flange's unfolded strip added (2D union); -> (outline, bend strips as
    ('poly', 4 points))."""
    def face(pts):
        if sum(pts[i][0] * pts[i - 1][1] - pts[i - 1][0] * pts[i][1] for i in range(len(pts))) > 0:
            pts = list(reversed(pts))                         # one winding for all, so coplanar faces merge
        return Part.Face(Part.makePolygon([V(u, v, 0) for u, v in pts] + [V(*pts[0], 0)]))
    f = face(outline_pts)
    for fl in flanges:
        f = f.fuse(face(fl["flat"]))
    f = f.removeSplitter()
    big = max(f.Faces, key=lambda x: x.Area)
    pts = [(q.x, q.y) for q in big.OuterWire.discretize(Deflection=0.02)]
    return pts, [("poly", fl["bend"]) for fl in flanges]


def to_bend(feats, strips):
    """Smallest distance from a feature to a bend strip: strips = [(axis 'u'|'v', a, b[, extents])] or
    ('poly', points) for a slanted strip."""
    m = 1e9
    for st in strips:
        if st[0] == "poly":
            poly = Part.makePolygon([V(u, v, 0) for u, v in st[1]] + [V(*st[1][0], 0)])
            for f in feats:
                if f[0] == "c":
                    m = min(m, poly.distToShape(Part.Vertex(V(f[1][0], f[1][1], 0)))[0] - f[2] / 2)
                else:
                    m = min(m, poly.distToShape(Part.makePolygon([V(u, v, 0) for u, v in f[1]] + [V(*f[1][0], 0)]))[0])
    for f in feats:
        u0, v0, u1, v1 = bbox(f)
        for ax, a, b in [s_[:3] for s_ in strips if s_[0] != "poly"]:
            lo, hi = (u0, u1) if ax == "u" else (v0, v1)
            if hi < a:
                m = min(m, a - hi)
            elif lo > b:
                m = min(m, lo - b)
            else:
                m = min(m, 0.0)
    return round(m, 2)


def shoelace(pts):
    return abs(sum(pts[i][0] * pts[i - 1][1] - pts[i - 1][0] * pts[i][1] for i in range(len(pts)))) / 2
