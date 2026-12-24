"""Explorer 6 2D topology study (CP-M4, D-033): where each plate can lose metal.

Run with FreeCAD's python (FreeCAD, numpy, scipy, matplotlib; gmsh.exe next to it):

    "C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/topo2d.py              # every part
    ... topo2d.py --parts head_rear,knuckle                                      # some parts

Reads out/rover2.FCStd, sim/out/rover2_loads.json (the CP-M1 3 g cases) and out/rover2_fea.json (the CP-M3 margins);
writes out/rover2_topo.json, a density picture per part in out/topo/ and the element densities in
out/topo/<part>_density.npz (for the CP-M5 / CP-M6 pocket layout). Scratch meshes go to <temp>/rover2_topo.

Method (Calculated, first order, linear elastic):
- Each plate is studied in its own plane: its mid-surface (taken from the CAD solid: one side's faces offset by half
  the thickness, bends included) meshed by gmsh in triangles, each a flat shell: CST membrane + DKT plate bending
  (Batoz, Bathe and Ho 1980) + a small drilling stiffness. The parts bolted to it in the CP-M3 FEA model (doublers,
  tubes, sandwich plates, the corner head on an arm pad) are meshed the same way and joined to it rigidly at their
  common bolt holes only (they bear on each other between the bolts as well: the model is softer there).
- Support and loads as the CP-M3 FEA (fea.PARTS, fea.cases_for): the support holes held, each joint's force and
  moment spread over its hole rims as a rigid joint (fea.distribute). Own weight is left out (a few newtons at 3 g).
- SIMP density method (p = 3) with a density filter and optimality-criteria updates: least total compliance, every
  case counted (each case's compliance divided by its full-plate value), the volume fraction set per part from its
  CP-M3 margin. Material is kept (density 1) in rings round the holes, bands along the edges and the bends.
- The density map says where to cut; the pockets themselves (minimum webs, corner radii, the hole rules) are drawn
  in CP-M5 / CP-M6 and every part re-checked by the 3D FEA there. Bending stiffness scales with the density cubed as
  well (SIMP on the modulus): a low-density area is a hole, not a thinner plate.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / "out"
PICS = OUT / "topo"
RESULT = OUT / "rover2_topo.json"
FEA_RESULT = OUT / "rover2_fea.json"
WORK = Path(os.environ.get("ROVER2_TOPO_WORK", Path(tempfile.gettempdir()) / "rover2_topo"))

TOPO = {
    "penal": (3.0, "Design: SIMP penalty p = 3 (the usual choice; it drives the map to solid or void)"),
    "e_min": (1e-3, "Design: void stiffness, a thousandth of the metal's"),
    "filter_t": (2.5, "Design: density filter radius 2.5 plate thicknesses (at least 2.5 elements): no feature "
                      "finer than a laser pocket's web"),
    "move": (0.15, "Design: largest density change per iteration"),
    "iters": (100, "Design: at most 100 iterations, or stop when no density moves more than 0.01"),
    "band_t": (1.5, "Design: metal kept 1.5 t (at least 4 mm) round every hole and along every edge (the hole and "
                    "edge rules of the laser files, plus the washer under a bolt)"),
    "bend_t": (2.0, "Design: metal kept on a bend and 2 t + r beside it (the laser files' hole-to-bend rule)"),
    "vf_rule": ("vf = clamp(1.15 x worst CP-M3 share, 0.40, 0.95)",
                "Design: the kept share follows the part's CP-M3 margin. Worst share = the largest of stress / "
                "allowable and deflection / limit (for the arms: 3 g deflection at a gap / (sweep gap - 3 mm)); "
                "taking metal out raises both roughly as 1 / kept share; 1.15 for the map not being the final "
                "pocket shape; at least 40 % kept, at most 95 %"),
    "cut_below": (0.5, "Design: an element with filtered density below 0.5 is where to cut"),
    "mesh_mm": ({"default": 2.5, "body": 6.0, "knuckle": 3.0}, "Assumption: triangle size (mm); at 2.5 mm the "
                "membrane triangle reads a 20 mm deep strip about 4 % stiff in plane (tests/test_topo2d.py)"),
}
# the plates each study may thin out (the rest of the CP-M3 model: tubes, a corner head on an arm pad, the rocker
# blocks in the body, stays solid)
DESIGN = {
    "knuckle": ["knuckle_R_L"], "head_rear": ["head_R_L", "head_doubler_R_L", "head_pad_R_L"],
    "head_bogie": ["head_F_L", "head_doubler_F_L", "head_pad_F_L"], "servo_plate": ["servo_plate_R_L"],
    "rocker": ["rocker_L", "rocker_doubler_L", "rocker_root_L", "rocker_sw_a_L", "rocker_sw_b_L"],
    "front_arm": ["front_arm_L", "front_doubler_L", "front_sw_a_L", "front_sw_b_L", "front_dbl_b_L"],
    "bogie": ["bogie_L", "bogie_ring_in_L", "bogie_ring_out_L", "bogie_sw_ma_L", "bogie_sw_mb_L", "bogie_sw_fa_L", "bogie_sw_fb_L"],
    "rocker_block": ["rocker_block_L"], "diff_bar": ["diff_bar"],
    "body": ["tray", "deck", "wall_doubler_L", "wall_doubler_Rt"],
}
# left out of the 2D model (the 3D FEA bonds it): the differential bracket is a 5 mm pad with no holes in the CAD;
# the link load then goes straight into the deck under it (fea joint 'near', 14 mm)
LEAVE_OUT = {"body": ["diff_bracket"]}
# how many of each studied part the robot carries (Design: the corner parts are studied on the worst corner of
# their kind, CP-M3; the arms on the left side, the right is its mirror)
COUNT = {"knuckle": 6, "head_rear": 2, "head_bogie": 4, "servo_plate": 6, "rocker": 2, "front_arm": 2, "bogie": 2,
         "rocker_block": 2, "diff_bar": 1, "body": 1}


# --------------------------------------------------------------------------------------------- the shell element
def plane_d(E, nu, t, bending=False):
    c = E * (t ** 3 / 12.0 if bending else t) / (1.0 - nu * nu)
    return c * np.array([[1.0, nu, 0.0], [nu, 1.0, 0.0], [0.0, 0.0, (1.0 - nu) / 2.0]])


def cst_k(xy, Dm):
    """Membrane stiffness (6 x 6, dofs u1 v1 u2 v2 u3 v3) of a constant-strain triangle; xy (3, 2) local."""
    (x1, y1), (x2, y2), (x3, y3) = xy
    a2 = (x2 - x1) * (y3 - y1) - (x3 - x1) * (y2 - y1)
    b = np.array([y2 - y3, y3 - y1, y1 - y2])
    c = np.array([x3 - x2, x1 - x3, x2 - x1])
    B = np.zeros((3, 6))
    B[0, 0::2] = b
    B[1, 1::2] = c
    B[2, 0::2] = c
    B[2, 1::2] = b
    B /= a2
    return 0.5 * a2 * B.T @ Dm @ B


_GP = [(1 / 6, 1 / 6), (2 / 3, 1 / 6), (1 / 6, 2 / 3)]


def _dkt_b(xy, xi, eta):
    """DKT curvature matrix (3 x 9) at (xi, eta); dofs per node w, theta_x (= dw/dy), theta_y (= -dw/dx)."""
    x, y = xy[:, 0], xy[:, 1]
    sides = {4: (1, 2), 5: (2, 0), 6: (0, 1)}
    a, b, c, d, e = {}, {}, {}, {}, {}
    for k, (i, j) in sides.items():
        xij, yij = x[i] - x[j], y[i] - y[j]
        l2 = xij * xij + yij * yij
        a[k], b[k] = -xij / l2, 0.75 * xij * yij / l2
        c[k], d[k], e[k] = (0.25 * xij * xij - 0.5 * yij * yij) / l2, -yij / l2, (0.25 * yij * yij - 0.5 * xij * xij) / l2
    L = 1.0 - xi - eta
    # quadratic shape functions N1..N6 and their derivatives (xi, eta)
    dN = {1: (-(4 * L - 1), -(4 * L - 1)), 2: (4 * xi - 1, 0.0), 3: (0.0, 4 * eta - 1),
          4: (4 * eta, 4 * xi), 5: (-4 * eta, 4 * (L - eta)), 6: (4 * (L - xi), -4 * xi)}

    def H(n):
        N = {k: v[n] for k, v in dN.items()}
        hx = [1.5 * (a[6] * N[6] - a[5] * N[5]), b[5] * N[5] + b[6] * N[6], N[1] - c[5] * N[5] - c[6] * N[6],
              1.5 * (a[4] * N[4] - a[6] * N[6]), b[6] * N[6] + b[4] * N[4], N[2] - c[6] * N[6] - c[4] * N[4],
              1.5 * (a[5] * N[5] - a[4] * N[4]), b[4] * N[4] + b[5] * N[5], N[3] - c[4] * N[4] - c[5] * N[5]]
        hy = [1.5 * (d[6] * N[6] - d[5] * N[5]), -N[1] + e[5] * N[5] + e[6] * N[6], -b[5] * N[5] - b[6] * N[6],
              1.5 * (d[4] * N[4] - d[6] * N[6]), -N[2] + e[6] * N[6] + e[4] * N[4], -b[6] * N[6] - b[4] * N[4],
              1.5 * (d[5] * N[5] - d[4] * N[4]), -N[3] + e[4] * N[4] + e[5] * N[5], -b[4] * N[4] - b[5] * N[5]]
        return np.array(hx), np.array(hy)

    hx_xi, hy_xi = H(0)
    hx_eta, hy_eta = H(1)
    J = np.array([[x[1] - x[0], y[1] - y[0]], [x[2] - x[0], y[2] - y[0]]])
    Ji = np.linalg.inv(J)            # [d/dx, d/dy] = Ji @ [d/dxi, d/deta]
    hx_x = Ji[0, 0] * hx_xi + Ji[0, 1] * hx_eta
    hx_y = Ji[1, 0] * hx_xi + Ji[1, 1] * hx_eta
    hy_x = Ji[0, 0] * hy_xi + Ji[0, 1] * hy_eta
    hy_y = Ji[1, 0] * hy_xi + Ji[1, 1] * hy_eta
    return np.vstack([hx_x, hy_y, hx_y + hy_x])


def dkt_k(xy, Db):
    """Plate bending stiffness (9 x 9) of the discrete Kirchhoff triangle."""
    a2 = (xy[1, 0] - xy[0, 0]) * (xy[2, 1] - xy[0, 1]) - (xy[2, 0] - xy[0, 0]) * (xy[1, 1] - xy[0, 1])
    K = np.zeros((9, 9))
    for xi, eta in _GP:
        B = _dkt_b(xy, xi, eta)
        K += (1.0 / 6.0) * a2 * B.T @ Db @ B
    return K


def tri_frame(X3):
    """Local axes (rows e1, e2, e3) of a triangle in 3D and its local corner coordinates (3, 2)."""
    e1 = X3[1] - X3[0]
    e1 /= np.linalg.norm(e1)
    n = np.cross(X3[1] - X3[0], X3[2] - X3[0])
    area = 0.5 * np.linalg.norm(n)
    e3 = n / (2 * area)
    e2 = np.cross(e3, e1)
    R = np.vstack([e1, e2, e3])
    xy = (X3 - X3[0]) @ R[:2].T
    return R, xy, area


def shell_k(X3, E, nu, t, drill=1e-3):
    """Flat shell triangle (18 x 18, global axes; dofs per node u v w rx ry rz) and its area."""
    R, xy, area = tri_frame(np.asarray(X3, float))
    Km = cst_k(xy, plane_d(E, nu, t))
    Kb = dkt_k(xy, plane_d(E, nu, t, bending=True))
    K = np.zeros((18, 18))
    im = [0, 1, 6, 7, 12, 13]                      # u v per node
    ib = [2, 3, 4, 8, 9, 10, 14, 15, 16]           # w rx ry per node
    K[np.ix_(im, im)] += Km
    K[np.ix_(ib, ib)] += Kb
    kd = drill * max(np.diag(Kb)[[1, 2, 4, 5, 7, 8]].max(), 1e-12)
    for k in (5, 11, 17):                          # drilling rotation: a small spring (no stiffness of its own)
        K[k, k] += kd
    T = np.zeros((18, 18))
    for k in range(6):
        T[3 * k:3 * k + 3, 3 * k:3 * k + 3] = R
    return T.T @ K @ T, area


def tie_rows(r):
    """Rigid link of a node to a master (u_node = u_m + theta_m x r): 3 x 9 on [u_node, u_m, theta_m]."""
    rx = np.array([[0.0, -r[2], r[1]], [r[2], 0.0, -r[0]], [-r[1], r[0], 0.0]])
    return np.hstack([np.eye(3), -np.eye(3), rx])


def oc_update(x, dc, dv, vol_target, vol_fn, move, lo=1e-3):
    """Optimality-criteria step (dc < 0): bisection on the volume multiplier."""
    l1, l2 = 1e-12, 1e12
    xn = x
    while (l2 - l1) / (l1 + l2) > 1e-6:
        lm = 0.5 * (l1 + l2)
        be = np.sqrt(np.maximum(-dc, 0.0) / (dv * lm))
        xn = np.clip(x * be, np.maximum(lo, x - move), np.minimum(1.0, x + move))
        if vol_fn(xn) > vol_target:
            l1 = lm
        else:
            l2 = lm
    return xn


def part_vf(fea_res, name):
    """CP-M3 margin -> kept volume share (TOPO['vf_rule'])."""
    fp = fea_res["parts"][name]
    shares = [fp.get("stress_ratio_max") or fp["vm_away_mpa"] / (fp.get("allowable_mpa") or 96.5)]
    rows = [r for r in fea_res.get("arm_clearance", {}).get("rows", []) if name in r["arms"]]
    if "clearance" in str(fp.get("deflection_rule")) and rows:
        rule = fea_res["arm_clearance"]["rule_mm"]
        shares.append(max((r["sweep_min_mm"] - r["left_mm"]) / max(r["sweep_min_mm"] - rule, 1e-6) for r in rows))
    else:
        shares.append(fp["u_max_mm"] / 1.0)
    w = max(shares)
    return round(min(0.95, max(0.40, 1.15 * w)), 3), round(w, 3)


def boundary_loops(tri):
    """Boundary edges of a triangle mesh grouped into loops -> list of node index arrays."""
    E = np.vstack([tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]])
    key = np.sort(E, axis=1)
    _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    B = key[cnt[inv.ravel()] == 1]
    adj = {}
    for a, b in B:
        adj.setdefault(int(a), []).append(int(b))
        adj.setdefault(int(b), []).append(int(a))
    seen, loops = set(), []
    for s in adj:
        if s in seen:
            continue
        comp, todo = [], [s]
        seen.add(s)
        while todo:
            v = todo.pop()
            comp.append(v)
            for w in adj[v]:
                if w not in seen:
                    seen.add(w)
                    todo.append(w)
        loops.append(np.array(comp))
    return loops


def loop_info(X, nodes):
    """Centre, normal, mean radius and roundness of a boundary loop."""
    P = X[nodes]
    c = P.mean(axis=0)
    _u, _s, vt = np.linalg.svd(P - c)
    n = vt[2]
    r = np.linalg.norm((P - c) - np.outer((P - c) @ n, n), axis=1)
    return c, n, float(r.mean()), float(r.std() / max(r.mean(), 1e-9))


# --------------------------------------------------------------------------------------------- FreeCAD side
def _nrm(f, p):
    u, v = f.Surface.parameter(p)
    return f.normalAt(u, v)


def sheet_t(sh):
    """Plate thickness: the largest planar face to its nearest opposite parallel face (None: not a sheet)."""
    pl = [f for f in sh.Faces if "Plane" in f.Surface.TypeId]
    if not pl:
        return None
    f0 = max(pl, key=lambda f: f.Area)
    if f0.Area < 0.3 * sum(f.Area for f in sh.Faces) / 2:
        return None
    n0, c0 = f0.normalAt(0, 0), f0.CenterOfMass
    ds = [abs((f.CenterOfMass - c0).dot(n0)) for f in pl if f.normalAt(0, 0).dot(n0) < -0.999]
    ds = [d for d in ds if d > 0.1]
    return round(min(ds), 3) if ds else None


def side_faces(sh, t):
    """One side of a sheet: flood from the largest face over tangent edges (and long straight sharp corners, as
    on a tube), never onto a thin face (an edge, hole wall or end of the sheet)."""
    faces = list(sh.Faces)
    strip = [f.Area / (f.Length / 2) < 1.2 * t for f in faces]
    edges = {}
    for i, f in enumerate(faces):
        for e in f.Edges:
            edges.setdefault(e.hashCode(), (e, []))[1].append(i)
    start = max(range(len(faces)), key=lambda i: faces[i].Area)
    seen, todo = {start}, [start]
    while todo:
        i = todo.pop()
        for e in faces[i].Edges:
            ed, js = edges[e.hashCode()]
            for j in js:
                if j in seen or strip[j]:
                    continue
                p = ed.valueAt(ed.FirstParameter + 0.5 * (ed.LastParameter - ed.FirstParameter))
                dot = _nrm(faces[i], p).dot(_nrm(faces[j], p))
                if dot > 0.95 or (abs(dot) < 0.2 and "Line" in ed.Curve.TypeId and ed.Length > 5 * t):
                    seen.add(j)
                    todo.append(j)
    return [faces[i] for i in sorted(seen)]


def mid_surface(sh, t):
    import Part
    fs = side_faces(sh, t)
    mid = Part.Shell(fs).makeOffsetShape(-t / 2, 1e-4, join=2)
    if abs(mid.Area * t / sh.Volume - 1) > 0.03:
        raise RuntimeError(f"mid-surface area {mid.Area:.0f} x t {t} != volume {sh.Volume:.0f}")
    return mid


def read_tri(path):
    """gmsh 2.2 -> node coords (n, 3), triangles (m, 3) as indices, each triangle's surface entity tag."""
    lines = Path(path).read_text().splitlines()
    i = lines.index("$Nodes")
    n = int(lines[i + 1])
    nd = np.array([l.split() for l in lines[i + 2:i + 2 + n]], float)
    pos = {int(k): j for j, k in enumerate(nd[:, 0])}
    j = lines.index("$Elements")
    m = int(lines[j + 1])
    tri, ent = [], []
    for l in lines[j + 2:j + 2 + m]:
        p = l.split()
        if p[1] == "2":
            nt = int(p[2])
            tri.append([pos[int(v)] for v in p[3 + nt:6 + nt]])
            ent.append(int(p[4]))
    return nd[:, 1:4], np.array(tri, int), np.array(ent, int)


def build_model(name, doc, L):
    """Mesh the part's sheets; -> dict with nodes, triangles, per-triangle object / thickness / E / design flags,
    bolt ties, support nodes and the joints' rim nodes."""
    import Part
    import fea
    spec = fea.PARTS[name]
    WORK.mkdir(parents=True, exist_ok=True)
    mats = L["materials"]
    notes = []
    objs, shells, faces_meta = [], [], []
    h = TOPO["mesh_mm"][0].get(name, TOPO["mesh_mm"][0]["default"])
    design_names = set(DESIGN[name])
    for on in spec["objs"]:
        if on in LEAVE_OUT.get(name, []):
            notes.append(f"{on}: left out of the 2D model (no bolt holes to join it by; its load goes into the "
                         f"part under it)")
            continue
        o = doc.getObject(on) or (doc.getObjectsByLabel(on) or [None])[0]
        if o is None:
            notes.append(f"{on}: not in the CAD (left out)")
            continue
        sh = o.Shape.copy()
        if not sh.isValid():
            sh.fix(1e-4, 1e-4, 1e-3)
        t = sheet_t(sh)
        if t is None:
            notes.append(f"{on}: not a sheet (left out of the 2D model: a spacer or block stiffening a joint)")
            continue
        mid = mid_surface(sh, t)
        mat = "6061-T6" if ("tube" in on or on.startswith("rocker_block")) else spec["mat"]
        objs.append({"name": on, "t": t, "mat": mat, "design": on in design_names, "mass_g":
                     sh.Volume * mats[mat]["density_g_cm3"] / 1000.0})
        for f in mid.Faces:
            cyl = "Cylinder" in f.Surface.TypeId
            faces_meta.append((len(objs) - 1, (f.Surface.Radius - t / 2) if cyl else None, f))
        shells.append(mid)
    comp = Part.makeCompound([f for _k, _b, f in faces_meta])
    brep, msh = WORK / f"{name}.brep", WORK / f"{name}.msh"
    comp.exportBrep(str(brep))
    with open(WORK / f"{name}.gmsh.log", "w") as log:
        r = subprocess.run([str(fea.GMSH), str(brep), "-2", "-clmax", str(h), "-clmin", str(h / 3), "-format", "msh22",
                            "-setnumber", "Mesh.MeshSizeFromCurvature", "8", "-o", str(msh), "-v", "2"], stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                           timeout=900)
    if r.returncode != 0:
        raise RuntimeError(f"gmsh failed for {name}")
    X, tri, ent = read_tri(msh)
    # entity k (1-based) is the compound's k-th face; check by area
    areas = np.array([tri_frame(X[e])[2] for e in tri])
    fk = ent - 1
    for k, (oi, _b, f) in enumerate(faces_meta):
        a = areas[fk == k].sum()
        if abs(a - f.Area) > max(0.05 * f.Area, 4 * h * h):          # chords on a small bend at a coarse mesh
            raise RuntimeError(f"{name}: mesh entity {k + 1} area {a:.0f} vs face {f.Area:.0f}: face order mismatch")
    obj = np.array([faces_meta[k][0] for k in fk])
    bend = np.array([faces_meta[k][1] is not None for k in fk])
    bend_r = np.array([faces_meta[k][1] or 0.0 for k in fk])
    # drop nodes not used (gmsh keeps the edge/corner nodes of every entity)
    used = np.unique(tri)
    remap = -np.ones(len(X), int)
    remap[used] = np.arange(len(used))
    X, tri = X[used], remap[tri]
    return {"objs": objs, "X": X, "tri": tri, "obj": obj, "bend": bend, "bend_r": bend_r, "area": areas, "face": fk,
            "notes": notes, "h": h}


# --------------------------------------------------------------------------------------------- holes, ties, keep-outs
def holes_and_edges(M):
    """Per object: round holes (centre, normal, radius, nodes) and the other boundary nodes (outline, windows)."""
    X, tri, obj = M["X"], M["tri"], M["obj"]
    node_obj = np.zeros(len(X), int)
    node_obj[tri.ravel()] = np.repeat(obj, 3)
    holes, edges = [], {}
    for nodes in boundary_loops(tri):
        oi = int(node_obj[nodes[0]])
        c, n, r, rnd = loop_info(X, nodes)
        if rnd < 0.15 and r < 12.0 and len(nodes) >= 6:
            holes.append({"obj": oi, "c": c, "n": n, "r": r, "nodes": nodes})
        else:
            edges.setdefault(oi, []).append(nodes)
    return holes, {k: np.concatenate(v) for k, v in edges.items()}


def bolt_ties(holes):
    """Holes of different parts on one axis (within 1 mm, at most 40 mm apart) are one bolt or pin: tied rigidly."""
    n = len(holes)
    par = list(range(n))

    def find(i):
        while par[i] != i:
            par[i] = par[par[i]]
            i = par[i]
        return i

    for i in range(n):
        for j in range(i + 1, n):
            a, b = holes[i], holes[j]
            if a["obj"] == b["obj"] or abs(a["n"] @ b["n"]) < 0.98:
                continue
            d = b["c"] - a["c"]
            ax = d @ a["n"]
            if abs(ax) > 40.0 or np.linalg.norm(d - ax * a["n"]) > 1.0 or not 0.5 < a["r"] / b["r"] < 2.0:
                continue
            par[find(i)] = find(j)
    groups = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(i)
    return [np.concatenate([holes[i]["nodes"] for i in g]) for g in groups.values()
            if len({holes[i]["obj"] for i in g}) > 1]


def joint_nodes(M, holes, jspec, t_max):
    """Rim nodes of a fea joint or support spec (its holes; 'plane' and 'near' for the body)."""
    X = M["X"]
    out = []
    for (p, d) in jspec.get("holes", []):
        p = np.asarray(p, float)
        for h in holes:
            v = h["c"] - p
            ax = v @ h["n"]
            if abs(ax) < 20.0 and np.linalg.norm(v - ax * h["n"]) < 1.0 and abs(h["r"] - d / 2) < max(1.0, 0.15 * d):
                out.append(h["nodes"])
    for axis, val in jspec.get("plane", []):
        out.append(np.nonzero(np.abs(X[:, axis] - val) < 1.5)[0])            # the mid-surface of a 2 mm sheet
    for p, r in jspec.get("near", []):
        out.append(np.nonzero(np.linalg.norm(X - np.asarray(p, float), axis=1) < r)[0])
    return np.unique(np.concatenate(out)) if out else np.zeros(0, int)


def keep_out(M, holes, edges):
    """Elements kept solid: rings round holes, bands along edges, the bends and beside them."""
    from scipy.spatial import cKDTree
    X, tri, obj = M["X"], M["tri"], M["obj"]
    C = X[tri].mean(axis=1)
    keep = np.zeros(len(tri), bool)
    for oi, o in enumerate(M["objs"]):
        sel = np.nonzero(obj == oi)[0]
        if not o["design"] or not len(sel):
            continue
        t = o["t"]
        band = max(TOPO["band_t"][0] * t, 4.0)
        Cs = C[sel]
        k = np.zeros(len(sel), bool)
        for h in holes:
            if h["obj"] != oi:
                continue
            v = Cs - h["c"]
            ax = v @ h["n"]
            rad = np.linalg.norm(v - np.outer(ax, h["n"]), axis=1)
            k |= (rad < h["r"] + band) & (np.abs(ax) < t)
        if oi in edges:
            dist, _ = cKDTree(X[edges[oi]]).query(Cs)
            k |= dist < band
        b = M["bend"][sel]
        if b.any():
            rb = float(M["bend_r"][sel][b].max())
            dist, _ = cKDTree(Cs[b]).query(Cs)
            k |= dist < TOPO["bend_t"][0] * t + rb
        keep[sel] = k
    return keep


# --------------------------------------------------------------------------------------------- the study
class Model:
    """The shell model of one part: element stiffness, bolt ties, support, unit loads and the cases."""

    def __init__(self, M, L, name):
        import fea
        self.M, self.name = M, name
        X, tri = M["X"], M["tri"]
        mats = L["materials"]
        self.holes, self.edges = holes_and_edges(M)
        self.ties = bolt_ties(self.holes)
        self.keep = keep_out(M, self.holes, self.edges)
        ne = len(tri)
        self.K0 = np.zeros((ne, 18, 18))
        self.vol, self.dens = np.zeros(ne), np.zeros(ne)
        for e in range(ne):
            o = M["objs"][M["obj"][e]]
            m = mats[o["mat"]]
            self.K0[e], a = shell_k(X[tri[e]], m["e_gpa"] * 1000.0, m["nu"], o["t"])
            self.vol[e], self.dens[e] = a * o["t"], m["density_g_cm3"] / 1000.0
        self.dobj = np.array([M["objs"][k]["design"] for k in M["obj"]])
        self.design = self.dobj & ~self.keep
        nn = len(X)
        self.nn = nn
        self.ndof = 6 * (nn + len(self.ties))
        self.edof = (6 * tri[:, :, None] + np.arange(6)[None, None, :]).reshape(ne, 18)
        # bolt ties (penalty): each rim node rigid to its bolt's master node
        alpha = 1e3 * max(float(np.abs(self.K0[:, np.arange(18), np.arange(18)]).max()), 1.0)
        rows, cols, vals = [], [], []
        for k, nodes in enumerate(self.ties):
            m0 = 6 * (nn + k)
            cm = X[nodes].mean(axis=0)
            for i in nodes:
                G = tie_rows(X[i] - cm)
                dofs = np.r_[6 * i:6 * i + 3, m0:m0 + 6]
                rows.append(np.repeat(dofs, 9))
                cols.append(np.tile(dofs, 9))
                vals.append((alpha * G.T @ G).ravel())
        self.Ktie = (np.concatenate(rows), np.concatenate(cols), np.concatenate(vals)) if rows else None
        # support and loads (as the CP-M3 FEA)
        spec = fea.PARTS[name]
        tmax = max(o["t"] for o in M["objs"])
        sup = joint_nodes(M, self.holes, spec["support"], tmax)
        if not len(sup):
            raise RuntimeError(f"{name}: no support nodes found")
        self.fixed = np.unique((6 * sup[:, None] + np.arange(3)[None, :]).ravel())
        # every part must reach the support through the bolts (else the model is a mechanism)
        node_obj = np.zeros(len(X), int)
        node_obj[tri.ravel()] = np.repeat(M["obj"], 3)
        reach = set(node_obj[sup].tolist())
        links = [set(node_obj[t].tolist()) for t in self.ties]
        grew = True
        while grew:
            grew = False
            for g in links:
                if g & reach and not g <= reach:
                    reach |= g
                    grew = True
        loose = [o["name"] for k, o in enumerate(M["objs"]) if k not in reach]
        if loose:
            raise RuntimeError(f"{name}: not joined to the support by any bolt: {loose}")
        self.notes = list(M["notes"])
        units, joints, cases = [], {}, []
        Eye = np.eye(3)
        for case, loads in fea.cases_for(name, L):
            f = {}
            for ld in loads:
                j = fea.joint_for(name, ld["at"])
                if j == "gravity" or j is spec["support"]:
                    continue
                key = json.dumps(j, sort_keys=True, default=str)
                if key not in joints:
                    nodes = joint_nodes(M, self.holes, j, tmax)
                    if not len(nodes):
                        raise RuntimeError(f"{name}: no nodes for joint '{ld['at']}'")
                    c = X[nodes].mean(axis=0)
                    joints[key] = {"first": len(units), "c": c, "at": ld["at"], "n": int(len(nodes))}
                    for k in range(6):
                        Fu = Eye[k] if k < 3 else np.zeros(3)
                        Mu = np.zeros(3) if k < 3 else Eye[k - 3] / fea.NM
                        fv = fea.distribute(X[nodes], Fu, Mu, c)
                        F = np.zeros(self.ndof)
                        for i, v in zip(nodes, fv):
                            F[6 * i:6 * i + 3] += v
                        units.append(F)
                jj = joints[key]
                F = np.asarray(ld["force_n"], float)
                Mc = np.asarray(ld.get("moment_nm", [0, 0, 0]), float) * fea.NM + \
                    np.cross(np.asarray(ld["point_mm"], float) - jj["c"], F)
                for k in range(3):
                    f[jj["first"] + k] = f.get(jj["first"] + k, 0.0) + F[k]
                    f[jj["first"] + 3 + k] = f.get(jj["first"] + 3 + k, 0.0) + Mc[k]
            cases.append((case, f))
        self.notes.append("own weight left out (a few newtons at 3 g)")
        self.notes.append("parts bolted together are joined at their common holes only (no contact between them)")
        self.Funits = np.array(units).T                                   # (ndof, nunits)
        self.coef = np.zeros((len(units), len(cases)))
        for c, (_n, f) in enumerate(cases):
            for k, v in f.items():
                self.coef[k, c] = v
        self.cases = [c for c, _f in cases]
        self.joints = [{"at": j["at"], "rim_nodes": j["n"]} for j in joints.values()]
        self.free = np.setdiff1d(np.arange(self.ndof), self.fixed)
        self.F = self.Funits @ self.coef                                  # (ndof, ncases)

    def solve(self, xt):
        """Element densities (filtered) -> displacements of every case (ndof, ncases)."""
        import scipy.sparse as sp
        from scipy.sparse.linalg import splu
        p, emin = TOPO["penal"][0], TOPO["e_min"][0]
        s = emin + xt ** p * (1.0 - emin)
        r = np.repeat(self.edof, 18, axis=1).ravel()
        c = np.tile(self.edof, (1, 18)).ravel()
        v = (self.K0 * s[:, None, None]).ravel()
        if self.Ktie is not None:
            r, c, v = np.r_[r, self.Ktie[0]], np.r_[c, self.Ktie[1]], np.r_[v, self.Ktie[2]]
        K = sp.coo_matrix((v, (r, c)), shape=(self.ndof, self.ndof)).tocsc()
        fr = self.free
        lu = splu(K[fr][:, fr].tocsc())
        Uu = np.zeros((self.ndof, self.Funits.shape[1]))
        Uu[fr] = lu.solve(self.Funits[fr])
        return Uu @ self.coef

    def energies(self, U):
        """u_e^T K0_e u_e per element and case (ne, ncases), at full stiffness."""
        out = np.zeros((len(self.K0), U.shape[1]))
        for a in range(0, len(self.K0), 4000):
            Ue = U[self.edof[a:a + 4000]]                                  # (b, 18, nc)
            out[a:a + 4000] = np.einsum("eij,eic,ejc->ec", self.K0[a:a + 4000], Ue, Ue, optimize=True)
        return out


def density_filter(M, fe):
    """Linear density filter over the free elements, within each part only -> (H, row sums)."""
    from scipy.spatial import cKDTree
    import scipy.sparse as sp
    C = M["X"][M["tri"]].mean(axis=1)
    loc = -np.ones(len(C), int)
    loc[fe] = np.arange(len(fe))
    rows, cols, vals = [], [], []
    for oi, o in enumerate(M["objs"]):
        sel = fe[M["obj"][fe] == oi]
        if not len(sel):
            continue
        R = max(TOPO["filter_t"][0] * o["t"], 2.5 * M["h"])
        tr = cKDTree(C[sel])
        D = tr.sparse_distance_matrix(tr, R, output_type="coo_matrix")
        rows += [loc[sel[D.row]], loc[sel]]
        cols += [loc[sel[D.col]], loc[sel]]
        vals += [R - D.data, np.full(len(sel), R)]                         # the diagonal: distance 0 is dropped
    H = sp.coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))),
                      shape=(len(fe), len(fe))).tocsr()
    return H, np.asarray(H.sum(axis=1)).ravel()


def run_study(name, doc, L, fea_res, log=print):
    t0 = time.time()
    M = build_model(name, doc, L)
    S = Model(M, L, name)
    vf, share = part_vf(fea_res, name)
    ones = np.ones(len(S.vol))
    c0 = np.einsum("dc,dc->c", S.F, S.solve(ones))
    c0 = np.maximum(c0, 1e-9 * c0.max())
    fe = np.nonzero(S.design)[0]
    if not len(fe):                                                   # the hole / edge rules keep the whole part
        S.notes.append("the hole, edge and bend rules keep every element: nothing to cut in 2D")
        S.design[:] = False
        fe = np.zeros(0, int)
    H, Hs = density_filter(M, fe) if len(fe) else (None, None)
    v_design = S.vol[S.dobj].sum()
    v_keep = S.vol[S.dobj & ~S.design].sum()
    v_free = S.vol[fe].sum()
    target = vf * v_design - v_keep
    vf_used = vf
    if not len(fe):
        vf_used = 1.0
    elif target < 0.05 * v_free:                                            # the rules keep more than vf already
        target = 0.05 * v_free
        vf_used = round((target + v_keep) / v_design, 3)
    x = np.full(len(fe), target / v_free) if len(fe) else np.zeros(0)
    p, emin = TOPO["penal"][0], TOPO["e_min"][0]
    hist = []
    vol_fn = (lambda z: float(S.vol[fe] @ ((H @ z) / Hs)))
    for it in range(TOPO["iters"][0] if len(fe) else 0):
        xt = ones.copy()
        xt[fe] = (H @ x) / Hs
        se = S.energies(S.solve(xt))
        ck = se.T @ (emin + xt ** p * (1 - emin))                         # f.u per case
        J = float((ck / c0).mean())
        dJ = -(p * xt[fe] ** (p - 1) * (1 - emin)) * (se[fe] @ (1.0 / c0)) / len(c0)
        xn = oc_update(x, H.T @ (dJ / Hs), H.T @ (S.vol[fe] / Hs), target, vol_fn, TOPO["move"][0])
        ch = float(np.abs(xn - x).max())
        x = xn
        hist.append(round(J, 4))
        if it % 10 == 0:
            log(f"  {name} it {it}: objective {J:.4f}, change {ch:.3f}, {time.time() - t0:.0f} s")
        if ch < 0.01 and it > 5:
            break
    xt = ones.copy()
    if len(fe):
        xt[fe] = (H @ x) / Hs
    cut = np.zeros(len(xt), bool)
    cut[fe] = xt[fe] < TOPO["cut_below"][0]
    cb = np.einsum("dc,dc->c", S.F, S.solve(np.where(cut, 0.0, 1.0)))
    ratio = cb / c0
    worst = int(np.argmax(ratio))
    objs = []
    for oi, o in enumerate(M["objs"]):
        sel = M["obj"] == oi
        objs.append({"name": o["name"], "t_mm": o["t"], "material": o["mat"], "design": o["design"],
                     "mass_g": round(o["mass_g"], 1),
                     "mid_surface_mass_g": round(float((S.vol[sel] * S.dens[sel]).sum()), 1),
                     "kept_by_rules_share": round(float(S.vol[sel & S.keep].sum() / S.vol[sel].sum()), 3)
                     if o["design"] else None,
                     "cut_g": round(float((S.vol[sel & cut] * S.dens[sel & cut]).sum()), 1)})
    res = {"vf": vf, "vf_used": vf_used, "worst_share_cp_m3": share, "iterations": len(hist), "objective": hist,
           "elements": int(len(xt)), "nodes": int(S.nn), "bolt_ties": len(S.ties), "cases": len(S.cases),
           "joints": S.joints, "objects": objs,
           "design_mass_g": round(float((S.vol[S.dobj] * S.dens[S.dobj]).sum()), 1),
           "cut_g": round(float((S.vol[cut] * S.dens[cut]).sum()), 1),
           "compliance_ratio_cut_worst": round(float(ratio[worst]), 3), "worst_case": S.cases[worst],
           "compliance_ratio_cut_mean": round(float(ratio.mean()), 3), "notes": sorted(set(S.notes)),
           "seconds": round(time.time() - t0, 1), "count_per_robot": COUNT[name],
           "picture": f"cad/rover/out/topo/{name}.png"}
    PICS.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(PICS / f"{name}_density.npz", X=M["X"], tri=M["tri"], obj=M["obj"], density=xt, cut=cut,
                        keep=S.keep, objs=np.array([o["name"] for o in M["objs"]]))
    draw(name, M, S, xt, res)
    return res


def draw(name, M, S, xt, res):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    X, tri = M["X"], M["tri"]
    panels = []
    for oi, o in enumerate(M["objs"]):
        if not o["design"]:
            continue
        sel = M["obj"] == oi
        a_obj = S.vol[sel].sum()
        for k in np.unique(M["face"][sel]):
            fs = sel & (M["face"] == k) & ~M["bend"]
            if fs.any() and S.vol[fs].sum() >= 0.03 * a_obj:
                panels.append((o["name"], fs))
    n = max(len(panels), 1)
    cols = min(3, n)
    rws = math.ceil(n / cols)
    fig, axs = plt.subplots(rws, cols, figsize=(5.2 * cols, 4.0 * rws), squeeze=False)
    for ax, (on, fs) in zip(axs.ravel(), panels):
        P = X[tri[fs]]
        c0 = P.reshape(-1, 3).mean(axis=0)
        _u, _s, vt = np.linalg.svd(P.reshape(-1, 3) - c0, full_matrices=False)
        uv = np.stack([(P - c0) @ vt[0], (P - c0) @ vt[1]], axis=-1)
        g = 1.0 - 0.85 * np.clip(xt[fs], 0.0, 1.0)
        fc = [(0.30, 0.45, 0.75) if k else (v, v, v) for v, k in zip(g, S.keep[fs])]
        ax.add_collection(PolyCollection(uv, facecolors=fc, edgecolors="none"))
        ax.autoscale()
        ax.set_aspect("equal")
        ax.set_title(on, fontsize=9)
        ax.tick_params(labelsize=7)
    for ax in axs.ravel()[len(panels):]:
        ax.axis("off")
    fig.suptitle(f"{name}: dark = keep, white = cut, blue = kept by the hole / edge / bend rules. Kept share "
                 f"{res['vf_used']}, {res['cut_g']} g to cut per part (2D study, Calculated)", fontsize=9)
    fig.tight_layout()
    fig.savefig(PICS / f"{name}.png", dpi=110)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--parts", default="")
    a = ap.parse_args(argv)
    import FreeCAD
    import fea
    L = json.loads(fea.LOADS.read_text(encoding="utf-8"))
    fr = json.loads(FEA_RESULT.read_text(encoding="utf-8"))
    names = [n for n in a.parts.split(",") if n] or list(DESIGN)
    prev = json.loads(RESULT.read_text(encoding="utf-8")) if RESULT.exists() else {}
    parts = prev.get("parts", {})
    doc = FreeCAD.openDocument(str(fea.FCSTD))
    for n in names:
        print(f"part {n}", flush=True)
        parts[n] = run_study(n, doc, L, fr, log=lambda s: print(s, flush=True))
        r = parts[n]
        print(f"  {n}: kept {r['vf_used']}, cut {r['cut_g']} g of {r['design_mass_g']} g (x{r['count_per_robot']}), "
              f"compliance x{r['compliance_ratio_cut_worst']} worst, {r['iterations']} it, {r['seconds']} s", flush=True)
        write(parts)
    write(parts)


def write(parts):
    order = [n for n in DESIGN if n in parts]
    out = {"_label": "Calculated (CP-M4): 2D SIMP density study per plate (cad/rover/topo2d.py); a map of where to "
                     "cut, not the pockets (CP-M5 / CP-M6 draw them and re-check them in the 3D FEA)",
           "inputs": {k: {"value": v[0], "source": v[1]} for k, v in TOPO.items()},
           "parts": {n: parts[n] for n in order},
           "cut_per_robot_g": round(sum(parts[n]["cut_g"] * parts[n]["count_per_robot"] for n in order), 1)}
    RESULT.write_text(json.dumps(out, indent=1), encoding="utf-8")
    print(f"cut per robot {out['cut_per_robot_g']:.0f} g")


if __name__ == "__main__":
    import sys
    sys.path.insert(0, str(HERE))
    main()
