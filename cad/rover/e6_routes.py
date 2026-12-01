"""CP-H3 (D-038): Explorer 6's outside cable routes, checked at every pose, and every cable's cut length.

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/e6_routes.py   -> out/e6_routes.json

A route is a chain of clip points (cable-bundle centres), each fixed to one rigid group: the body, the rear arm
(with its corner head), the front arm, the bogie (with the middle corner and the front head), a turning knuckle, or
the knee actuator. Where a route goes from one group to the next it crosses a joint: that span is a service loop.
Left side only; the right side is its mirror image (the plug brackets are mirrored).

CP-P3: the cables now start at the inline plugs on the bracket inside the tray and leave through the pivot tube (D-039).
The body part of the routes below (B1..B3, under the floor) is the old front-wall path: CP-H3 redraws it, so main() stops.

Checked over the arm stops, the knee ends, the bogie stops and steering 0 / +/-60 deg (135 poses):
  - every span keeps >= 3 mm (D-036) from every part that moves against it, and from every tyre;
  - a span between two clips on the same group may touch that group's parts but not run through them;
  - the stretched length of each cable (its longest pose).
Cut length = longest stretched length x 1.10 + one loop allowance per joint crossed (Design, D-038).
Inside the tray (plug bracket to the boards) the lengths are straight runs along x, y and z (Design: tied to the
walls and floor) x 1.10 + 20 mm at each end. Cable sizes are Assumption until the wire is bought.
"""
from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build_rover2 as B  # noqa: E402

ROOT = HERE.parents[1]
HARN = json.loads((ROOT / "product" / "rover" / "e6_harness.json").read_text(encoding="utf-8"))
OUT = B.OUT / "e6_routes.json"

RULES = {
    "clear_mm": (3.0, "Design: as the arms' running gaps (D-036)"),
    "cut_factor": (1.10, "Design (D-038): longest stretched length + 10 %"),
    "loop_mm": ({"pivot": 30.0, "knee": 30.0, "steer": 40.0, "actuator": 20.0},
                "Design (D-038): one service loop per joint crossed"),
    "inside_end_mm": (20.0, "Design: strain relief at each end of an inside run"),
    "cable_d_mm": ({"MOT": 6.0, "SRV": 4.0, "KNEE": 4.5, "ANG": 4.0, "SW": 3.0},
                   "Assumption: silicone cores in braided sleeve; measure the bought cable"),
    "bundle": (1.2, "Assumption: bundle diameter = 1.2 x root-sum-square of its cables (packing and sleeve); a single "
                    "cable + 1 mm sleeve"),
}
R_ = {k: v[0] for k, v in RULES.items()}
CLEAR = R_["clear_mm"]
STEP = 3.0
OWN_SKIP = 12.0                                               # a loop's first mm off its clip may touch that clip's group

XB1, ST = B.XB1, B.ST
A0, K0 = np.array(B.A_PT), np.array(B.K_PT)
U0 = (K0 - A0) / np.linalg.norm(K0 - A0)
N0 = np.array([-U0[1], U0[0]])                                # across the actuator, "up" side (+n)


def a_pt(u, n):
    """Rest (phi 0, knee 0) robot-frame x, z of actuator-frame u (along, from the rear eye) and n (across)."""
    p = A0 + U0 * u + N0 * n
    return float(p[0]), float(p[1])


def apt(u, n, y=B.Y_BAND_C):
    x, z = a_pt(u, n)
    return (x, y, z)


# ---------------------------------------------------------------- the clip points (left side, rest pose)
Z_UF = 152.0                                                  # under the tray floor (floor underside 165)
WP = {
    # body: under the floor from the front wall back towards the pivot; the two hops start clear of the rocker block
    "B1": ("B", (175.0, 70.0, Z_UF)), "B2": ("B", (40.0, 70.0, Z_UF)),
    "B3f": ("B", (-20.0, 88.0, 132.0)), "B3r": ("B", (-25.0, 86.0, 138.0)),
    # rear arm: below the plate's lower edge, then under the rear head's web
    "R1": ("R", (-55.0, 117.0, 161.0)), "R2": ("R", (-150.0, 117.0, 154.5)), "R3": ("R", (-195.0, 117.0, 151.0)),
    "R4": ("R", (-215.0, 150.0, 147.5)), "R5m": ("R", (-240.0, 175.0, 148.5)), "R5s": ("R", (-240.0, 190.0, 148.5)),
    "E_SRV-RL": ("R", (-240.0, 205.0, 162.0)),
    "Rk": ("R", (-150.0, 140.0, 158.0)),
    # rear knuckle: up the drop plate's inner face, along the motor's top to the encoder lead (Assumption: the lead
    # leaves the back cap upward; check the part)
    "KR4": ("KR", (-240.0, 203.5, 112.0)), "KR3": ("KR", (-240.0, 203.5, 102.5)),
    "E_MOT-RL": ("KR", (-240.0, 141.0, 102.5)),
    # knee actuator: along the underside of its housing to the rear eye
    "A1": ("A", apt(8.0, -14.0)), "A2": ("A", apt(57.0, -13.0)), "E_KNEE-L": ("A", apt(30.0, -13.0)),
    "E_SW-HOME": ("A", apt(93.0, -9.5)),
    # front arm: from its rear lower edge by the bearing (small radius: the front arm turns +/-44 deg against the
    # body), forward below its lower edge (outboard of the rear arm, inboard of the bogie) to under the bogie pivot
    "F1": ("F", (-12.0, 131.0, 176.0)), "F2": ("F", (20.0, 131.0, 153.0)), "F3": ("F", (70.0, 131.0, 136.0)),
    "F4": ("F", (108.0, 131.0, 117.0)),
    # bogie: on its plate's inner face, both ways; under its lower edge to the sensor cap and the front head
    "G1": ("G", (125.0, 146.0, 119.0)), "Ga": ("G", (125.0, 157.0, 116.0)), "E_ANG-BOG-L": ("G", (120.0, 172.0, 128.0)),
    "G2m": ("G", (60.0, 146.0, 146.0)), "G3m": ("G", (5.0, 146.0, 156.0)),
    "E_MOT-ML": ("G", (-10.0, 141.0, 102.5)),
    "G2f": ("G", (180.0, 146.0, 142.0)), "G3f": ("G", (215.0, 146.0, 141.5)), "G4f": ("G", (235.0, 165.0, 143.0)),
    "G5m": ("G", (250.0, 175.0, 148.5)), "G5s": ("G", (250.0, 190.0, 148.5)), "E_SRV-FL": ("G", (250.0, 205.0, 162.0)),
    # front knuckle
    "KF4": ("KF", (250.0, 203.5, 112.0)), "KF3": ("KF", (250.0, 203.5, 102.5)),
    "E_MOT-FL": ("KF", (250.0, 141.0, 102.5)),
}
TR, TF = ["B1", "B2", "B3r"], ["B1", "B2", "B3f"]
ROUTES = {                                                    # after the plug and its drop: clip names to the device
    "MOT-RL": TR + ["R1", "R2", "R3", "R4", "R5m", "KR4", "KR3", "E_MOT-RL"],
    "SRV-RL": TR + ["R1", "R2", "R3", "R4", "R5s", "E_SRV-RL"],
    "KNEE-L": TR + ["R1", "R2", "Rk", "A1", "E_KNEE-L"],
    "SW-HOME": TR + ["R1", "R2", "Rk", "A1", "A2", "E_SW-HOME"],
    "ANG-BOG-L": TF + ["F1", "F2", "F3", "F4", "G1", "Ga", "E_ANG-BOG-L"],
    "MOT-ML": TF + ["F1", "F2", "F3", "F4", "G1", "G2m", "G3m", "E_MOT-ML"],
    "MOT-FL": TF + ["F1", "F2", "F3", "F4", "G1", "G2f", "G3f", "G4f", "G5m", "KF4", "KF3", "E_MOT-FL"],
    "SRV-FL": TF + ["F1", "F2", "F3", "F4", "G1", "G2f", "G3f", "G4f", "G5s", "E_SRV-FL"],
}
JOINT = {frozenset(("B", "R")): "pivot", frozenset(("B", "F")): "pivot", frozenset(("F", "G")): "pivot",
         frozenset(("R", "KR")): "steer", frozenset(("G", "KF")): "steer", frozenset(("R", "A")): "actuator"}
MIRROR = {"MOT-RR": "MOT-RL", "MOT-MR": "MOT-ML", "MOT-FR": "MOT-FL", "SRV-RR": "SRV-RL", "SRV-FR": "SRV-FL",
          "KNEE-R": "KNEE-L", "ANG-BOG-R": "ANG-BOG-L"}

PLUGS = {p["tag"]: p for ps in HARN["plugs"].values() for p in ps}
CABLES = {c["tag"]: c for c in HARN["cables"]}


def plug_points(tag):
    s = PLUGS[tag]["site"]
    y, z = (sum(s[k]) / 2 for k in ("y_mm", "z_mm"))
    return [(f"P_{tag}", ("B", (s["x_mm"][1], y, z))), (f"T_{tag}", ("B", (0.0, B.Y_TUBE0, B.Z_ROCK)))]


def kind(tag):
    return tag.split("-")[0]


def chain(tag):
    pts = plug_points(tag) + [(n, WP[n]) for n in ROUTES[tag]]
    return pts


def cable_d(tag):
    return R_["cable_d_mm"][kind(tag)]


def spans():
    """Every span used, with the cables in it and the bundle radius."""
    out = {}
    for tag in ROUTES:
        ch = chain(tag)
        for (n1, w1), (n2, w2) in zip(ch, ch[1:]):
            out.setdefault((n1, n2), {"a": w1, "b": w2, "cables": []})["cables"].append(tag)
    for sp in out.values():
        ds = [cable_d(t) for t in sp["cables"]]
        d = ds[0] + 1.0 if len(ds) == 1 else R_["bundle"] * math.sqrt(sum(x * x for x in ds))
        sp["r"] = d / 2
    return out


# ---------------------------------------------------------------- poses: group placements
def mat(pl):
    m = pl.toMatrix()
    return np.array([[m.A11, m.A12, m.A13, m.A14], [m.A21, m.A22, m.A23, m.A24], [m.A31, m.A32, m.A33, m.A34],
                     [0, 0, 0, 1.0]])


def pose_mats(phi, knee, beta, sig):
    pr = B.rot((0, 0, B.Z_ROCK), (0, 1, 0), phi)
    pf = pr.multiply(B.knee_pl(knee))
    pb = pf.multiply(B.rot((B.X_BOG, 0, B.Z_BOG), (0, 1, 0), beta))
    kr = pr.multiply(B.rot((B.X_AX["R"], B.Y_W, 0), (0, 0, 1), sig))
    kf = pb.multiply(B.rot((B.X_AX["F"], B.Y_W, 0), (0, 0, 1), sig))
    M = {"B": np.eye(4), "R": mat(pr), "F": mat(pf), "G": mat(pb), "KR": mat(kr), "KF": mat(kf)}
    a = M["R"] @ np.array([A0[0], 0, A0[1], 1.0])
    k = M["F"] @ np.array([K0[0], 0, K0[1], 1.0])
    d = np.array([k[0] - a[0], k[2] - a[2]])
    ang = math.atan2(d[1], d[0]) - math.atan2(U0[1], U0[0])
    c, s = math.cos(ang), math.sin(ang)
    T = np.eye(4)                                             # actuator frame: turn about the rear eye in x-z
    T[0, 0], T[0, 2], T[2, 0], T[2, 2] = c, -s, s, c
    T[0, 3] = a[0] - (c * A0[0] - s * A0[1])
    T[2, 3] = a[2] - (s * A0[0] + c * A0[1])
    M["A"] = T
    return M


def tp(M, g, p):
    return (M[g] @ np.array([p[0], p[1], p[2], 1.0]))[:3]


# ---------------------------------------------------------------- obstacles: tessellated once, moved per pose
def tess(s, tol=0.8):
    pts, fs = s.tessellate(tol)
    if not fs:
        return None
    return np.array([[q.x, q.y, q.z] for q in pts]), np.array(fs)


class Obst:
    def __init__(self):
        self.items = []                                       # (group, name, verts, faces)

    def add(self, g, name, s):
        t = tess(s)
        if t is not None:
            self.items.append((g, name, t[0], t[1]))

    def posed(self, M, extra):
        T, G, N = [], [], []
        for g, name, P, F in self.items:
            Q = (np.c_[P, np.ones(len(P))] @ M[g].T)[:, :3]
            T.append(Q[F])
            G += [g] * len(F)
            N += [name] * len(F)
        for g, name, s in extra:                              # the actuator and damper, made per pose
            t = tess(s)
            if t is not None:
                T.append(t[0][t[1]])
                G += [g] * len(t[1])
                N += [name] * len(t[1])
        return np.concatenate(T), np.array(G), np.array(N)


def closest_on_tris(p, A, Bv, C):
    """Distance from point p (3,) to each triangle (Ericson's closest point, vectorised)."""
    ab, ac, ap = Bv - A, C - A, p - A
    d1, d2 = np.einsum("ij,ij->i", ab, ap), np.einsum("ij,ij->i", ac, ap)
    bp = p - Bv
    d3, d4 = np.einsum("ij,ij->i", ab, bp), np.einsum("ij,ij->i", ac, bp)
    cp = p - C
    d5, d6 = np.einsum("ij,ij->i", ab, cp), np.einsum("ij,ij->i", ac, cp)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    den = np.where(np.abs(va + vb + vc) < 1e-12, 1e-12, va + vb + vc)
    v, w = vb / den, vc / den
    q = A + ab * v[:, None] + ac * w[:, None]                 # inside the face
    with np.errstate(divide="ignore", invalid="ignore"):
        def seg(a, b):
            e = b - a
            t = np.clip(np.einsum("ij,ij->i", p - a, e) / np.maximum(np.einsum("ij,ij->i", e, e), 1e-12), 0, 1)
            return a + e * t[:, None]
        outside = (va < 0) | (vb < 0) | (vc < 0)
        cand = [seg(A, Bv), seg(Bv, C), seg(C, A)]
        dd = np.stack([np.linalg.norm(c - p, axis=1) for c in cand])
        edge = np.min(dd, axis=0)
    face = np.linalg.norm(q - p, axis=1)
    return np.where(outside, edge, face)


def wheel(name):
    return name.startswith(("wheel_", "hub_"))


def main():
    sys.exit("CP-H3: redraw the body part of the routes (bracket, pivot tube, hop to each arm) first")
    t0 = time.time()
    sides = B.left_side()
    body = B.body_parts()
    ob = Obst()
    keep_body = ("tray", "deck", "wall_doubler_L", "rocker_block_L", "rocker_shaft_L", "spacer_shaft_L")
    for k, v in body.items():
        if k in keep_body or (k.startswith("fast_body") and v.BoundBox.YMax > 60):
            ob.add("B", k, v)
    for g, d in zip(("R", "F", "G", "KR", "KF"), sides):
        for k, v in d.items():
            ob.add(g, k, v)
    print("obstacles", len(ob.items), round(time.time() - t0), "s", flush=True)

    SP = spans()
    lim_r, lim_b = B.P["diff_stop_deg"], B.P["bogie_stop_deg"]
    poses = [(phi, kn, be, sg) for phi in (-lim_r, 0.0, lim_r) for kn in (B.KNEE_LO, 0.0, B.KNEE_HI)
             for be in (-lim_b, -35.0, 0.0, 35.0, lim_b) for sg in (-60.0, 0.0, 60.0)]
    if "--quick" in sys.argv:
        poses = [(0.0, 0.0, 0.0, 0.0)] + poses[::34]
    res = {k: {"min_gap": 1e9, "where": None, "own_min": 1e9, "own_where": None, "len": [1e9, -1e9]} for k in SP}
    for i, (phi, kn, be, sg) in enumerate(poses):
        M = pose_mats(phi, kn, be, sg)
        R, F, Bg, KR, KF, act, dmp, _, _ = B.pose_side(*sides, phi=phi, knee=kn, beta=be, sig=sg)
        extra = [("A", "actuator", act["actuator"]), ("A", "knee_home_sw", act["knee_home_sw"]),
                 ("AR", "actuator_rod", act["actuator_rod"]), ("AR", "knee_home_magnet", act["knee_home_magnet"]),
                 ("D", "damper", dmp["damper"]), ("DR", "damper_rod", dmp["damper_rod"])]
        T, TG, TN = ob.posed(M, extra)
        lo, hi = T.min(axis=1), T.max(axis=1)
        for key, sp in SP.items():
            (ga, pa), (gb, pb_) = sp["a"], sp["b"]
            a, b = tp(M, ga, pa), tp(M, gb, pb_)
            L = float(np.linalg.norm(b - a))
            rr = res[key]
            rr["len"] = [min(rr["len"][0], L), max(rr["len"][1], L)]
            reach = sp["r"] + CLEAR + 2.0
            bl, bh = np.minimum(a, b) - reach, np.maximum(a, b) + reach
            m = np.all(hi >= bl, axis=1) & np.all(lo <= bh, axis=1)
            if not m.any():
                continue
            Tm, Gm, Nm = T[m], TG[m], TN[m]
            n = max(2, int(math.ceil(L / STEP)) + 1)
            wh = np.array([wheel(x) for x in Nm])
            for j in range(n):
                f = j / (n - 1)
                p = a + (b - a) * f
                d = closest_on_tris(p, Tm[:, 0], Tm[:, 1], Tm[:, 2]) - sp["r"]
                da, db = f * L, (1 - f) * L
                own = np.zeros(len(Gm), bool)
                if ga == gb:
                    own = (Gm == ga)
                else:
                    own = ((Gm == ga) & (da < OWN_SKIP)) | ((Gm == gb) & (db < OWN_SKIP))
                foreign = (~own) | wh
                if foreign.any():
                    k = int(np.argmin(np.where(foreign, d, 1e9)))
                    if d[k] < rr["min_gap"]:
                        rr["min_gap"] = float(d[k])
                        rr["where"] = {"part": str(Nm[k]), "group": str(Gm[k]), "pose": [phi, kn, be, sg],
                                       "at": [round(float(x), 1) for x in p]}
                if ga == gb and own.any() and not (ga == "B"):
                    k = int(np.argmin(np.where(own & ~wh, d, 1e9)))
                    if own[k] and d[k] < rr["own_min"]:
                        rr["own_min"] = float(d[k])
                        rr["own_where"] = {"part": str(Nm[k]), "pose": [phi, kn, be, sg],
                                           "at": [round(float(x), 1) for x in p]}
        if (i + 1) % 15 == 0:
            print("pose", i + 1, "of", len(poses), round(time.time() - t0), "s", flush=True)

    # ---------------------------------------------------------------- per cable
    loops = R_["loop_mm"]
    cab = {}
    for tag in ROUTES:
        ch = chain(tag)
        keys = list(zip([n for n, _ in ch], [n for n, _ in ch][1:]))
        joints = [JOINT[frozenset((SP[k]["a"][0], SP[k]["b"][0]))] for k in keys if SP[k]["a"][0] != SP[k]["b"][0]]
        lmax = sum(res[k]["len"][1] for k in keys)
        lmin = sum(res[k]["len"][0] for k in keys)
        hop = {f"{k[0]}-{k[1]}": round(res[k]["len"][1] - res[k]["len"][0], 1) for k in keys
               if SP[k]["a"][0] != SP[k]["b"][0]}
        loop = sum(loops[j] for j in joints)
        cab[tag] = {"stretched_mm": round(lmax, 1), "shortest_pose_mm": round(lmin, 1), "joints": joints,
                    "loop_mm": loop, "loop_take_up_mm": hop,
                    "loops_cover_take_up": all(
                        res[k]["len"][1] - res[k]["len"][0] <= loops[JOINT[frozenset((SP[k]["a"][0], SP[k]["b"][0]))]]
                        for k in keys if SP[k]["a"][0] != SP[k]["b"][0]),
                    "cut_mm": int(math.ceil((lmax * R_["cut_factor"] + loop) / 10.0) * 10),
                    "min_gap_mm": round(min(res[k]["min_gap"] for k in keys), 2)}
    for tag, twin in MIRROR.items():
        cab[tag] = dict(cab[twin], mirror_of=twin)

    span_out = []
    for key, sp in SP.items():
        rr = res[key]
        span_out.append({"span": f"{key[0]}-{key[1]}", "groups": [sp["a"][0], sp["b"][0]], "cables": sp["cables"],
                         "bundle_d_mm": round(2 * sp["r"], 1), "len_mm": [round(x, 1) for x in rr["len"]],
                         "min_gap_mm": round(rr["min_gap"], 2) if rr["min_gap"] < 1e8 else None, "where": rr["where"],
                         "own_min_mm": round(rr["own_min"], 2) if rr["own_min"] < 1e8 else None,
                         "own_where": rr["own_where"],
                         "ok": (rr["min_gap"] >= CLEAR) and (rr["own_min"] >= -0.5)})
    bad = [s for s in span_out if not s["ok"]]
    out = {"_label": "Calculated (CP-H3): Explorer 6 outside cable routes over 135 poses (left side; right = mirror)",
           "rules": {k: {"value": v, "source": s} for k, (v, s) in RULES.items()},
           "poses": len(poses), "clips": {k: {"group": g, "xyz": [round(c, 1) for c in p]} for k, (g, p) in WP.items()},
           "routes": ROUTES, "spans": span_out, "cables": cab, "failing_spans": [s["span"] for s in bad],
           "ok": not bad}
    OUT.write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    print("spans", len(span_out), "failing", len(bad), round(time.time() - t0), "s")
    for s in sorted(span_out, key=lambda s: (s["min_gap_mm"] if s["min_gap_mm"] is not None else 99)):
        flag = "" if s["ok"] else "  <-- FAIL"
        print(f"{s['span']:22s} {'/'.join(s['groups']):6s} d {s['bundle_d_mm']:5.1f} gap {s['min_gap_mm']} "
              f"own {s['own_min_mm']} {(s['where'] or {}).get('part')} {(s['where'] or {}).get('pose')} "
              f"{(s['where'] or {}).get('at') if not s['ok'] else ''} "
              f"{(s['own_where'] or {}).get('at') if not s['ok'] else ''} "
              f"{(s['own_where'] or {}).get('part') if s['own_min_mm'] is not None and s['own_min_mm'] < 0 else ''}{flag}")
    for tag, c in cab.items():
        if "mirror_of" not in c:
            print(tag, c["stretched_mm"], c["cut_mm"], c["joints"], c["loop_take_up_mm"])


if __name__ == "__main__":
    main()
