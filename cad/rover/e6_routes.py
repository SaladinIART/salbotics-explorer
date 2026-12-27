"""CP-H3 (D-038, D-039): Explorer 6's cable routes, checked at every pose, and every cable's cut length.

    "C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/e6_routes.py [--quick]   -> out/e6_routes.json

Each arm cable runs from its inline plug on the bracket inside the tray, round to the pivot tube, out of the tube's end,
over the grommet at its own angle (one layer), and on along its arm. A route is a chain of clip points, each fixed to one
rigid group: the body, the rear arm (with its corner head), the front arm, the bogie (with the middle corner and the front
head), a turning knuckle, or the knee actuator. A span from one group to the next crosses a joint: a service loop.
Left side only; the right side is its mirror image (the plug brackets are mirrored).

Checked over the arm stops, the knee ends, the bogie stops and steering 0 / +/-60 deg:
  - every span keeps >= 3 mm (D-036) from every part that moves against it, and from every tyre;
  - a span between two clips on the same group may touch that group's parts but not run through them; at the tube's end
    the cables lie on the rubber grommet and the tube it covers, on purpose;
  - the stretched length of each cable (its longest pose).
Cut length = longest stretched length x 1.10 + one loop allowance per joint crossed (Design, D-038).
Inside the tray (plug bracket to the boards, and the board cables) the lengths are straight runs along x, y and z (Design:
tied to the walls and floor) x 1.10 + 20 mm at each end. Cable sizes are Assumption until the wire is bought; bends are
drawn as corners, so the real cable needs its bend radius inside the 10 % (Assumption).
"""
from __future__ import annotations

import json
import math
import os
import re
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
    "cable_d_mm": (HARN["checks"]["cable_od_mm"], "Calculated in e6_harness.json from assumed wire sizes (Assumption)"),
    "belly_room_mm": (3.0, "Design: the bogie's front-down stop is checked this much past the spacer's nominal stop"),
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
JOINT = {frozenset(("B", "R")): "pivot", frozenset(("B", "F")): "pivot", frozenset(("F", "G")): "pivot",
         frozenset(("R", "KR")): "steer", frozenset(("G", "KF")): "steer", frozenset(("R", "A")): "actuator"}
MIRROR = {"MOT-RR": "MOT-RL", "MOT-MR": "MOT-ML", "MOT-FR": "MOT-FL", "SRV-RR": "SRV-RL", "SRV-FR": "SRV-FL",
          "KNEE-R": "KNEE-L", "ANG-BOG-R": "ANG-BOG-L"}
PLUGS = {p["tag"]: p for ps in HARN["plugs"].values() for p in ps}
CABLES = {c["tag"]: c for c in HARN["cables"]}
HOP_OK = ("pivot_grommet_L", "rocker_shaft_L")                # the cables lie on these at the tube's end
ZR = B.Z_ROCK


def pol(r, deg, y):
    return (r * math.cos(math.radians(deg)), y, ZR + r * math.sin(math.radians(deg)))


# lanes: order number per cable, spacing so neighbours sit side by side
RL = {"MOT-RL": 0, "SRV-RL": 1, "KNEE-L": 2}
RZ = {"MOT-RL": 0.0, "SRV-RL": 5.0, "KNEE-L": 9.8}
FL = {"MOT-FL": 0.0, "SRV-FL": 5.0, "ANG-BOG-L": 9.5, "MOT-ML": 14.5}
IN0 = (0.0, 75.0, ZR)
X = (0.0, 144.5, ZR)
# the rim: each cable bends over the grommet at its own angle (single layer), then the fan closes to r 40
RIM = {"MOT-RL": (172, 163), "SRV-RL": (149, 156.5), "KNEE-L": (127, 150.5),
       "MOT-FL": (-20, -52), "SRV-FL": (-45, -59), "ANG-BOG-L": (-65, -65), "MOT-ML": (-88, -72)}
YF = 148.2


def chains():
    """Design (CP-H3): {tag: [(clip, group, xyz at rest)]}, left side; lanes keep neighbours side by side."""
    out = {}
    for tag in list(RL) + list(FL):
        q = PLUGS[tag]["site"]
        y, z = sum(q["y_mm"]) / 2, sum(q["z_mm"]) / 2
        c = [("P", "B", (q["x_mm"][1], y, z)), ("I1", "B", (-34.0, 62.0, 0.5 * (z + ZR))), ("I2", "B", (-9.0, 62.0, ZR)), ("I3", "B", IN0),
             ("X", "B", pol(5.5, RIM[tag][0], 146.4))]
        if tag in RL:
            i, dz = RL[tag], RZ[tag]
            c += [("h0", "R", pol(13.0, RIM[tag][0], YF)), ("h1", "R", pol(40, RIM[tag][1], 147.8)), ("h2", "R", (-61.0 - 4.6 * i, 146.6, 196.0 + dz * 0.02)),
                  ("r1", "R", (-75.0 - 4 * i, 134.6, 193.5 + dz * 0.9)), ("r2", "R", (-104.0, 134.6, 192.0 + dz * 0.6))]
            if tag == "KNEE-L":
                c += [("r3", "R", (-138.0, 134.6, 165.0 + (dz - 9.8))), ("rk", "R", (-150.0, 139.0, 160.0))]
                c += [("a1", "A", apt(8.0, -14.0))]
                c += [("e", "A", apt(30.0, -13.0))]
            else:
                o = 0.0 if tag == "MOT-RL" else 6.0
                c += [("r3", "R", (-125.0 - o, 134.6, 160.0)), ("r4", "R", (-150.0, 120.0 + o, 154.0)), ("r5", "R", (-195.0, 117.0 + o, 150.5)),
                      ("r6", "R", (-215.0, 150.0, 147.5 - 0.0))]
                c += ([("r7", "R", (-240.0, 175.0, 148.5)), ("k1", "KR", (-240.0, 203.5, 112.0)), ("k2", "KR", (-240.0, 203.5, 102.5)),
                       ("e", "KR", (-240.0, 141.0, 102.5))] if tag == "MOT-RL" else
                      [("r7", "R", (-240.0, 190.0, 148.5)), ("e", "R", (-240.0, 205.0, 162.0))])
        else:
            o = FL[tag]
            c += [("f0", "F", pol(13.0, RIM[tag][0], YF)), ("f1", "F", pol(40, RIM[tag][1], 147.0)),
                  ("f2", "F", (30.0, 136.5 - o, 144.0)), ("f3", "F", (70.0, 136.5 - o, 130.0)), ("f4", "F", (104.0, 136.5 - o, 114.5)), ("f5", "F", (111.0 + o, 146.5, 115.5))]
            g = [("g1", "G", (111.0 + o, 156.0, 114.5))]
            if tag == "ANG-BOG-L":
                g += [("ga", "G", (120.0, 164.0, 112.5)), ("gb", "G", (120.0, 184.0, 112.0)), ("e", "G", (120.0, 194.0, 115.0))]
            elif tag == "MOT-ML":
                g += [("g1b", "G", (112.0, 172.0, 111.5)), ("g2", "G", (84.0, 178.0, 126.0)), ("g2b", "G", (45.0, 178.0, 135.0)), ("g3", "G", (20.0, 178.0, 144.5)), ("g4", "G", (-36.0, 186.0, 149.5)), ("g5", "G", (-37.5, 190.0, 110.0)), ("g6", "G", (-37.5, 186.0, 78.0)), ("e", "G", (-37.5, 147.0, 78.0))]
            else:
                g += [("g2", "G", (180.0, 146.0, 142.0)), ("g3", "G", (215.0, 146.0, 141.5)), ("g4", "G", (235.0, 165.0, 143.0))]
                g += ([("g5", "G", (250.0, 175.0, 148.5)), ("k1", "KF", (250.0, 203.5, 112.0)), ("k2", "KF", (250.0, 203.5, 102.5)),
                       ("e", "KF", (250.0, 141.0, 102.5))] if tag == "MOT-FL" else
                      [("g5", "G", (250.0, 190.0, 148.5)), ("e", "G", (250.0, 205.0, 162.0))])
            c += g
        out[tag] = c
    return out


def cable_d(tag):
    return R_["cable_d_mm"][CABLES[tag]["plug"]]


# ---------------------------------------------------------------- inside the tray: connector places and cut lengths
def inside_points():
    """Robot-frame places (mm) of the ends inside the tray: drive-board connectors (pcb/drive_layout.py), the drivers,
    the packs and switches (CAD). Left = +y; the board's y axis is taken as the robot's (Assumption: KiCad's STEP)."""
    src = (ROOT / "product" / "rover" / "pcb" / "drive_layout.py").read_text(encoding="utf-8")
    e = B.P["elec"]
    zb = B.Z_FLOOR + B.ST + e["drive"]["standoff"] + 1.6
    at = {}
    for n, x, y in re.findall(r'"(J\d+)": \((-?[\d.]+), (-?[\d.]+), ', src):
        at[n] = (float(x), float(y))
    for s in range(4):
        at[f"J{23 + s}"] = (66.0 + 4 * s, 8.0)
    for m in range(6):
        at[f"J{10 + m}"] = ((-8.0, 7.0, 22.0)[m % 3], 47.0 if m < 3 else -47.0)
    for s in range(3):
        at[f"J{19 + s}"] = ((37.0, 51.5, 66.0)[s], 47.0)
    for d in range(3):
        at[f"J{6 + d}"] = ((5.0, 25.0, 45.0)[d], -25.0)
    pts = {k: (e["drive"]["x"] + x, y, zb) for k, (x, y) in at.items()}
    m = e["mdd3a"]
    for i, (x, sy) in enumerate((x, sy) for sy in (1, -1) for x in m["x"]):
        pts[f"MDD3A{i + 1}"] = (x, sy * 88.0, m["z"])
    bx = e["bec"]
    pts["BEC"] = (bx["x"], bx["y"], B.Z_FLOOR + B.ST + bx["size"][2])
    for n in ("motor", "control"):
        y, z = e["switches"][n][:2]
        pts[f"switch_{n}"] = (B.XB0 + 26.0, y, z)
    t = e["tray"]
    pts["pack_motor"] = (t["x"][0], 0.0, 200.0)
    pts["pack_control"] = (t["x"][0], 0.0, 215.0)
    pts["brain"] = (e["carrier"]["x"] + 60.0, 0.0, B.Z_FLOOR + B.ST + e["shelf"]["standoff"] + 14.0)
    pts["brain_rear"] = (e["carrier"]["x"] - 60.0, 40.0, pts["brain"][2])
    pts["ANG-DIFF"] = (B.X_DIFF, 0.0, B.Z_TOP + 20.0)
    # CP-V2b (D-041): the IMU's plug and each laser's, and the brain carrier's plugs for them (pcb/layout.py places,
    # board centre on the carrier's x; the board's y taken as the robot's, Assumption as for the drive board)
    im = e["imu"]
    pts["IMU"] = (im["x"], im["y"] + im["board"][1] / 2 + im["plug"][1], B.Z_FLOOR + B.ST + im["standoff"] + 3.0)
    for n, pl in B.ELY.tof_frames(e["tof"], B.XB1 - B.ST).items():
        q = pl.multVec(B.V(-16.0, 0.0, -e["tof"]["board"][1] / 2))
        pts[f"LAS-{n}"] = (q.x, q.y, q.z)
    # CP-N6 (D-048): each floor sensor, its hole in the end wall, and the hub on the floor
    g = e["grid"]
    for n, pl in B.ELY.grid_frames(g).items():
        w = g["front" if n[0] == "F" else "rear"]
        side = 1 if pl.Base.y > 0 else -1
        pts[f"FLR-{n}"] = (pl.Base.x, pl.Base.y, pl.Base.z)
        pts[f"FLR-{n}.hole"] = ((B.XB1 + 10.0) if n[0] == "F" else (B.XB0 - 10.0), side * w["cable_y"], w["hole_z"])
    pts["hub"] = (g["hub"]["x"], g["hub"]["y"], B.Z_FLOOR + B.ST + g["hub"]["standoff"] + 6.0)
    # CP-V3a (D-042): the e-stop's contact block under the deck, RESET's terminals behind the rear wall, the relay
    # sockets' tops
    es, rs = e["estop"], e["reset"]
    pts["ESTOP"] = (es["x"], es["y"], B.Z_TOP - es["ring_t"] - es["block"][2])
    pts["RESET"] = (B.XB0 + B.ST + rs["depth"], rs["y"], rs["z"])
    for k, r in e["relays"].items():
        pts[k] = (r["x"], r["y"], B.Z_FLOOR + B.ST + r["size"][2])
    lay = (ROOT / "product" / "rover" / "pcb" / "layout.py").read_text(encoding="utf-8")
    for n, x, y in re.findall(r'"(J1[3-8])": \((-?[\d.]+), (-?[\d.]+), ', lay):
        pts[f"brain.{n}"] = (e["carrier"]["x"] + float(x), float(y), pts["brain"][2])
    return pts


def legs(tag):
    """Inside cables: the places each runs past, in order."""
    c = CABLES[tag]
    first = c["cores"][0]["to"].split(".")[0]
    if tag == "BAT":
        return ["pack_motor", "switch_motor", "K1", "J1"]        # CP-V3a: K1 in the + lead
    if tag == "ESTOP":
        return ["ESTOP", "K2", "K1"]
    if tag == "RESET":
        return ["RESET", "K2"]
    if tag == "RELAY-GND":
        return ["K1", "J28"]
    if tag == "CTRL":
        return ["pack_control", "switch_control", "brain_rear"]
    if tag == "LINK":
        return ["J18", "brain"]
    if tag.startswith("BEC"):
        return ["BEC", first]
    if tag == "ANG-DIFF":
        return ["ANG-DIFF", first]
    if tag == "IMU" or tag.startswith("LAS-"):                # CP-V2b: up the wall or bracket to the brain carrier
        return [tag, "brain." + c["cores"][0]["to"].split(".")[1]]
    if tag in ("FLR-BUS", "FLR-5V"):                          # CP-N6: hub to the brain carrier
        return ["hub", "brain." + c["cores"][0]["to"].split(".")[1]]
    if tag.startswith("FLR-"):                                # floor sensor, through the end wall, to the hub
        return [tag, tag + ".hole", "hub"]
    return [first, "MDD3A" + tag[-1]]                        # PWR-MDn, SIG-MDn


def manhattan(a, b):
    return sum(abs(x - y) for x, y in zip(a, b))


def inside_cut(mm):
    return int(math.ceil((mm * R_["cut_factor"] + 2 * R_["inside_end_mm"]) / 10.0) * 10)


def inside_lengths():
    """{tag: cut mm} for the board cables, and {tag: {end: cut mm}} for the plug tails (a core group per connector)."""
    P = inside_points()
    board = {t: inside_cut(sum(manhattan(P[a], P[b]) for a, b in zip(legs(t), legs(t)[1:])))
             for t, c in CABLES.items() if not c["plug"]}
    tails = {}
    for t, c in CABLES.items():
        if not c["plug"]:
            continue
        q = PLUGS[t]["site"]
        p0 = (q["x_mm"][0], sum(q["y_mm"]) / 2, sum(q["z_mm"]) / 2)
        for w in c["cores"]:
            end = w["to"].split(".")[0]
            mm = 60 if end == "capped" else inside_cut(40.0 + manhattan(p0, P[end]))   # 40: the tail turns round
            tails.setdefault(t, {})[end] = mm
    return board, tails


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


def spans(ch):
    return [((n1, g1, p1), (n2, g2, p2)) for (n1, g1, p1), (n2, g2, p2) in zip(ch, ch[1:])]


def worker(args):
    """One pose: {(tag, span): (gap, where, own, own where, length)}. Meshes come from the parent's pickle."""
    pose, f = args
    global _MESH
    if "_MESH" not in globals():
        import pickle
        _MESH = pickle.load(open(f, "rb"))
    items, ext = _MESH
    phi, kn, be, sg = pose
    M = pose_mats(phi, kn, be, sg)
    segs = [(tag, a, b, tp(M, a[1], a[2]), tp(M, b[1], b[2])) for tag, ch in chains().items() for a, b in spans(ch)]
    lo = np.min([np.minimum(x[3], x[4]) for x in segs], axis=0) - 12
    hi = np.max([np.maximum(x[3], x[4]) for x in segs], axis=0) + 12
    T, G, N = [], [], []
    for g, n, P, Fc in items:
        Q = (np.c_[P, np.ones(len(P))] @ M[g].T)[:, :3]
        if (Q.max(axis=0) < lo).any() or (Q.min(axis=0) > hi).any():
            continue
        T.append(Q[Fc])
        G += [g] * len(Fc)
        N += [n] * len(Fc)
    for g, n, P, Fc in ext[(phi, kn, be)]:
        T.append(P[Fc])
        G += [g] * len(Fc)
        N += [n] * len(Fc)
    T, G, N = np.concatenate(T), np.array(G), np.array(N)
    W = np.array([wheel(x) for x in N])
    HOPP = np.isin(N, HOP_OK)
    tl, th = T.min(axis=1), T.max(axis=1)
    out = {}
    for tag, (n1, ga, _), (n2, gb, _), a, b in segs:
        r, L = cable_d(tag) / 2, float(np.linalg.norm(b - a))
        gap, w, own_min, ow = 1e9, None, 1e9, None
        reach = r + 8.0
        m = np.all(th >= np.minimum(a, b) - reach, axis=1) & np.all(tl <= np.maximum(a, b) + reach, axis=1)
        if n1 == "P":                                         # the cable leaves its own plug
            m &= ~np.isin(N, ("inline_plugs_L", "plug_bracket_L"))
        if m.any():
            Tm, Gm, Nm, Wm, Hm = T[m], G[m], N[m], W[m], HOPP[m]
            n = max(2, int(math.ceil(L / STEP)) + 1)
            for j in range(n):
                f2 = j / (n - 1)
                p = a + (b - a) * f2
                d = closest_on_tris(p, Tm[:, 0], Tm[:, 1], Tm[:, 2]) - r
                if ga == gb:
                    own = Gm == ga
                else:
                    own = ((Gm == ga) & (f2 * L < OWN_SKIP)) | ((Gm == gb) & ((1 - f2) * L < OWN_SKIP))
                if n1 in ("X", "h0", "f0"):
                    own = own | Hm
                fo = ~own | Wm
                if fo.any():
                    k = int(np.argmin(np.where(fo, d, 1e9)))
                    if d[k] < gap:
                        gap, w = float(d[k]), {"part": str(Nm[k]), "group": str(Gm[k]), "pose": list(pose),
                                               "at": [round(float(x), 1) for x in p]}
                o2 = own & ~Wm
                if o2.any():
                    k = int(np.argmin(np.where(o2, d, 1e9)))
                    if d[k] < own_min:
                        own_min, ow = float(d[k]), {"part": str(Nm[k]), "pose": list(pose),
                                                    "at": [round(float(x), 1) for x in p]}
        out[(tag, n1, n2)] = (gap, w, own_min, ow, L)
    return out


def main():
    import pickle
    import tempfile
    t0 = time.time()
    sides = B.left_side()
    items = [("B", k, *t) for k, v in B.body_parts().items() if not k.endswith("_Rt") and (t := tess(v)) is not None]
    items += [(g, k, *t) for g, d in zip(("R", "F", "G", "KR", "KF"), sides) for k, v in d.items()
              if (t := tess(v)) is not None]
    lim_r, lim_up, lim_dn = B.P["diff_stop_deg"], B.P["bogie_stop_deg"], B.P["bogie_stop_down_deg"]
    betas = [-lim_up, -40.0, -20.0, 0.0, 12.0, 24.0, 32.0, lim_dn]
    if "--quick" in sys.argv:
        betas = [-lim_up, 0.0, lim_dn]
    ext, poses = {}, []
    for phi in (-lim_r, 0.0, lim_r):
        for kn in (B.KNEE_LO, 0.0, B.KNEE_HI):
            for be in betas:
                _, _, _, _, _, act, dmp, _, _ = B.pose_side({}, {}, {}, {}, {}, phi=phi, knee=kn, beta=be)
                ext[(phi, kn, be)] = [(g, n, *tess(x)) for g, n, x in
                                      (("A", "actuator", act["actuator"]), ("AR", "actuator_rod", act["actuator_rod"]),
                                       ("D", "damper", dmp["damper"]), ("DR", "damper_rod", dmp["damper_rod"]))]
                poses += [(phi, kn, be, sg) for sg in (-60.0, 0.0, 60.0)]
    tmp = Path(tempfile.mkdtemp(dir=os.environ.get("ROVER2_TMP"))) / "mesh.pkl"
    pickle.dump((items, ext), open(tmp, "wb"))
    print("meshes", len(items), "poses", len(poses), round(time.time() - t0), "s", flush=True)
    res = {}
    for i, pose in enumerate(poses):
        for key, (gap, w, own, ow, L) in worker((pose, str(tmp))).items():
            rr = res.setdefault(key, {"gap": 1e9, "w": None, "own": 1e9, "ow": None, "len": [1e9, -1e9]})
            if gap < rr["gap"]:
                rr["gap"], rr["w"] = gap, w
            if own < rr["own"]:
                rr["own"], rr["ow"] = own, ow
            rr["len"] = [min(rr["len"][0], L), max(rr["len"][1], L)]
        if (i + 1) % 24 == 0:
            print("pose", i + 1, round(time.time() - t0), "s", flush=True)
    tmp.unlink()
    tmp.parent.rmdir()

    loops, cab, rows, CH = R_["loop_mm"], {}, [], chains()
    for tag, ch in CH.items():
        tot, hop, joints = [0.0, 0.0], {}, []
        for a, b in spans(ch):
            rr = res[(tag, a[0], b[0])]
            tot = [tot[k] + rr["len"][k] for k in (0, 1)]
            if a[1] != b[1]:
                joints.append(JOINT[frozenset((a[1], b[1]))])
                hop[f"{a[0]}-{b[0]}"] = round(rr["len"][1] - rr["len"][0], 1)
            ok = rr["gap"] >= CLEAR and rr["own"] >= -0.5
            rows.append({"cable": tag, "span": f"{a[0]}-{b[0]}", "groups": [a[1], b[1]], "len_mm": [round(x, 1) for x in rr["len"]],
                         "min_gap_mm": round(rr["gap"], 2) if rr["gap"] < 1e8 else None, "where": rr["w"],
                         "own_min_mm": round(rr["own"], 2) if rr["own"] < 1e8 else None, "own_where": rr["ow"], "ok": ok})
        loop = sum(loops[j] for j in joints)
        gaps = [r["min_gap_mm"] for r in rows if r["cable"] == tag and r["min_gap_mm"] is not None]
        cab[tag] = {"stretched_mm": round(tot[1], 1), "shortest_pose_mm": round(tot[0], 1), "joints": joints, "loop_mm": loop,
                    "loop_take_up_mm": hop, "loops_cover_take_up": sum(hop.values()) <= loop + 0.1 * tot[1],
                    "cut_mm": int(math.ceil((tot[1] * R_["cut_factor"] + loop) / 10.0) * 10), "min_gap_mm": min(gaps)}
    for tag, twin in MIRROR.items():
        cab[tag] = dict(cab[twin], mirror_of=twin)
    board, tails = inside_lengths()
    bad = [f"{r['cable']} {r['span']}" for r in rows if not r["ok"]]
    out = {"_label": f"Calculated (CP-H3): Explorer 6 cable routes over {len(poses)} poses (left side; right = mirror)",
           "rules": {k: {"value": v, "source": s} for k, (v, s) in RULES.items()},
           "bogie_stops_deg": [-lim_up, lim_dn], "poses": len(poses),
           "clips": {t: [{"clip": n, "group": g, "xyz": [round(c, 1) for c in p]} for n, g, p in ch] for t, ch in CH.items()},
           "spans": rows, "cables": cab, "board_cables_cut_mm": board, "tails_cut_mm": tails,
           "min_gap_mm": min(c["min_gap_mm"] for c in cab.values()), "failing_spans": bad, "ok": not bad}
    OUT.write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    print("spans", len(rows), "failing", bad, "min gap", out["min_gap_mm"], round(time.time() - t0), "s")
    for r in rows:
        if not r["ok"]:
            print(r["cable"], r["span"], r["min_gap_mm"], r["where"], r["own_min_mm"], r["own_where"])
    for tag, c in cab.items():
        if "mirror_of" not in c:
            print(tag, c["stretched_mm"], c["cut_mm"], c["min_gap_mm"], c["joints"], c["loop_take_up_mm"], c["loops_cover_take_up"])
    print(board, tails)


if __name__ == "__main__":
    main()
