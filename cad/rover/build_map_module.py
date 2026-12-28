"""Explorer 6 map pack (CP-L7, D-049): the optional lidar module on the deck's front sensor holes.

    "C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/build_map_module.py
Uses build_rover2.py's parts and poses and changes nothing of them. Writes cad/rover/out/:
    map_module_checks.json             fit, clash over the whole travel, view all round, mass, tipping, stiffness
    map_module.FCStd / .step           the module on its own; map_module_<part>.stl to print (not in git)

Parts: a base with two ears (4 x M3 into the deck's holes x 140 / 160, y +/-60), a housing with the lidar on its roof, and two nut
strips under the deck. Printed PETG: a metal box would shut in the Wi-Fi board's antenna. The housing is screwed to the base from
below, so nothing inside is reached while the module is on the robot. The cable leaves at the back, straight into the cable window.
"""
import json
import math
import subprocess
import sys
from pathlib import Path

import FreeCAD as App
import MeshPart
import Part

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_rover2 as B  # noqa: E402

OUT = Path(__file__).resolve().parent / "out"
V = App.Vector
box, cyl = B.box, B.cyl
DECK = B.Z_TOP + B.DKT                                       # deck's upper face
SHEET = "Supplier-published (LDROBOT STL-19P datasheet V1.0, section 5, +/-0.2 mm)"
LID = {"body": 38.59, "h": 35.0, "beam_below_top": 7.8, "window": (-4.0, 6.0), "dome_d": 35.29, "dome_h": 12.8,
       "ears": [(23.4, -8.525), (-23.4, -8.525), (0.0, 23.395)], "ear_hole_d": 2.5, "mass_g": 45.0}
AT = (150.0, 0.0, 320.0)                                     # the beam, as sim/e6_lidar.py MOUNT (Design)
T_BASE, T_ROOF, WALL = 3.0, 3.0, 2.4                         # Design: printed
X0, X1, Y0, Y1 = 130.5, 179.0, -38.0, 32.0                   # housing outside; 2.5 mm clear of the cable window (x 88 to 128)
Z_BASE = DECK + T_BASE
Z_ROOF = AT[2] - (LID["h"] - LID["beam_below_top"])           # the lidar stands on it
EAR_X, EAR_Y, HOLES = (133.0, 167.0), 67.0, [(x, sy * 60.0) for x in (140.0, 160.0) for sy in (1, -1)]
PETG = (1.27e-3, "Supplier-published: PETG 1.27 g/cm3")      # g/mm3, drawn volume taken as solid
E_PETG = (2000.0, "Assumption: printed PETG, MPa")
BOARD = {"x": 30.0, "y": 56.0, "z0": 6.0, "h": 14.0, "mass_g": 25.0}   # perfboard with Wi-Fi board, regulator, capacitor (Assumption)
SMALL_G = {"cable and plug": 25.0, "screws, nuts, inserts": 14.0}        # Assumption
T_STRIP = 6.0                                                # Design
CLEAR = 3.0                                                  # Design: as rover2's clear_min_mm


def cut(s, tools):
    return s.cut(Part.makeCompound(tools))


def corners():
    d = WALL + 2.6
    return [(x, y) for x in (X0 + d, X1 - d) for y in (Y0 + d, Y1 - d)]


def base():
    s = box(X0, Y0, DECK, X1 - X0, Y1 - Y0, T_BASE).fuse(box(EAR_X[0], -EAR_Y, DECK, EAR_X[1] - EAR_X[0], 2 * EAR_Y, T_BASE)).removeSplitter()
    cx, cy = (X0 + X1) / 2, (Y0 + Y1) / 2
    posts = [(cx + sx * (BOARD["x"] / 2 - 3), cy + sy * (BOARD["y"] / 2 - 3)) for sx in (1, -1) for sy in (1, -1)]
    s = s.fuse([cyl((x, y, Z_BASE), (0, 0, 1), 3.0, BOARD["z0"]) for x, y in posts]).removeSplitter()
    t = [cyl((x, y, DECK - 1), (0, 0, 1), 1.7, 6) for x, y in HOLES]
    t += [cyl((x, y, DECK - 1), (0, 0, 1), 1.7, 6) for x, y in corners()]
    t += [Part.makeCone(3.2, 1.6, 1.7, V(x, y, DECK)) for x, y in corners()]         # countersunk from below: flat on the deck
    t += [cyl((x, y, Z_BASE), (0, 0, 1), 1.1, BOARD["z0"] + 1) for x, y in posts]
    return cut(s, t)


def housing():
    h = Z_ROOF - Z_BASE
    s = box(X0, Y0, Z_BASE, X1 - X0, Y1 - Y0, h)
    s = s.cut(box(X0 + WALL, Y0 + WALL, Z_BASE - 1, X1 - X0 - 2 * WALL, Y1 - Y0 - 2 * WALL, h - T_ROOF + 1))
    room = box(X0, Y0, Z_BASE, X1 - X0, Y1 - Y0, h)
    s = s.fuse([cyl((x, y, Z_BASE), (0, 0, 1), 4.0, 10.0).common(room) for x, y in corners()]).removeSplitter()   # insert bosses
    # the roof reaches 9 mm back over the lidar's rear ear, 40 mm above the window, on a 45 deg rib that prints without support
    ex, ey = AT[0] + LID["ears"][1][0], AT[1] + LID["ears"][1][1]
    lug = box(ex - 4.6, ey - 5, Z_ROOF - T_ROOF, X0 - ex + 4.6 + 1, 10, T_ROOF)
    rib = Part.Face(Part.makePolygon([V(X0 + 0.5, ey - 5, Z_ROOF - T_ROOF), V(ex - 4.6, ey - 5, Z_ROOF - T_ROOF),
                                      V(X0 + 0.5, ey - 5, Z_ROOF - T_ROOF - (X0 + 0.5 - ex + 4.6)), V(X0 + 0.5, ey - 5, Z_ROOF - T_ROOF)])).extrude(V(0, 1.6, 0))
    s = s.fuse([lug, rib, rib.translated(V(0, 8.4, 0))]).removeSplitter()
    t = [cyl((AT[0] + x, AT[1] + y, Z_ROOF - T_ROOF - 1), (0, 0, 1), 1.2, T_ROOF + 2) for x, y in LID["ears"]]     # M2
    t += [cyl((x, y, Z_BASE - 1), (0, 0, 1), 2.1, 7.0) for x, y in corners()]                                    # M3 heat-set inserts
    t += [box(AT[0] - 6, -34.5, Z_ROOF - T_ROOF - 1, 12, 7, T_ROOF + 2)]                                          # the lidar's cable, right side
    t += [cyl((X0 - 1, 0, Z_BASE + 5), (1, 0, 0), 4.0, WALL + 2)]                                                 # power cable, to the window
    t += [box(146, Y1 - WALL - 1, Z_BASE + 5, 18, WALL + 2, 10)]                                                  # USB-C of the Wi-Fi board, left
    t += [box(x, y - 1, Z_BASE + 22, 2, WALL + 2, 12) for x in range(140, 172, 5) for y in (Y0, Y1 - WALL)]       # air
    return cut(s, t)


def nut_strip(sy):
    """1.6 mm under the deck, then pockets for self-locking nuts (ISO 10511 M3, at most 4.0 high), as everywhere on the robot (CP-L8)."""
    s = box(133, sy * 60 - 6, B.Z_TOP - T_STRIP, 34, 12, T_STRIP)
    hexa = lambda x: Part.Face(Part.makePolygon([V(x + 3.25 * math.cos(a), sy * 60 + 3.25 * math.sin(a), B.Z_TOP - T_STRIP - 1)
                                                 for a in (k * math.pi / 3 for k in range(7))])).extrude(V(0, 0, T_STRIP - 1.6 + 1))
    return cut(s, [cyl((x, sy * 60, B.Z_TOP - T_STRIP - 1), (0, 0, 1), 1.7, T_STRIP + 2) for x in (140, 160)] + [hexa(x) for x in (140, 160)])


def lidar():
    x, y, r = AT[0], AT[1], LID["body"] / 2
    s = box(x - r, y - r, Z_ROOF, 2 * r, 2 * r, LID["h"] - LID["dome_h"])
    s = s.fuse([cyl((x + a, y + b, Z_ROOF), (0, 0, 1), 3.6, 3.0) for a, b in LID["ears"]]
               + [cyl((x, y, Z_ROOF), (0, 0, 1), LID["dome_d"] / 2, LID["h"])]).removeSplitter()
    return cut(s, [cyl((x + a, y + b, Z_ROOF - 1), (0, 0, 1), LID["ear_hole_d"] / 2, 9) for a, b in LID["ears"]])


def parts():
    cx, cy = (X0 + X1) / 2, (Y0 + Y1) / 2
    z = Z_BASE + BOARD["z0"]
    p = {"base": base(), "housing": housing(), "nut_strip_L": nut_strip(1), "nut_strip_Rt": nut_strip(-1), "lidar": lidar(),
         "electronics": box(cx - BOARD["x"] / 2, cy - BOARD["y"] / 2, z, BOARD["x"], BOARD["y"], BOARD["h"]),
         "screws": Part.makeCompound([cyl((x, y, Z_BASE), (0, 0, 1), 2.75, 3.0).fuse(cyl((x, y, Z_BASE + 0.5 - 12), (0, 0, 1), 1.5, 12))
                                      for x, y in HOLES])}
    return p


MASS_BY = {"base": None, "housing": None, "nut_strip_L": None, "nut_strip_Rt": None, "lidar": LID["mass_g"], "electronics": BOARD["mass_g"]}


PHIS = (-20.0, -10.0, 0.0, 10.0, 20.0)
FAR = 60.0                                                   # mm: nothing further away than this is measured
KERB_BOGIE = -25.0                                           # Simulated: the 150 mm kerb turns the bogies 25 deg nose up at most


def poses(phi):
    """rover2's own sweep for one rocker angle, and the kerb's bogie angle: (pose, moving parts of the left side, differential). The right
    side is the mirror, with the other rocker angle."""
    sides, d = B.left_side(), B.diff_parts(phi)[0]
    for knee in (B.KNEE_LO, 0.0, B.KNEE_HI):
        for beta in (-B.P["bogie_stop_deg"], -45.0, -35.0, KERB_BOGIE, 0.0, 35.0, B.P["bogie_stop_down_deg"]):
            for sig in (-B.P["steer_lock_deg"], 0.0, B.P["steer_lock_deg"]):
                g = B.pose_side(*sides, phi=phi, knee=knee, beta=beta, sig=sig)[:7]
                yield (phi, round(knee, 1), beta, sig), {k: v for q in g for k, v in q.items()}, d


def level_stance():
    """All wheels on level ground, body low, at drive height and high, steering straight and at both ends: deg of a turn in the way."""
    lo, hi = AT[2] + LID["window"][0], AT[2] + LID["window"][1]
    out, sides = {}, B.left_side()
    for knee in (B.KNEE_LO, 0.0, B.KNEE_HI):
        phi, beta = 0.0, B.flat_pose(knee)[0] + knee          # as rover2's knee_pose_parts: the bogies stay level
        seen, top = set(), 0.0
        for sig in (-B.P["steer_lock_deg"], 0.0, B.P["steer_lock_deg"]):
            for q in B.pose_side(*sides, phi=phi, knee=knee, beta=beta, sig=sig)[:7]:
                for v in q.values():
                    seen |= shadow(v, lo, hi)
                    top = max(top, v.BoundBox.ZMax)
        out[f"{knee:.1f}"] = {"rocker_deg": round(phi, 1), "bogie_deg": round(beta, 1), "blocked_deg": len(seen), "highest_part_mm": round(top, 1)}
    return out


def reach(s, z0, z1):
    """How far a shape reaches at the beam's height: (x lowest, x highest, |y| highest), or None."""
    bb = s.BoundBox
    if bb.ZMax <= z0 or bb.ZMin >= z1:
        return None
    q = s.common(box(bb.XMin - 1, bb.YMin - 1, z0, bb.XLength + 2, bb.YLength + 2, z1 - z0))
    return (q.BoundBox.XMin, q.BoundBox.XMax, max(-q.BoundBox.YMin, q.BoundBox.YMax)) if q.Faces else None


def travel(phi):
    """The module against everything that moves, at one rocker angle: clashes, the nearest part, and what stands in the lidar's view."""
    env = Part.makeCompound(list(parts().values()))
    lo, hi = AT[2] + LID["window"][0], AT[2] + LID["window"][1]
    r = {"poses": 0, "clashes": [], "near": FAR, "views": [], "reach": []}
    for pose, side, diff in poses(phi):
        r["poses"] += 1
        left, both = set(), set()
        for k, q in {**side, **diff}.items():
            w = App.BoundBox(q.BoundBox)
            w.enlarge(r["near"])
            if w.intersect(env.BoundBox):
                d = env.distToShape(q)[0]
                r["near"] = min(r["near"], d)
                if d < 1e-6:
                    r["clashes"].append([k, *pose])
            (both if k in diff else left).update(shadow(q, lo, hi))
            r["reach"] += [e for e in [reach(q, lo, hi)] if e]
        r["views"].append([*pose, len(left), len(both), round(max(q.BoundBox.ZMax for k, q in side.items() if not k.startswith(("wheel", "motor"))), 1)])
    return r


def shadow(s, z0, z1):
    """The part of a turn (deg, a set) that a shape covers between two heights, seen from the beam's axis."""
    out, bb = set(), s.BoundBox
    if bb.ZMax <= z0 or bb.ZMin >= z1:
        return out
    piece = s.common(box(bb.XMin - 1, bb.YMin - 1, z0, bb.XLength + 2, bb.YLength + 2, z1 - z0))
    for f in piece.Faces:
        a = [math.degrees(math.atan2(p.y - AT[1], p.x - AT[0])) for p in f.tessellate(1.0)[0]]
        if a:
            ref = a[0]
            rel = [(v - ref + 180) % 360 - 180 for v in a]
            out |= {round(ref + k) % 360 for k in range(math.floor(min(rel)), math.ceil(max(rel)) + 1)}
    return out


def build():
    mod = parts()
    body = B.body_parts()
    env = Part.makeCompound(list(mod.values()))
    ebb = env.BoundBox
    # ---- at rest: against everything on and in the body
    hits, gaps = {}, {}
    for n, s in body.items():
        for m, q in mod.items():
            if q.BoundBox.intersect(s.BoundBox):
                v = q.common(s).Volume
                if v > 0.05:
                    hits[f"{m}/{n}"] = round(v, 2)
        if n != "deck":
            d = round(env.distToShape(s)[0], 1)
            if d < 25:
                gaps[n] = d
    own = {}
    names = list(mod)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            v = mod[a].common(mod[b]).Volume
            if v > 0.05:
                own[f"{a}/{b}"] = round(v, 2)
    win = box(88, -45, DECK - 5, 40, 90, 30)                   # the cable window and the hand's way into it
    x, y, z, r, h = B.EL_INFO["estop_reach"]
    reach = cyl((x, y, z), (0, 0, 1), r, h)
    ox, hy = B._HT["opening_x"], B._HT["opening_hy"]
    lift = box(ox[0], -hy, DECK, ox[1] - ox[0], 2 * hy, 200)
    free = {"cable window (30 mm up)": env.common(win).Volume < 0.01, "e-stop reach": env.common(reach).Volume < 0.01,
            "battery hatch": env.common(lift).Volume < 0.01}
    # ---- moving
    lo, hi = AT[2] + LID["window"][0], AT[2] + LID["window"][1]
    runs = [subprocess.Popen([sys.executable, __file__, "--phi", str(p)], stdout=subprocess.PIPE, text=True) for p in PHIS]
    stand = subprocess.Popen([sys.executable, __file__, "--level"], stdout=subprocess.PIPE, text=True)
    tr = [json.loads(q.communicate()[0].strip().splitlines()[-1]) for q in runs]
    clash, near, n = sum((t["clashes"] for t in tr), []), min(t["near"] for t in tr), sum(t["poses"] for t in tr)
    views = sum((t["views"] for t in tr), [])
    far = sum((t["reach"] for t in tr), [])
    outline = [round(min(e[0] for e in far), 1), round(max(e[1] for e in far), 1), round(max(e[2] for e in far), 1)]
    fixed = sorted(k for k, q in body.items() if shadow(q, lo, hi))
    worst = lambda ok: max((v[4] + v[5] for v in views if ok(v)), default=0)
    by_bogie = {f"{b:.0f}": worst(lambda v, b=b: v[2] == b) for b in sorted({v[2] for v in views})}
    flat = json.loads(stand.communicate()[0].strip().splitlines()[-1])
    level, kerb = max(v["blocked_deg"] for v in flat.values()), worst(lambda v: v[:3] == [0.0, 0.0, KERB_BOGIE])
    # ---- mass, tipping
    mass = {k: round((mod[k].Volume * PETG[0]) if g is None else g, 1) for k, g in MASS_BY.items()}
    add = {**mass, **SMALL_G}
    m = sum(add.values())
    zc = sum(mass[k] * mod[k].BoundBox.Center.z for k in mass) / sum(mass.values())
    chk = json.loads((OUT / "rover2_checks.json").read_text(encoding="utf-8"))["mass"]
    M, z0, x0 = chk["total_g"], chk["com_z_with_allowances_mm"], chk["com_x_with_allowances_mm"]
    z1, x1 = (M * z0 + m * zc) / (M + m), (M * x0 + m * AT[0]) / (M + m)
    ax = B.X_AX

    def tip(z, x):
        a = {"side": math.atan(B.P["track_mm"] / 2 / z), "nose_down": math.atan((ax["F"] - x) / z),
             "nose_up": math.atan((x - ax["R"]) / z)}
        return {k: round(math.degrees(v), 1) for k, v in a.items()}
    # ---- stiffness: the two ears as short beams, the module rocking sideways on them
    L, w = 60.0 - Y1, EAR_X[1] - EAR_X[0]
    k_ear = 3 * E_PETG[0] * (w * T_BASE ** 3 / 12) / L ** 3
    hz = math.sqrt(2 * k_ear * 60.0 ** 2 / (m * 1e-6 * (zc - DECK) ** 2)) / (2 * math.pi)
    g3 = 3 * 9.81 * m / 1000                                  # N, the drop case of rover2
    ear_mpa = (g3 / 2 * L + g3 * (zc - DECK) / 120.0 * L) / (w * T_BASE ** 2 / 6)
    checks = {"beam_where_the_simulator_has_it": abs(mod["lidar"].BoundBox.ZMax - LID["beam_below_top"] - AT[2]) < 0.01,
              "holes_are_the_decks": all(any(abs(a - x) + abs(b - y) < 1e-6 and d == B.M3 for a, b, d in B.DECK_HOLES) for x, y in HOLES),
              "no_clash_at_rest": not hits and not own, "stays_free": all(free.values()), "no_clash_over_travel": not clash and near >= CLEAR,
              "view_all_round_level_and_on_the_kerb": not fixed and level == 0 and kerb == 0, "one_solid_each": all(len(mod[k].Solids) == 1 for k in ("base", "housing", "nut_strip_L"))}
    res = {"_comment": "Generated by cad/rover/build_map_module.py (CP-L7, D-049); do not edit by hand. The base robot's CAD is unchanged.",
           "beam_mm": AT, "roof_z_mm": round(Z_ROOF, 1), "top_z_mm": round(ebb.ZMax, 1), "deck_z_mm": DECK, "screws_xy": HOLES,
           "size_mm": [round(v, 1) for v in (ebb.XLength, ebb.YLength, ebb.ZMax - DECK)], "lidar": {**LID, "label": SHEET},
           "clashes_at_rest": hits, "clashes_inside": own, "gaps_at_rest_mm": gaps, "free": free,
           "travel": {"poses": n, "clashes": clash, "nearest_moving_part_mm": round(near, 1)},
           "view": {"window_z_mm": [lo, hi], "blocked_by_the_body": fixed, "arms_reach_mm": {"x": outline[:2], "y": outline[2], "note": "at the beam's height, over the whole travel"}, "level_ground": flat, "kerb_150_mm_at_drive_height_deg": kerb,
                    "worst_by_bogie_angle_deg": by_bogie, "blocked_with_level_rockers": sorted({(v[1], v[2], v[4]) for v in views if v[0] == 0 and v[3] == 0 and v[4]}),
                    "note": "deg of a turn covered by one side's arm and wheel, all knee and steering angles"},
           "mass_g": {**add, "total": round(m, 1), "label": "Calculated from the drawing; lidar Supplier-published; electronics, cable, screws Assumption"},
           "robot": {"mass_g": [M, round(M + m, 1)], "com_z_mm": [z0, round(z1, 1)], "com_x_mm": [x0, round(x1, 1)],
                     "tips_at_deg": [tip(z0, x0), tip(z1, x1)], "label": "Calculated"},
           "rocking_hz": {"value": round(hz), "label": f"Calculated, ears only; {E_PETG[1]}"}, "ear_stress_at_3_g_mpa": {"value": round(ear_mpa, 1), "label": "Calculated; printed PETG bears about 40 MPa in line with the layers (Assumption)"},
           "checks": checks, "all_ok": all(checks.values())}
    (OUT / "map_module_checks.json").write_text(json.dumps(res, indent=1) + "\n", encoding="utf-8", newline="\n")
    doc = App.newDocument("map_module")
    for k, s in mod.items():
        doc.addObject("Part::Feature", k).Shape = s
    doc.recompute()
    doc.saveAs(str(OUT / "map_module.FCStd"))
    env.exportStep(str(OUT / "map_module.step"))
    for k in ("base", "housing", "nut_strip_L"):
        MeshPart.meshFromShape(Shape=mod[k], LinearDeflection=0.05, AngularDeflection=0.3).write(str(OUT / f"map_module_{k}.stl"))
    return res


if __name__ == "__main__":
    if "--level" in sys.argv:
        print(json.dumps(level_stance()))
        sys.exit()
    if "--phi" in sys.argv:
        print(json.dumps(travel(float(sys.argv[-1]))))
        sys.exit()
    r = build()
    print(json.dumps({k: v for k, v in r.items() if k not in ("lidar", "_comment")}, indent=1))
