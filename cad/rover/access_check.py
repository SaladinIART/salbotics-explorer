"""Explorer 6 screw access in the build order (CP-E3).

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/access_check.py
Reads out/rover2.FCStd (the rover at rest) and datums.STEPS; writes out/rover2_access.json. Run datums.py after it.

For each screw (left side; the right is its mirror) a straight key envelope, 6 mm across (a 2.5 mm key or a 5.5 mm nut
driver with room for the hand), runs 60 mm along the screw axis from its head. It is checked against every part fitted
in an earlier step (plus the same-step parts named in `also`), and against the finished robot. The clear length is the
distance to the first part it meets.
"""
from __future__ import annotations

import json
import re
import math
import sys
from pathlib import Path

import FreeCAD as App
import Part

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build_rover2 as B  # noqa: E402
import datums as D  # noqa: E402

V = App.Vector
KEY_R, KEY_L, NEED = 3.0, 60.0, 25.0      # Design: envelope radius and length; a short L-key needs 25 mm straight


def screws():
    s = []

    def add(joint, name, p, d, also=(), alts=None):
        s.append({"joint": joint, "screw": name, "p": p, "d": d, "also": list(also), "alts": alts or []})

    for bx, bz in B.BLOCK_PTS:                                # CP-P1b: countersunk from outside the wall
        add("J01", f"block screw x{bx:+.0f} z{bz:+.0f}", (bx, B.HW_B, B.Z_ROCK + bz), (0, 1, 0))
    for x in B.BLOCK_FLOOR_X:                                 # CP-P1d: the post's floor and lip screws
        add("J01", f"post floor screw x{x:+.0f}", (x, B.BLOCK_SCREW_Y, B.Z_FLOOR), (0, 0, -1))
    for x in B.BLOCK_LIP_X:
        add("J01", f"post lip screw x{x:+.0f}", (x, B.BLOCK_SCREW_Y, B.Z_TOP), (0, 0, 1))
    for sy in (1, -1):                                        # the two pinch bolts, from inside the tray
        for k in (-1, 1):
            add("J02", f"pinch bolt {'L' if sy > 0 else 'R'}{k:+d}",
                (-B.BLOCK["x"] / 2 - 4.8, sy * (B.Y_BLOCK + B.BLOCK["y"] / 2 + k * B.PIV["pinch_dy"]),
                 B.Z_ROCK + B.PIV["pinch_z"]), (-1, 0, 0))
    for nm, y, hub in (("J03", B.Y_ROCK + 2 * B.AT, "rocker"), ("J04", B.Y_FRONT + 2 * B.AT, "front")):
        for (x, z, _d), a in zip(B.ring_holes(hub, 0.0), B.RING_ANG[hub]):
            add(nm, f"hub ring screw {a} deg", (x, y, z), (0, 1, 0))
    for a in (30, 150, 270):
        r = math.radians(a)
        add("J05", f"doubler screw {a} deg", (B.X_BOG + 14.0 * math.cos(r), B.Y_BOGIE + 2 * B.AT,
                                              B.Z_BOG + 14.0 * math.sin(r)), (0, 1, 0))
    for c, y in (("R", B.Y_ROCK + 2 * B.AT), ("M", B.Y_BOGIE + 2 * B.AT), ("F", B.Y_BOGIE + 2 * B.AT)):
        for dx in (-B.HEAD_BOLT_DX, B.HEAD_BOLT_DX):
            for z in B.HEAD_ROWS(c):                          # CP-M3b: two rows
                add("J06" if c == "R" else "J07", f"head {c} screw x{dx:+.0f} z{z:.0f}", (B.X_AX[c] + dx, y, z), (0, 1, 0))
    zc = B.Z_AX + B.MOT["shaft_offset"]
    for c in ("R", "M", "F"):
        for i in range(6):
            a = math.radians(30 + 60 * i)
            add("J10", f"motor {c} face screw {30 + 60 * i} deg",
                (B.X_AX[c] + 15.5 * math.cos(a), B.Y_DROP + B.AT, zc + 15.5 * math.sin(a)), (0, 1, 0))
    zp = B.Z_SPLATE + B.AT
    for c, sg in (("R", 1), ("F", -1)):
        kx = B.X_AX[c]
        for sx in (-1, 1):
            for sy in (-1, 1):
                add("J13", f"servo plate {c} screw x{sx * 18:+.0f} y{sy * 16:+.0f}",
                    (kx + sx * B.HD["so_x"], B.Y_W + sy * B.HD["so_y"], zp), (0, 0, 1), also=[f"servo_{c}"])
        cx = kx + sg * B.SRV["spline_off"]
        for sx in (-1, 1):
            for sy in (-1, 1):
                add("J13", f"servo {c} ear screw x{sx * 24.75:+.1f} y{sy * 5:+.0f}",
                    (cx + sx * B.SRV["ear_hole_pitch"] / 2, B.Y_W + sy * B.SRV["ear_hole_dy"] / 2, zp + B.SRV["ear_t"]),
                    (0, 0, 1))
    for nm, pt, y_in, y_out in (("rear knee pin", B.A_PT, B.KP["rear_y0"], B.KP["y_end"]),
                                ("front knee pin", B.K_PT, B.KP["front_y0"], B.KP["y_end"]),
                                ("damper top pin", B.PA_PT, B.Y_FRONT - 1.5, B.Y_BAND_C + B.DMP["body_d"] / 2 + 1.0)):
        add("J14" if "knee" in nm else "J15", nm, (pt[0], y_out, pt[1]), (0, 1, 0),
            alts=[((pt[0], y_in, pt[1]), (0, -1, 0))])
    for x in B.LIP_X:
        add("J20", f"deck screw x{x:.0f}", (x, B.LIP_Y, B.Z_TOP + B.ST), (0, 0, 1))
    zf = B.Z_FLOOR + B.ST
    E = B.P["elec"]
    for x, y in [(E["drive"]["x"] + sx * 80, sy * 40) for sx in (-1, 1) for sy in (-1, 1)]:
        add("J24", f"drive board screw x{x:.0f} y{y:+.0f}", (x, y, zf + 8 + 1.6), (0, 0, 1))
    for x in E["shelf"]["leg_x"]:
        for sy in (-1, 1):
            add("J25", f"shelf screw x{x:.0f} y{sy * 60:+.0f}", (x, sy * 60.0, zf + 35 + 2), (0, 0, 1),
                also=["standoffs_brain", "brain"])
    for x, y in [(65 + sx * 70, sy * 40) for sx in (-1, 1) for sy in (-1, 1)]:
        add("J25", f"carrier screw x{x:.0f} y{y:+.0f}", (x, y, zf + 35 + 2 + 10 + 1.6), (0, 0, 1))
    y_mdd = B.HW_B - B.ST - E["mdd3a"]["standoff"] - E["mdd3a"]["t"]
    for x0 in E["mdd3a"]["x"]:
        for hx in (-1, 1):
            for hz in (-1, 1):
                add("J26", f"driver x{x0:.0f} screw {hx:+d}{hz:+d}",
                    (x0 + hx * 18.29, y_mdd, E["mdd3a"]["z"] + hz * 21.59), (0, -1, 0))
    for sy in (1, -1):
        add("J21", f"hatch thumb screw y{sy * 54:+.0f}", (-101.5, sy * 54.0, B.Z_TOP + B.ST + 2.0), (0, 0, 1))
    return s


def own(joint):
    return set(next(j for j in D.JOINTS if j["id"] == joint)["parts"])


def clear_len(p, d, obst):
    """Distance from p along d to the first obstacle met by the key envelope (KEY_L if none), and which part."""
    p, d = V(*p), V(*d)
    env = Part.makeCylinder(KEY_R, KEY_L, p + d * 0.3, d)
    bb = env.BoundBox
    hits = [(n, s) for n, s in obst if s.BoundBox.intersect(bb) and env.common(s).Volume > 0.05]
    if not hits:
        return KEY_L, None
    best, who = KEY_L, None
    for n, s in hits:
        lo, hi = 0.0, KEY_L
        for _ in range(9):
            mid = (lo + hi) / 2
            if Part.makeCylinder(KEY_R, max(mid, 0.1), p + d * 0.3, d).common(s).Volume > 0.05:
                hi = mid
            else:
                lo = mid
        if lo < best:
            best, who = lo, n
    return round(best, 1), who


def main():
    doc = App.openDocument(str(OUT_FC))
    step_of = {p: s for s, _, ps, _ in D.STEPS for p in ps}
    objs = [(o.Name, D.base(o.Name), o.Shape) for o in doc.Objects if hasattr(o, "Shape") and not o.Shape.isNull()]
    rows = []
    for sc in screws():
        mine = own(sc["joint"])
        st = max(step_of[p] for p in mine if p in step_of)
        oth = [(n, b, s) for n, b, s in objs if b not in mine and f"_{sc['joint']}" not in n]   # not its own fasteners
        fit = [(n, s) for n, b, s in oth if step_of.get(b, 99) < st or b in sc["also"]]
        serv = [(n, s) for n, b, s in oth]
        best = None
        for p, d in [(sc["p"], sc["d"])] + sc["alts"]:
            cf, wf = clear_len(p, d, fit)
            if best is None or cf > best[0]:
                best = (cf, wf, p, d)
        cf, wf, p, d = best
        cs, ws = clear_len(p, d, serv)
        rows.append({"joint": sc["joint"], "screw": sc["screw"], "step": st, "from": "+y" if d == (0, 1, 0) else
                     "-y" if d == (0, -1, 0) else "-x" if d == (-1, 0, 0) else "+z", "clear_at_fit_mm": cf, "blocked_at_fit_by": wf,
                     "ok_at_fit": cf >= NEED, "clear_in_service_mm": cs, "blocked_in_service_by": ws,
                     "ok_in_service": cs >= NEED})
        print(rows[-1]["joint"], rows[-1]["screw"], cf, wf, "|", cs, ws)
    frows = fastener_access(objs, step_of)
    (HERE / "out" / "rover2_access.json").write_text(json.dumps({"key": {"r": KEY_R, "l": KEY_L, "need": NEED},
                                                                 "screws": rows, "fasteners": frows}, indent=1),
                                                     encoding="utf-8")


SPANNER = {3: 5.5, 4: 7.0, 8: 13.0}


def fastener_access(objs, step_of):
    """CP-E4: every drawn screw (left side and body) gets the straight key check from its head, and every nut a
    nut-driver check (a socket 1.5 x across flats wide, 20 mm along the axis from the nut), against the parts fitted
    before its step (not its own joint's parts or fasteners). Bench sub-assemblies (datums.BENCH): the parts on
    the bench with it."""
    chk = json.loads((HERE / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
    out = []
    for r in chk["fasteners"]["rows"]:
        if r.get("side") == "Rt" or not r["item"].startswith("ISO") or r["end"] in ("dowel", "clip"):
            continue
        if r["item"].startswith(("ISO 4032", "ISO 10511")) or r["stack_mm"] is None:
            continue
        mine = set(r["own"])
        st = max([step_of.get(p, 0) for p in mine] + [1])
        oth = [(n, b, s) for n, b, s in objs if b not in mine and f"_{r['joint']}" not in n]
        bench = next((sub for j, w, sub, _why in D.BENCH if r["joint"] == j and r["what"] == w), None)
        fit = [(n, s) for n, b, s in oth if (b in bench if bench else step_of.get(b, 99) < st)]
        d = tuple(r["axis"])
        p = tuple(r["head_p"][i] - d[i] * 4.0 for i in range(3))   # past the head
        back = tuple(-x for x in d)
        cf, wf = clear_len(p, back, fit)
        row = {"joint": r["joint"], "what": r["what"], "item": r["item"], "step": "bench" if bench else st,
               "key_clear_mm": cf,
               "key_blocked_by": wf, "key_ok": cf >= NEED}
        if r["nut"]:
            size = int(re.search(r"M(\d+)", r["item"]).group(1))
            pn = V(*r["head_p"]) + V(*d) * (r["stack_mm"] + 1.0)          # short nut driver socket, 20 mm, along the axis
            sock = Part.makeCylinder(0.75 * SPANNER[size], 20.0, pn, V(*d))
            hit = [n for n, s in fit if s.BoundBox.intersect(sock.BoundBox) and sock.common(s).Volume > 0.05]
            row.update({"nut_driver_ok": not hit, "nut_driver_blocked_by": hit[:3]})
        out.append(row)
        print("F", row)
    return out


OUT_FC = HERE / "out" / "rover2.FCStd"

if __name__ == "__main__":
    main()
