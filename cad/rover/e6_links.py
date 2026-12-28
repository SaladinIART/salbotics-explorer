"""Explorer 6 links for the simulators (CP-V9, D-040): each moving link's exact mass, centre of mass and inertia
from the CAD solids at the rest pose, plus the joints, limits and sensor frames. Writes out/rover2_links.json, which
sim/e6_model.py turns into the MuJoCo and URDF models (one robot description for both).

Run with FreeCAD's Python (it builds the rest pose from build_rover2.py, about 10 s):
    "C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/e6_links.py

The KiCad board STEP files it reads (product/rover/pcb/drive.step, carrier.step) are not committed; make them with
    kicad-cli pcb export step --force --no-dnp -o drive.step drive.kicad_pcb   (and carrier), in product/rover/pcb.

Frame: CAD = REP-103: x forward, y left, z up, z = 0 the floor under the wheels; mm and g here, SI in the models.
Links (D-040 grill, 2026-12-06): body (the differential bar's parts and the 597 g not drawn ride on it), per side a
rocker (with the knee actuator), a front arm (with the bogie damper), a bogie (with the fixed middle knuckle), two
steered corners and three wheels (each with its hub and motor shaft).
PLC view: an I/O list for the physics engine: every mass and axis it needs, read from the one drawing.
"""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build_rover2 as B  # noqa: E402  (FreeCAD build; makes the parts at import)

WHEEL_PARTS = ("wheel_", "hub_", "motor_shaft_")             # the parts that spin with each wheel


def solid_props(name, shape):
    """(mass g, centre mm (x, y, z), inertia about that centre g.mm2 as a 3x3 list) of one CAD part."""
    m = B.part_mass(name, shape)
    sol = [s for s in shape.Solids if s.Volume > 1e-6]
    vol = sum(s.Volume for s in sol)
    if not sol or vol <= 0.0:                                  # no solid (a marker): a point mass at its box centre
        c = shape.BoundBox.Center
        return m, (c.x, c.y, c.z), [[0.0] * 3 for _ in range(3)]
    dn = m / vol                                               # g/mm3: the part's own density, or bought mass / volume
    cx = sum(s.Volume * s.CenterOfMass.x for s in sol) / vol
    cy = sum(s.Volume * s.CenterOfMass.y for s in sol) / vol
    cz = sum(s.Volume * s.CenterOfMass.z for s in sol) / vol
    inertia = [[0.0] * 3 for _ in range(3)]
    for s in sol:
        mi, ms, c = s.MatrixOfInertia, s.Volume * dn, s.CenterOfMass
        loc = [[mi.A11, mi.A12, mi.A13], [mi.A21, mi.A22, mi.A23], [mi.A31, mi.A32, mi.A33]]
        d = (c.x - cx, c.y - cy, c.z - cz)
        for i in range(3):
            for j in range(3):                                 # density x volume integral, then parallel axis
                inertia[i][j] += loc[i][j] * dn + ms * ((sum(v * v for v in d) if i == j else 0.0) - d[i] * d[j])
    return m, (cx, cy, cz), inertia


def combine(items):
    """items: (mass, centre, inertia about own centre). Returns the sum about the joint centre of mass."""
    M = sum(i[0] for i in items)
    c = tuple(sum(i[0] * i[1][k] for i in items) / M for k in range(3))
    I = [[0.0] * 3 for _ in range(3)]
    for m, p, J in items:
        d = (p[0] - c[0], p[1] - c[1], p[2] - c[2])
        for i in range(3):
            for j in range(3):
                I[i][j] += J[i][j] + m * ((sum(v * v for v in d) if i == j else 0.0) - d[i] * d[j])
    return M, c, I


def bbox(shapes):
    if not shapes:
        return None
    b = B.Part.makeCompound(list(shapes)).BoundBox
    return [[round(b.XMin, 1), round(b.YMin, 1), round(b.ZMin, 1)], [round(b.XMax, 1), round(b.YMax, 1), round(b.ZMax, 1)]]


def link_entry(parts, parent, joint, extra=()):
    items = [solid_props(n, s) for n, s in parts.items()] + list(extra)
    M, c, I = combine(items)
    return {"parent": parent, "joint": joint, "mass_g": round(M, 2), "com_mm": [round(v, 2) for v in c],
            "inertia_g_mm2": {"ixx": round(I[0][0], 1), "iyy": round(I[1][1], 1), "izz": round(I[2][2], 1),
                              "ixy": round(I[0][1], 1), "ixz": round(I[0][2], 1), "iyz": round(I[1][2], 1)},
            "bbox_mm": bbox([s for n, s in parts.items() if not n.startswith(WHEEL_PARTS)]),
            # contact shapes: one box per part of 20 g or more (Design); a box round a whole arm would hang below it
            "boxes_mm": {n: bbox([s]) for n, s in sorted(parts.items()) if not n.startswith(WHEEL_PARTS + ("fast_",))
                         and items_mass(n, s) >= BOX_MIN_G},
            "parts": sorted(parts)}


BOX_MIN_G = 20.0


def items_mass(name, shape):
    return B.part_mass(name, shape)


def hinge(axis, origin, lo, hi, source, mimic=None):
    j = {"type": "hinge", "axis": list(axis), "origin_mm": [round(v, 2) for v in origin], "range_deg": [lo, hi],
         "source": source}
    if mimic:
        j["mimic"] = mimic
    return j


def main():
    P = B.P
    body = B.body_parts()
    sides = B.left_side()
    R, F, Bg, KR, KF, act, dmp, _, _ = B.pose_side(*sides)
    dparts, _, _ = B.diff_parts(0.0)
    lim_r, lim_b, lim_dn, lim_s = P["diff_stop_deg"], P["bogie_stop_deg"], P["bogie_stop_down_deg"], P["steer_lock_deg"]
    allow = P["allowances_g"]                                  # at the heights masses() uses (x = y = 0)
    zs = {"wiring": B.Z_FLOOR + 30.0, "fasteners_not_drawn": 150.0}
    allow_items = [(g, (0.0, 0.0, zs[k]), [[0.0] * 3 for _ in range(3)]) for k, g in allow.items()]

    # The parts exactly as main() has them: both sides, the differential, then the dowels and their holes.
    left = {**R, **F, **Bg, **KR, **KF, **act, **dmp}
    allp = dict(body)
    for k, v in left.items():
        allp[f"{k}_L"] = v
        allp[f"{k}_Rt"] = B.mirror_y(v)
    allp.update(dparts)
    rows = B.add_dowels(allp)
    B.countersink(allp, B._sink_list(allp))                      # the same metal as in rover2.FCStd
    owner = {}                                                 # part name -> link name
    for k in list(body) + list(dparts):
        owner[k] = "body"
    for side, suf in (("L", "_L"), ("R", "_Rt")):
        for grp, ln in ((R, f"rocker_{side}"), (act, f"rocker_{side}"), (F, f"front_{side}"), (dmp, f"front_{side}"),
                        (Bg, f"bogie_{side}"), (KR, f"corner_R{side}"), (KF, f"corner_F{side}")):
            for k in grp:
                if k.startswith(WHEEL_PARTS):                  # each wheel with its hub and motor shaft
                    c = k.rsplit("_", 1)[1]
                    owner[k + suf] = f"wheel_{c}{side}"
                else:
                    owner[k + suf] = ln
    for r in rows:                                             # a dowel rides on the link of the first part it locates
        if r["end"] != "dowel":
            continue
        suf = "_L" if r["side"] == "L" else "_Rt"
        first = r["own"][0]
        key = first if first == "tray" else first + suf
        owner[f"fast_dowel_{r['joint']}{suf}"] = owner.get(key, "body")
    missing = [k for k in allp if k not in owner]
    assert not missing, missing
    by_link = {}
    for k, v in allp.items():
        by_link.setdefault(owner[k], {})[k] = v

    def joint_for(name):
        side = name[-1]
        sg = 1.0 if side == "L" else -1.0
        y_r, y_b, y_w = sg * B.Y_ROCK, sg * B.Y_BOGIE, sg * B.Y_W
        if name.startswith("rocker_"):
            return "body", hinge((0, 1, 0), (0.0, y_r, B.Z_ROCK), -lim_r, lim_r,
                                 f"Design (CP-R2): each rocker +/-{lim_r:g} deg; the differential bar turns the right one "
                                 "the other way", mimic=None if side == "L" else {"joint": "rocker_L", "multiplier": -1.0})
        if name.startswith("front_"):
            return f"rocker_{side}", hinge((0, -1, 0), (0.0, y_r, B.Z_ROCK), round(B.KNEE_LO, 1), round(B.KNEE_HI, 1),
                                           "Calculated (knee_range): the actuator inside its stroke less the margin; "
                                           "+ = lower the body")
        if name.startswith("bogie_"):
            return f"front_{side}", hinge((0, 1, 0), (B.X_BOG, y_b, B.Z_BOG), -lim_b, lim_dn,
                                          f"Design: bogie -{lim_b:g} deg (CP-R2) to +{lim_dn:g} deg front down (CP-H3)")
        c = name.split("_")[1][0]
        if name.startswith("corner_"):
            parent = f"rocker_{side}" if c == "R" else f"bogie_{side}"
            return parent, hinge((0, 0, 1), (B.X_AX[c], y_w, B.Z_AX), -lim_s, lim_s,
                                 "Owner (D-028): +/-60 deg; + = toward the left")
        parent = {"R": f"corner_R{side}", "M": f"bogie_{side}", "F": f"corner_F{side}"}[c]
        j = hinge((0, 1, 0), (B.X_AX[c], y_w, B.Z_AX), None, None, "continuous: + = rolls the robot forward")
        j["type"] = "wheel"
        return parent, j

    order = ["body"] + [f"{p}_{s}" for s in "LR" for p in ("rocker", "front", "bogie")] +         [f"corner_{c}{s}" for s in "LR" for c in "RF"] + [f"wheel_{c}{s}" for s in "LR" for c in "RMF"]
    links = {"body": link_entry(by_link["body"], None, None, allow_items)}
    links["body"]["allowances_g"] = allow
    for ln in order[1:]:
        parent, j = joint_for(ln)
        links[ln] = link_entry(by_link[ln], parent, j)

    total = round(sum(v["mass_g"] for v in links.values()), 1)
    drawn = round(total - sum(allow.values()), 1)
    ms = B.masses(allp)
    sens = P["elec"]["tof"] if "tof" in P["elec"] else {}
    view = {"tilt_deg": 3.0, "yaw_side_deg": 30.0}
    tofs = {}
    for n, yaw in (("tof_F", 0.0), ("tof_FL", view["yaw_side_deg"]), ("tof_FR", -view["yaw_side_deg"])):
        c = body[n].BoundBox.Center
        tofs[n] = {"pos_mm": [round(c.x, 1), round(c.y, 1), round(c.z, 1)], "yaw_deg": yaw, "pitch_up_deg": view["tilt_deg"],
                   "range_mm": sens.get("range", 2000)}
    imu = body["imu"].BoundBox.Center
    wheel = {"d_mm": P["wheel_d_mm"] if "wheel_d_mm" in P else 130.0, "w_mm": B.WW}
    out = {
        "note": "CP-V9: written by cad/rover/e6_links.py from the CAD at rest (FreeCAD); read by sim/e6_model.py",
        "frame": "x forward, y left, z up; z = 0 the floor; mm, g; inertia about each link's centre of mass, CAD axes",
        "links": links,
        "sensors": {"imu_mm": [round(imu.x, 1), round(imu.y, 1), round(imu.z, 1)], "tof": tofs},
        "wheel": wheel,
        "damper_nms_rad": P["damper_rate_nms_rad"],
        "totals": {"links_g": total, "drawn_g": drawn, "cad_g": ms["cad_g"], "total_g": ms["total_g"],
                   "com_cad_mm": ms["com_cad_mm"], "com_z_with_allowances_mm": ms["com_z_with_allowances_mm"]},
    }
    assert abs(drawn - ms["cad_g"]) < 1.0, (drawn, ms["cad_g"])        # every drawn part is on exactly one link
    (HERE / "out" / "rover2_links.json").write_text(json.dumps(out, indent=1), encoding="utf-8")
    print(json.dumps({"links": len(links), **out["totals"]}, indent=1))


if __name__ == "__main__":
    main()
