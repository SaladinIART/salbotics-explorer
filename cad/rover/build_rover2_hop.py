"""Rover 2A hop module, concept fit study (CP-R14, D-030): does the module fit the tray, and what sticks out?

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/build_rover2_hop.py
Reads cad/rover/out/rover2_checks.json (CP-R7 CAD) and sim/out/rover2_hop.json (the spring, cam and motor sums).
Writes cad/rover/out/rover2_hop.FCStd and rover2_hop_checks.json. Then re-run `python sim/rover2_hop.py` (it takes
the module's mass and the centre of mass from here).

The hop variant's bay (D-030): the drive board and brain 38 mm forward, the control pack stacked on the motor pack,
which frees x -75 .. +13 for the module. The module, cocked (the tallest state): a 4 mm base plate on the floor with a
window, two 8 mm guide rods, a carriage plate lifted 60 mm, the two springs from the sums round the rods, a top plate
on the rods, a foot post and pad (flush with the floor's underside when cocked, 60 mm below it when fired), and a
snail cam driven by a worm gearmotor lifting the carriage through a 2:1 lever (cam lift 30 mm). Envelopes only: this
is a fit study for the owner's decision, not a part design.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import FreeCAD as App
import Part

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / "out"
sys.path.insert(0, str(HERE))
import build_rover2 as B  # noqa: E402

HOP = json.loads((ROOT / "sim" / "out" / "rover2_hop.json").read_text(encoding="utf-8"))
SP, CM = HOP["springs"], HOP["cam"]
V = App.Vector

IN = {
    "board_shift_mm": (38.0, "Design (D-030): drive board and brain forward, front end 4 mm inside the end wall"),
    "foot_x_mm": (-5.0, "Design: foot at the front of the freed bay, near the centre of mass"),
    "rod_y_mm": (30.0, "Design: guide rods either side of the foot"),
    "stroke_mm": (HOP["inputs"]["stroke_mm"]["value"], "Owner (D-030)"),
    "lever_ratio": (2.0, "Design: 2:1 lever between cam and carriage (cam lift = stroke / 2)"),
    "cam_r0_mm": (12.0, "Design: cam base radius round a 8 mm shaft"),
    "motor_box_mm": ((60.0, 32.0, 46.0), "Assumption: JGY-370 worm gearmotor envelope (length along y, x, z)"),
    "motor_g": (130.0, "Assumption: JGY-370 class worm gearmotor"),
    "pad_mm": (40.0, "Design: 40 x 40 x 6 mm foot pad"),
}
P = {k: v[0] for k, v in IN.items()}
ZB = B.Z_FLOOR + B.ST                                          # floor top: base plate underside
T = B.AT


def box(x0, y0, z0, dx, dy, dz):
    return Part.makeBox(dx, dy, dz, V(x0, y0, z0))


def cyl(p, axis, r, h):
    return Part.makeCylinder(r, h, V(*p), V(*axis))


def tube(p, ro, ri, h):
    return cyl(p, (0, 0, 1), ro, h).cut(cyl((p[0], p[1], p[2] - 1), (0, 0, 1), ri, h + 2))


def body_variant():
    """The CP-R7 body with the hop bay: boards forward, control pack on the motor pack, a floor window under the foot
    and a deck window for the spring tower."""
    B.BOARD_AT["drive_board"] = (60.0 + P["board_shift_mm"], 0.0, B.Z_FLOOR + B.ST + 6.0)
    B.BOARD_AT["brain"] = (60.0 + P["board_shift_mm"], 0.0, B.Z_FLOOR + B.ST + 40.0)
    mp = B.P["electronics"]["motor_pack"]
    B.BOARD_AT["control_pack"] = (B.BOARD_AT["motor_pack"][0], 0.0, B.Z_FLOOR + B.ST + mp[2])
    body = B.body_parts()
    xf, w = P["foot_x_mm"], P["pad_mm"] / 2 + 8.0
    body["tray"] = body["tray"].cut(box(xf - w, -w, B.Z_FLOOR - 1, 2 * w, 2 * w, B.ST + 2))
    tw = 50.0
    body["deck"] = body["deck"].cut(box(xf - tw, -tw, B.Z_TOP - 1, 2 * tw, 2 * tw, B.ST + 2))
    return {k: v for k, v in body.items() if not k.endswith("_Rt") or True}


def module():
    xf, ry, s = P["foot_x_mm"], P["rod_y_mm"], P["stroke_mm"]
    top_z = ZB + T + SP["top_plate_above_base_mm"]
    m = {}
    base = box(xf - 70.0, -50.0, ZB, 100.0, 100.0, T).cut(box(xf - 25.0, -25.0, ZB - 1, 50.0, 50.0, T + 2))
    m["hop_base"] = base
    m["hop_rods"] = Part.makeCompound([cyl((xf, sy * ry, ZB), (0, 0, 1), 4.0, top_z + T - ZB) for sy in (1, -1)])
    zc = ZB + T + s                                            # carriage underside, cocked
    m["hop_carriage"] = box(xf - 25.0, -50.0, zc, 50.0, 100.0, T).fuse(box(xf - 45.0, -10.0, zc, 20.0, 20.0, T))
    sd = SP["coil_d_mm"]
    m["hop_springs"] = Part.makeCompound([tube((xf, sy * ry, zc + T), sd / 2 + SP["wire_d_mm"] / 2,
                                              sd / 2 - SP["wire_d_mm"] / 2, top_z - zc - T) for sy in (1, -1)])
    m["hop_top"] = box(xf - 25.0, -50.0, top_z, 50.0, 100.0, T)
    pad_z = B.Z_FLOOR - 6.0                                     # pad flush under the floor when cocked
    m["hop_foot"] = cyl((xf, 0, pad_z + 6.0), (0, 0, 1), 6.0, zc - pad_z - 6.0).fuse(
        box(xf - P["pad_mm"] / 2, -P["pad_mm"] / 2, pad_z, P["pad_mm"], P["pad_mm"], 6.0))
    lift = s / P["lever_ratio"]
    rc = P["cam_r0_mm"] + lift
    xc = xf - 45.0 - 20.0                                      # cam under the lever, 2:1 from its rear pivot
    m["hop_cam"] = cyl((xc, -20.0, ZB + T + rc + 1.0), (0, 1, 0), rc, 10.0)
    xp = xc - (xf - 35.0 - xc)                                 # lever pivot: cam halfway between pivot and carriage tab
    m["hop_lever"] = box(xp, -5.0, ZB + T + 2 * rc + 1.0, (xf - 35.0) - xp, 10.0, 8.0)
    mx, my, mz = P["motor_box_mm"]
    m["hop_motor"] = box(xc - my / 2, -20.0 - mx - 2.0, ZB + T, my, mx, mz)
    return m, {"top_plate_z": round(top_z, 1), "cam_d_mm": round(2 * rc, 1), "lever_pivot_x": round(xp, 1),
               "cam_x": round(xc, 1)}


def main():
    body = body_variant()
    rocker, front, bogie, kn_r, kn_f = B.left_side()
    dparts, _, _ = B.diff_parts(0.0)
    mod, geo = module()
    inside = {k: v for k, v in body.items() if not k.endswith("_Rt") and not k.endswith("_L")}
    clash = B.clashes(mod, {**inside, **dparts})
    clash = {k: v for k, v in clash.items() if not (k.startswith("hop_foot/tray") or k.startswith("hop_base/tray"))}
    above_deck = round(max(s.BoundBox.ZMax for s in mod.values()) - (B.Z_TOP + B.ST), 1)
    below_floor_cocked = round(B.Z_FLOOR - min(s.BoundBox.ZMin for s in mod.values()), 1)
    dens = {"hop_motor": None, "hop_springs": B.STEEL, "hop_rods": B.STEEL, "hop_foot": B.STEEL}
    mg = 0.0
    mx = 0.0
    for k, s in mod.items():
        g = P["motor_g"] if k == "hop_motor" else s.Volume * (dens.get(k) or B.ALU)
        mg += g
        mx += g * s.BoundBox.Center.x
    cad = json.loads((OUT / "rover2_checks.json").read_text(encoding="utf-8"))["mass"]
    e = B.P["electronics"]
    shift = (e["drive_board"][3] + e["brain"][3]) * P["board_shift_mm"] + \
        e["control_pack"][3] * (B.BOARD_AT["control_pack"][0] - (-35.0))
    tot = cad["total_g"] + mg
    com_x = (cad["com_x_with_allowances_mm"] * cad["total_g"] + shift + mx) / tot
    res = {"inputs": {k: {"value": v[0], "source": v[1]} for k, v in IN.items()},
           "geometry": geo, "clashes": clash, "fits_inside": not clash and above_deck <= 0,
           "tower_above_deck_mm": above_deck, "pad_below_floor_cocked_mm": below_floor_cocked,
           "module_g": round(mg, 1), "foot_x_mm": P["foot_x_mm"], "com_x_with_module_mm": round(com_x, 1),
           "rover_with_module_g": round(tot, 1),
           "note": "Envelope fit study, cocked state; the tray and deck get windows in this variant only"}
    (OUT / "rover2_hop_checks.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
    doc = App.newDocument("rover2_hop")
    allp = dict(body)
    for k, v in {**rocker, **front, **bogie, **kn_r, **kn_f}.items():
        allp[f"{k}_L"] = v
        allp[f"{k}_Rt"] = B.mirror_y(v)
    allp.update(dparts)
    allp.update(mod)
    for n, s in allp.items():
        doc.addObject("Part::Feature", n).Shape = s
    doc.recompute()
    doc.saveAs(str(OUT / "rover2_hop.FCStd"))
    hide = ("deck", "brain", "diff_", "link_", "bar_ball", "sensor_cap_diff")      # lifted off in the picture
    pm = {n: {"stage": 2 if n.startswith("hop_") else (3 if n.startswith(hide) else 1), "kind": B.part_kind(n) if not n.startswith("hop_") else
              "Hop module", "joint": None} for n in allp}
    (OUT / "rover2_hop_parts_map.json").write_text(json.dumps(pm, indent=0), encoding="utf-8")
    print(json.dumps({k: v for k, v in res.items() if k != "inputs"}, indent=1))


if __name__ == "__main__":
    main()
