"""Explorer 6 boards, packs and the battery tray placed for real (CP-E2), for build_rover2.py.

The drive board and the brain carrier come from their KiCad STEP exports (product/rover/pcb/drive.step, carrier.step:
Calculated by KiCad from the layouts, with KiCad's library models). Everything else is drawn from the sizes in
build_rover2.IN["elec"] (each labelled there). Robot frame, mm. One function per item; build() returns a dict of
named solids for the body group.
"""
from __future__ import annotations

import math
from pathlib import Path

import FreeCAD as App
import Part

V = App.Vector
PCB = Path(__file__).resolve().parents[2] / "product" / "rover" / "pcb"
_STEP = {}


def _box(x0, y0, z0, dx, dy, dz):
    return Part.makeBox(dx, dy, dz, V(x0, y0, z0))


def _cyl(p, ax, r, h):
    return Part.makeCylinder(r, h, V(*p), V(*ax))


def _cbox(cx, cy, z0, lx, ly, lz):
    return _box(cx - lx / 2, cy - ly / 2, z0, lx, ly, lz)


def step_board(name, hole_centre, at):
    """A KiCad STEP board moved so its mounting-hole centre (STEP x, y) lands on at = (x, y, z of the board's
    underside). KiCad's STEP has the board's underside at z = 0 and y = -(KiCad y)."""
    if name not in _STEP:
        _STEP[name] = Part.read(str(PCB / f"{name}.step"))
    s = _STEP[name].copy()
    s.translate(V(at[0] - hole_centre[0], at[1] - hole_centre[1], at[2]))
    return s


def holes_xy(cx, cy, dx, dy):
    return [(cx + sx * dx / 2, cy + sy * dy / 2) for sx in (-1, 1) for sy in (-1, 1)]


def plug_bracket(b, plugs, floor_top):
    """CP-P3 (D-039): the left inline-plug bracket (printed: an upright plate, a screwed foot, tie slots and grooves) and the
    mated plugs' envelopes, from product/rover/e6_harness.json. plugs: the left side's entries."""
    x0, x1 = b["x_mm"]
    y0, y1 = b["y_mm"]
    g, sw, sh = b["groove_mm"], b["slot_w_mm"], b["slot_h_mm"]
    fx0, fx1 = b["foot_x_mm"]
    s = _box(x0, y0, floor_top, x1 - x0, y1 - y0, b["z_top_mm"] - floor_top)
    s = s.fuse(_box(fx0, y0, floor_top, fx1 - fx0, b["foot_y_mm"] - y0, b["foot_t_mm"])).removeSplitter()
    zs = b["slots_z_mm"]
    cuts = []
    for face, x in b["tie_x_mm"].items():
        cuts += [_box(x - sw / 2, y0 - 1, z - sh / 2, sw, y1 - y0 + 2, sh) for z in zs]
        y = y1 - g if face == "in" else y0 - 1.0              # the tie runs on the other face, in a groove
        cuts.append(_box(x - sw / 2, y, zs[0], sw, g + 1.0, zs[-1] - zs[0]))
    cuts += [_cyl((x, y, floor_top - 1), (0, 0, 1), 1.7, b["foot_t_mm"] + 2) for x, y in b["screws_xy_mm"]]
    s = s.cut(cuts)
    out = []
    for p in plugs:
        q = p["site"]
        out.append(_box(q["x_mm"][0], q["y_mm"][0], q["z_mm"][0], q["x_mm"][1] - q["x_mm"][0],
                        q["y_mm"][1] - q["y_mm"][0], q["z_mm"][1] - q["z_mm"][0]))
    return s, Part.makeCompound(out)


def build(E, floor_top, deck_under, wall_y, rear_wall_x, front_wall_x, wall_t):
    """E: IN["elec"] values. Returns (parts, info): parts are named solids; info lists the hole sets the tray, deck and
    walls must carry."""
    p, info = {}, {}
    # ------------------------------------------------ drive board on the floor
    d = E["drive"]
    z_d = floor_top + d["standoff"]
    p["drive_board"] = step_board("drive", d["step_hole_centre"], (d["x"], 0.0, z_d))
    dh = holes_xy(d["x"], 0.0, *d["holes"])
    p["standoffs_drive"] = Part.makeCompound([_cyl((x, y, floor_top), (0, 0, 1), 2.75, d["standoff"]) for x, y in dh])
    info["floor_holes"] = list(dh)
    # ------------------------------------------------ shelf and the brain carrier
    s = E["shelf"]
    z_s = floor_top + s["standoff"]
    sh = _box(s["x"][0], -s["hy"], z_s, s["x"][1] - s["x"][0], 2 * s["hy"], s["t"])
    nx, ny = s["notch"]                                       # CP-P1d: room for the cables out of the pivot tubes
    sh = sh.cut([_box(s["x"][0] - 1, ny if sy > 0 else -s["hy"] - 1, z_s - 1, nx - s["x"][0] + 1, s["hy"] + 1 - ny, s["t"] + 2)
                 for sy in (-1, 1)])
    leg = [(x, sy * s["leg_y"]) for x in s["leg_x"] for sy in (-1, 1)]
    c = E["carrier"]
    ch = holes_xy(c["x"], 0.0, *c["holes"])
    sh = sh.cut([_cyl((x, y, z_s - 1), (0, 0, 1), 1.6, s["t"] + 2) for x, y in leg + ch])
    sh = sh.cut([_cbox(c["x"] + w[0], w[1], z_s - 1, w[2], w[3], s["t"] + 2) for w in s["windows"]])
    p["elec_shelf"] = sh
    p["standoffs_shelf"] = Part.makeCompound([_cyl((x, y, floor_top), (0, 0, 1), 2.75, s["standoff"]) for x, y in leg])
    info["floor_holes"] += leg
    z_c = z_s + s["t"] + c["standoff"]
    p["standoffs_brain"] = Part.makeCompound([_cyl((x, y, z_s + s["t"]), (0, 0, 1), 2.75, c["standoff"])
                                              for x, y in ch])
    brain = step_board("carrier", c["step_hole_centre"], (c["x"], 0.0, z_c))
    top = z_c + 1.6
    dk = c["devkit"]                                          # ESP32-S3-DevKitC-1 in its sockets (not in the STEP)
    lm = c["lm2596"]                                          # 5 V buck module (no KiCad model)
    p["brain"] = Part.makeCompound([brain, _cbox(c["x"] + dk["dx"], dk["dy"], top, dk["l"], dk["w"], dk["h"]),
                                    _cbox(c["x"] + lm["dx"], lm["dy"], top, lm["l"], lm["w"], lm["h"])])
    # ------------------------------------------------ four MDD3A on the side walls, upright, over the vents
    m = E["mdd3a"]
    wall_holes = []
    for i, (x, sy) in enumerate((x, sy) for sy in (1, -1) for x in m["x"]):
        y_in = sy * (wall_y - m["standoff"])                  # board's outer face
        board = _box(x - m["l"] / 2, y_in - (m["t"] if sy > 0 else 0.0), m["z"] - m["h"] / 2, m["l"], m["t"], m["h"])
        parts = _box(x - m["parts"][0] / 2, y_in - sy * m["t"] - (m["parts"][2] if sy > 0 else 0.0),
                     m["z"] - m["parts"][1] / 2, m["parts"][0], m["parts"][2], m["parts"][1])
        p[f"mdd3a_{i + 1}"] = board.fuse(parts)
        hs = [(x + hx * m["holes"][0] / 2, sy, m["z"] + hz * m["holes"][1] / 2) for hx in (-1, 1) for hz in (-1, 1)]
        wall_holes += hs
        p[f"standoffs_mdd3a_{i + 1}"] = Part.makeCompound([_cyl((hx, sy * wall_y, hz), (0, -sy, 0), 2.75, m["standoff"])
                                                            for hx, _, hz in hs])
    info["wall_holes"] = wall_holes                           # (x, side, z)
    # ------------------------------------------------ 6 V BEC on the floor ahead of the drive board
    b = E["bec"]
    p["bec"] = _cbox(b["x"], b["y"], floor_top, *b["size"])
    # ------------------------------------------------ battery tray: motor pack below, control pack on top
    t = E["tray"]
    x0, x1 = t["x"]
    hy = t["hy"]
    tw = t["t"]
    z0 = floor_top
    tray = _box(x0, -hy, z0, x1 - x0, 2 * hy, t["wall_h"])
    tray = tray.cut(_box(x0 + tw, -hy + tw, z0 + tw, x1 - x0 - 2 * tw, 2 * hy - 2 * tw, t["wall_h"]))
    tray = tray.cut([_cbox(x, 0.0, z0 - 1, 2 * t["pin_r"] + 0.4 + (sl if k else 0.0), 2 * t["pin_r"] + 0.4, tw + 2)
                     for k, (x, sl) in enumerate(((t["pin_x"][0], 0.0), (t["pin_x"][1], 2.0)))])   # round + slot
    p["battery_tray"] = tray
    h = E["holder"]
    zc = z0 + tw
    cells, holders = [], []
    for i in range(3):                                        # 3 two-cell holders in series: 3S2P
        cx = x0 + tw + 0.5 + h["w"] / 2 + i * h["w"]
        holders.append(_cbox(cx, 0.0, zc, h["w"], h["l"], h["h"]))
    bm = E["bms3s"]                                           # on the first holder, turned along y (21 in x)
    holders.append(_cbox(x0 + tw + 0.5 + h["w"] / 2, 0.0, zc + h["h"], bm[1], bm[0], bm[2]))
    p["motor_pack"] = Part.makeCompound(holders)
    b2 = E["bms2s"]                                           # control holder on the middle holder, its BMS beside it
    p["control_pack"] = Part.makeCompound([_cbox(x0 + tw + 0.5 + 1.5 * h["w"], 0.0, zc + h["h"], h["w"], h["l"], h["h"]),
                                           _cbox(x1 - tw - 0.5 - h["w"] / 2, 0.0, zc + h["h"], b2[1], b2[0], b2[2])])
    hd = E["handle"]
    xm = (x0 + x1) / 2
    zt = zc + 2 * h["h"] + hd["gap"]
    handle = _box(xm - hd["w"] / 2, -hy - hd["t"], zt, hd["w"], 2 * (hy + hd["t"]), hd["t"])
    for sy in (1, -1):                                        # printed bridge: legs outside the tray walls, 2 screws each
        y0 = hy if sy > 0 else -hy - hd["t"]
        zl = z0 + t["wall_h"] - hd["leg_down"]
        handle = handle.fuse(_box(xm - hd["w"] / 2, y0, zl, hd["w"], hd["t"], zt - zl))
    p["tray_handle"] = handle.removeSplitter()
    p["pin_tray"] = Part.makeCompound([_cyl((x, 0.0, floor_top - 1.5), (0, 0, 1), t["pin_r"], 1.5 + tw - 0.2)
                                       for x in t["pin_x"]])          # pressed in the floor, 1.3 proud: under the cells
    info["floor_holes"] += [(x, 0.0) for x in t["pin_x"]]
    info["tray_top_z"] = zt + hd["t"]
    # ------------------------------------------------ deck hatch over the tray (2 thumb screws), hold-down posts
    ht = E["hatch"]
    ox0, ox1 = ht["opening_x"]
    hp = _box(ox0 - ht["overlap"], -ht["opening_hy"] - ht["overlap"], deck_under + ht["deck_t"],
              ox1 - ox0 + 2 * ht["overlap"], 2 * (ht["opening_hy"] + ht["overlap"]), ht["t"])
    sc = [(ht["screw_x"], sy * ht["screw_y"]) for sy in (1, -1)]
    hp = hp.cut([_cbox(x, y, deck_under, 4.4 + (2.0 if y < 0 else 0.0), 4.4, ht["deck_t"] + ht["t"] + 2)
                 for x, y in sc])                             # round (+y) and slot (-y)
    p["deck_hatch"] = hp
    p["hatch_posts"] = Part.makeCompound([_cbox(xm, sy * ht["post_y"], info["tray_top_z"] + 0.5, 12.0, 12.0,
                                                deck_under + ht["deck_t"] - info["tray_top_z"] - 0.5)
                                          for sy in (1, -1)])
    info["hatch_screws"] = sc
    # ------------------------------------------------ switches on the rear end wall (outside the tray's lift path)
    sw = E["switches"]
    for name, (y, z, cut, depth) in sw.items():
        p[f"switch_{name}"] = _box(rear_wall_x, y - cut[0] / 2, z - cut[1] / 2, depth, cut[0], cut[1])
    info["rear_wall_cuts"] = [(y, z, cut) for y, z, cut, _ in sw.values()]
    # ------------------------------------------------ CP-V3a (D-042): e-stop on the fixed deck, RESET, the two relays
    ep, ei = estop_parts(E, floor_top, deck_under, rear_wall_x, wall_t)
    p.update(ep)
    info.update(ei)
    info["floor_holes"] += ei["relay_holes"]
    # ------------------------------------------------ CP-V2b (D-041): IMU on the floor, lasers behind the front wall
    ip, ih = imu(E["imu"], floor_top)
    p.update(ip)
    info["floor_holes"] += ih
    tp, win, scr = tof_bracket(E["tof"], front_wall_x, wall_t)
    p.update(tp)
    info["front_wall_windows"], info["front_wall_screws"] = win, scr
    gp, gh = grid_brackets(E["grid"], front_wall_x + wall_t, rear_wall_x - wall_t)                # CP-N6 (D-048)
    p.update(gp)
    info["grid_wall_holes"] = gh
    h = E["grid"]["hub"]                                                                          # its bus switch, on the floor
    hh = [(h["x"] + sx * h["holes"][0] / 2, h["y"] + sy * h["holes"][1] / 2) for sx, sy in ((-1, -1), (1, 1))]
    z = floor_top + h["standoff"]
    p["grid_hub"] = Part.makeCompound([_cbox(h["x"], h["y"], z, *h["board"]).cut(
        [_cyl((x, y, z - 1), (0, 0, 1), 1.3, 4.0) for x, y in hh]), _cbox(h["x"], h["y"], z + h["board"][2], 8.0, 5.0, 1.2)])
    p["standoffs_grid_hub"] = Part.makeCompound([_cyl((x, y, floor_top), (0, 0, 1), 2.25, h["standoff"]) for x, y in hh])
    info["floor_holes"] += hh
    return p, info


def estop_parts(E, floor_top, deck_under, rear_wall_x, wall_t):
    """CP-V3a (D-042): the e-stop through the fixed deck (head above, ring nut and contact block under it), the RESET
    button through the rear wall, relays K1 and K2 on the floor. Returns (parts, info): the deck hole, the tray lip's
    notch under the ring nut, the rear-wall hole, the relays' floor holes and the e-stop's reach volume (kept clear)."""
    es, rs, rl = E["estop"], E["reset"], E["relays"]
    top = deck_under + E["hatch"]["deck_t"]
    x, y = es["x"], es["y"]
    under = deck_under - es["ring_t"]
    bx, by, bd = es["block"]
    estop = Part.makeCompound([
        _cyl((x, y, top), (0, 0, 1), es["head_d"] / 2, es["head_h"]),                       # bezel and mushroom
        _cyl((x, y, under), (0, 0, 1), es["thread_d"] / 2, top - under),                    # threaded body, through
        _cyl((x, y, under), (0, 0, 1), es["ring_d"] / 2, es["ring_t"]),                     # ring nut under the deck
        _cbox(x, y, under - bd, bx, by, bd)])                                                 # contact block (1 NC)
    xo = rear_wall_x - wall_t                                                                 # rear wall outer face
    reset = Part.makeCompound([
        _cyl((xo - rs["proud"], rs["y"], rs["z"]), (1, 0, 0), rs["cap_d"] / 2, rs["proud"]),      # cap outside
        _cyl((xo, rs["y"], rs["z"]), (1, 0, 0), rs["thread_d"] / 2, wall_t),                       # through the wall
        _cyl((rear_wall_x, rs["y"], rs["z"]), (1, 0, 0), rs["nut_d"] / 2, rs["depth"])])          # nut, body, lugs
    p = {"estop": estop, "reset_button": reset}
    holes = []
    for k in ("K1", "K2"):
        r = rl[k]
        p[f"relay_{k.lower()}"] = _cbox(r["x"], r["y"], floor_top, *r["size"])
        holes.append((r["x"], r["y"]))                                                         # socket's centre screw
    n0, n1 = x - es["lip_notch"] / 2, x + es["lip_notch"] / 2
    info = {"deck_round_holes": [(x, y, es["hole_d"])], "lip_notch": (n0, n1, 1.0 if y > 0 else -1.0),
            "rear_wall_round_holes": [(rs["y"], rs["z"], rs["hole_d"])], "relay_holes": holes,
            "estop_reach": (x, y, top + es["head_h"] + 1.0, es["reach_d"] / 2, es["reach_h"]),
            "estop_head_top_z": top + es["head_h"]}
    return p, info


def imu(m, floor_top):
    """CP-V2b (D-041): the GY-521 flat on 2 standoffs on the floor, its long edge along x (the board's X arrow forward),
    the right-angle header on its +y edge with the Dupont plug. Returns (parts, floor holes)."""
    bl, bw, bt = m["board"]
    z = floor_top + m["standoff"]
    x, y = m["x"], m["y"]
    holes = [(x + sx * m["holes_dx"] / 2, y + m["holes_y"]) for sx in (-1, 1)]
    board = _cbox(x, y, z, bl, bw, bt).cut([_cyl((hx, hy, z - 1), (0, 0, 1), 1.5, bt + 2) for hx, hy in holes])
    pl, pw, ph = m["plug"]
    body = Part.makeCompound([board, _cbox(x, y, z + bt, *m["chip"]),
                              _box(x - pl / 2, y + bw / 2, z + bt, pl, pw, ph)])
    st = Part.makeCompound([_cyl((hx, hy, floor_top), (0, 0, 1), 2.75, m["standoff"]) for hx, hy in holes])
    return {"imu": body, "standoffs_imu": st}, holes


def tof_frames(t, wall_x):
    """CP-V2b: each laser's optical centre (on its board's front face) and placement: yaw about z, then tilted up."""
    out = {}
    for name, x, y, yaw in (("F", t["x_mid"], 0.0, 0.0), ("FL", t["x_side"], t["y_side"], t["yaw_side"]),
                            ("FR", t["x_side"], -t["y_side"], -t["yaw_side"])):
        out[name] = App.Placement(V(x, y, t["z"]), App.Rotation(yaw, -t["tilt"], 0.0))
    return out


def _local(shape, pl):
    s = shape.copy()
    s.Placement = pl.multiply(s.Placement)
    return s


def view_cone(t, pl, extra_deg, length, r0=None):
    """The sensor's view (half angle fov/2 + extra) from a disc of radius r0 on its front face, `length` along its axis."""
    r0 = t["aperture_r"] if r0 is None else r0
    r1 = r0 + length * math.tan(math.radians(t["fov"] / 2 + extra_deg))
    return _local(Part.makeCone(r0, r1, length, V(0, 0, 0), V(1, 0, 0)), pl)


def tof_bracket(t, wall_x, wall_t):
    """CP-V2b (D-041): the printed bracket for the 3 VL53L0X behind their windows in the front wall. A 3 mm plate on the
    wall's inside face, a seat block for each sensor (its board on the seat's back face, the chip in a pocket, 2 M2
    screws), screwed through the wall into heat-set inserts in 2 bosses. Returns (parts, window rectangles, wall screws)."""
    fr = tof_frames(t, wall_x)
    bw, bh, bt = t["board"]
    pt, z0, z1, hy = t["plate_t"], t["plate_z"][0], t["plate_z"][1], t["plate_hy"]
    br = _box(wall_x - pt, -hy, z0, pt, 2 * hy, z1 - z0)
    seats, cuts, parts = [], [], {}
    sw, sh = bw / 2 + t["seat_border"], bh / 2 + t["seat_border"]
    for n, pl in fr.items():
        seats.append(_local(_box(0.0, -sw, -sh, 40.0, 2 * sw, 2 * sh), pl))
        cuts.append(view_cone(t, pl, t["margin_deg"], 60.0))
        cuts.append(_local(_box(-0.1, -(bw / 2 - 2.0), -(bh / 2 - 1.0), t["pocket_d"] + 0.1, bw - 4.0, bh - 2.0), pl))
        cuts += [_local(_cyl((-0.1, s * t["m2_dx"] / 2, 0.0), (1, 0, 0), 0.8, 6.0), pl) for s in (-1, 1)]
        board = _box(-bt, -bw / 2, -bh / 2, bt, bw, bh).cut(
            [_cyl((-bt - 1, s * t["m2_dx"] / 2, 0.0), (1, 0, 0), 1.1, bt + 2) for s in (-1, 1)])
        chip = _box(0.0, -2.2, -1.2, 1.0, 4.4, 2.4)
        plug = _box(-bt - 16.0, -8.0, -bh / 2, 16.0, 16.0, 3.0)      # straight 6-way header and Dupont plug, behind
        parts[f"tof_{n}"] = _local(Part.makeCompound([board, chip, plug]), pl)
    br = br.fuse(seats).removeSplitter()
    br = br.cut(_box(wall_x, -200.0, z0 - 50.0, 100.0, 400.0, z1 - z0 + 100.0))   # nothing into the wall
    bosses = [_cyl((wall_x - pt, y, z), (-1, 0, 0), t["boss_r"], t["boss_l"]) for y, z in t["screws"]]
    br = br.fuse(bosses).removeSplitter()
    br = br.cut(cuts + [_cyl((wall_x + 1, y, z), (-1, 0, 0), t["insert_r"], t["insert_l"] + 1) for y, z in t["screws"]])
    parts["nose_bracket"] = br
    windows = []
    slab = _box(wall_x, -150.0, z0 - 50.0, wall_t, 300.0, z1 - z0 + 100.0)
    for n, pl in fr.items():
        b = view_cone(t, pl, t["margin_deg"], 60.0).common(slab).BoundBox
        m = t["window_margin"]
        windows.append((n, b.YMin - m, b.YMax + m, b.ZMin - m, b.ZMax + m))
    return parts, windows, list(t["screws"])


def grid_frames(g):
    """CP-N6 (D-048): each floor sensor's lens and placement: x along its view, turned outwards, then tilted down."""
    out = {}
    for end, turn in (("front", 0.0), ("rear", 180.0)):
        e = g[end]
        for name, s in (("FL", 1), ("FR", -1)) if end == "front" else (("RL", 1), ("RR", -1)):   # as the robot sees them
            yaw = turn + (s if end == "front" else -s) * e["yaw_out"]
            out[name] = App.Placement(V(e["x"], s * e["y"], e["z"]), App.Rotation(yaw, e["tilt"], 0.0))
    return out


def grid_view(g, pl, length, a=None):
    """The 45 x 45 deg view as a pyramid from the lens, `length` ahead; or only its part a = (y0, y1, z0, z1) in degrees."""
    h = g["fov"] / 2
    y0, y1, z0, z1 = (math.tan(math.radians(v)) * length for v in (a or (-h, h, -h, h)))
    pts = [V(length, y, z) for y, z in ((y0, z0), (y1, z0), (y1, z1), (y0, z1))]
    tip = V(0, 0, 0)
    faces = [Part.Face(Part.makePolygon([tip, pts[i], pts[(i + 1) % 4], tip])) for i in range(4)]
    faces.append(Part.Face(Part.makePolygon(pts + [pts[0]])))
    return _local(Part.makeSolid(Part.makeShell(faces)), pl)


def grid_used_view(g, name, pl, length):
    """What the firmware looks at near the robot (rover_floor.h): not what is more than own_y beside it, where its own steered
    corners are (kOwnPartsMm); at the rear not the 6 zones in the top outer corner either, where the arm passes (kRearMask)."""
    s = grid_view(g, pl, length).common(_box(-600.0, -g["own_y"], -300.0, 1200.0, 2 * g["own_y"], 900.0))
    if name[0] == "R":
        out, h, w = (-1.0 if name == "RL" else 1.0), g["fov"] / 2, g["fov"] / 8
        for r in range(3):                                         # row r from the top: its 3 - r outer zones
            y = sorted((out * h * 1.02, out * (h - (3 - r) * w)))
            s = s.cut(grid_view(g, pl, length * 1.05, (*y, h - (r + 1) * w, h * 1.02 if r == 0 else h - r * w)))
    return s


def grid_brackets(g, front_out, rear_out):
    """CP-N6: a printed bracket outside each end wall, both sensors of that end on its two seats, 2 M3 screws into the wall
    and a hole in the wall for each cable. Returns (parts, {end: [(y, z, d)]} holes in the walls)."""
    fr, parts, holes = grid_frames(g), {}, {}
    bw, bh, bt = g["board"]
    for end, face, names in (("front", front_out, ("FL", "FR")), ("rear", rear_out, ("RL", "RR"))):
        e, out = g[end], 1.0 if end == "front" else -1.0
        def slab(y0, y1, z0, z1, d):
            return _box(face if out > 0 else face - d, y0, z0, d, y1 - y0, z1 - z0)
        z0, z1 = e["plate_z"]
        solid = [slab(-e["plate_hy"], e["plate_hy"], z0, z1, g["plate_t"])]
        cuts = []
        for n in names:
            pl = fr[n]
            y = pl.Base.y
            solid.append(slab(y - bw / 2, y + bw / 2, z0, e["z"] + 2.0, g["web_d"]))             # the seat's post
            solid.append(_local(_box(-bt - g["seat_t"], -bw / 2, -bh / 2, g["seat_t"], bw, bh), pl).common(
                slab(-90.0, 90.0, z0, e["z"] + 25.0, 60.0)))                                       # the seat behind the board
            cuts.append(_local(_box(-bt, -bw, -bh, 60.0, 2 * bw, 2 * bh), pl))                    # nothing in front of the board's back
            cuts.append(_local(_box(-bt - g["pocket_d"], -bw / 2 + 1.5, -bh / 2 + 4.0, g["pocket_d"] + 0.1, bw - 3.0, bh - 5.5), pl))
            board = _box(-bt, -bw / 2, -bh / 2, bt, bw, bh)
            chip = _box(0.0, -3.2, -1.5, 1.6, 6.4, 3.0)
            parts[f"grid_{n}"] = _local(Part.makeCompound([board, chip]), pl)
        sc = [(sy * e["screw_y"], e["hole_z"], g["screw_d"]) for sy in (-1, 1)]
        ca = [(sy * e["cable_y"], e["hole_z"], g["cable_d"]) for sy in (-1, 1)]
        holes[end] = sc + ca
        br = solid[0].fuse(solid[1:]).removeSplitter()
        ax = (out, 0, 0)
        parts[f"grid_bracket_{end}"] = br.cut(cuts + [_cyl((face - out, yy, zz), ax, d / 2, 40.0) for yy, zz, d in sc + ca]).removeSplitter()
    return parts, holes


def lift_path(parts, z_top):
    """The tray and both packs as they come out: their joint footprint swept straight up to z_top."""
    bb = Part.makeCompound([parts[k] for k in ("battery_tray", "motor_pack", "control_pack", "tray_handle")]).BoundBox
    return _box(bb.XMin, bb.YMin, bb.ZMin + 1.0, bb.XLength, bb.YLength, z_top - bb.ZMin)
