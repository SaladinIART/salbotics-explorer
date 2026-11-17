"""Explorer 6 bought parts drawn as their real shapes (CP-E1), for build_rover2.py.

Geometry only: each builder takes its spec dict (labelled in build_rover2.IN) and a position in the robot frame (mm,
left side; the right side is the mirror). Sources:
  - Pololu 37D gearmotor with 64 CPR encoder: Pololu dimension drawing "37D mm Metal Gearmotors with 64 CPR Encoder"
    (2019-08-09, items 2828, 4751-4756). Supplier-published.
  - Actuonix L16: "L16 DIMENSIONS" drawing rev E. Supplier-published sizes; the hole-to-housing offsets are scaled off
    the drawing (Assumption).
  - MG996R, 130 mm crawler wheel and its hex hub, oil damper, M3 ball links: no supplier drawing found; typical sizes
    (Assumption), measure before cutting.
  - AS5600 board: the small generic 20 x 13.5 mm breakout with 2 x M3 on 15 mm (Supplier-published listing); the common
    22-23 mm square boards do not fit the sensor caps.
"""
from __future__ import annotations

import math

import FreeCAD as App
import Part

V = App.Vector


def _cyl(p, ax, r, h):
    return Part.makeCylinder(r, h, V(*p), V(*ax))


def _box(x0, y0, z0, dx, dy, dz):
    return Part.makeBox(dx, dy, dz, V(x0, y0, z0))


def _hex_y(cx, cz, y0, h, af):
    """Hexagonal prism along +y, across flats af, two flats horizontal."""
    r = af / math.sqrt(3.0)
    pts = [V(cx + r * math.cos(math.radians(60 * i)), y0, cz + r * math.sin(math.radians(60 * i))) for i in range(7)]
    return Part.Face(Part.makePolygon(pts)).extrude(V(0, h, 0))


def _place(s, p, q):
    """Local x along p -> q (x-z points), local z across in the x-z plane, y absolute (as build_rover2.along)."""
    ang = math.degrees(math.atan2(q[1] - p[1], q[0] - p[0]))
    s.rotate(V(0, 0, 0), V(0, 1, 0), -ang)
    s.translate(V(p[0], 0, p[1]))
    return s


def _eye(x, yc, r, t, hole_r):
    """A round eye at local x, axis along y, t thick, with its pin hole."""
    return _cyl((x, yc - t / 2, 0), (0, 1, 0), r, t).cut(_cyl((x, yc - t, 0), (0, 1, 0), hole_r, 2 * t))


# ---------------------------------------------------------------- wheel motor, hub, wheel
def motor(m, kx, y_face, z_ax):
    """Gearbox face on y_face (the knuckle's inner face), the motor running toward -y; the output 7 mm below the
    gearbox axis. Returns (body: gearbox, can, encoder cap, boss, leads; shaft: 6 mm D-shaft)."""
    zc = z_ax + m["shaft_offset"]
    y1 = y_face - m["gear_len"]
    y2 = y1 - m["can_len"]
    parts = [_cyl((kx, y_face, zc), (0, -1, 0), m["gear_d"] / 2, m["gear_len"]),
             _cyl((kx, y1, zc), (0, -1, 0), m["can_d"] / 2, m["can_len"]),
             _cyl((kx, y2, zc), (0, -1, 0), m["enc_d"] / 2, m["enc_len"]),
             _cyl((kx, y_face, z_ax), (0, 1, 0), m["boss_d"] / 2, m["boss_h"]),
             # six leads leaving the encoder end radially, turned up toward the body (the 60 deg pattern allows it)
             _box(kx - 4.0, y2 - 4.0, zc + m["enc_d"] / 2 - 1.0, 8.0, 3.0, 10.0)]
    body = parts[0].fuse(parts[1:]).removeSplitter()
    holes = []
    for i in range(m["face_holes"]):                          # M3 tapped, 3 mm deep (screws no longer than that)
        a = math.radians(30 + 60 * i)
        holes.append(_cyl((kx + m["face_circle_d"] / 2 * math.cos(a), y_face + 0.01,
                           zc + m["face_circle_d"] / 2 * math.sin(a)), (0, -1, 0), 1.25, m["hole_depth"]))
    body = body.cut(holes)
    shaft = _cyl((kx, y_face + m["boss_h"], z_ax), (0, 1, 0), m["shaft_d"] / 2, m["shaft_len"] - m["boss_h"])
    flat = _box(kx - 5.0, y_face, z_ax + m["shaft_flat"] - m["shaft_d"] / 2, 10.0, m["shaft_len"] + 1.0, 5.0)
    return body, shaft.cut(flat)


def hub(h, m, kx, y_face, y_tyre, y_end, z_ax):
    """6 mm D-bore to 12 mm hex adapter: a set-screw collar from the boss to the wheel's inner face, then the hex."""
    y0 = y_face + m["boss_h"] + h["boss_gap"]
    s = _cyl((kx, y0, z_ax), (0, 1, 0), h["collar_d"] / 2, y_tyre - y0)
    s = s.fuse(_hex_y(kx, z_ax, y_tyre, y_end - y_tyre, h["hex_af"])).removeSplitter()
    bore = _cyl((kx, y0 - 1, z_ax), (0, 1, 0), m["shaft_d"] / 2, y_end - y0 + 2)
    return s.cut(bore)


def wheel(w, kx, y_w, z_ax):
    """Tyre with rounded shoulders, the rim's outer dish and the hex socket (inner face to the wheel centre)."""
    r, wd = w["d"] / 2, w["w"]
    y0 = y_w - wd / 2
    t = _cyl((kx, y0, z_ax), (0, 1, 0), r, wd)
    t = t.makeFillet(w["shoulder_r"], [e for e in t.Edges if isinstance(e.Curve, Part.Circle)])
    grooves = []
    for i in range(w["grooves"]):                             # tread: shallow cross grooves across the crown
        a = 360.0 * i / w["grooves"]
        g = _box(kx - w["groove_w"] / 2, y0 + w["shoulder_r"], z_ax + r - w["groove_d"], w["groove_w"],
                 wd - 2 * w["shoulder_r"], w["groove_d"] + 2.0)
        g.rotate(V(kx, 0, z_ax), V(0, 1, 0), a)
        grooves.append(g)
    t = t.cut(grooves)
    dish = _cyl((kx, y0 + wd - w["dish_depth"], z_ax), (0, 1, 0), w["dish_d"] / 2, w["dish_depth"] + 1)
    sock = _hex_y(kx, z_ax, y0 - 1.0, y_w - y0 + 1.0, w["hex_af"])
    return t.cut([dish, sock])


# ---------------------------------------------------------------- steering servo
def servo(s, kx, cx, yc, z_face, side_sign):
    """MG996R turned over: spline face at z_face (down, on the horn), case above; ears on the plate top."""
    zs = z_face + s["ear_from_spline_face"]
    case = _box(cx - s["l"] / 2, yc - s["w"] / 2, z_face + s["case_from_spline_face"], s["l"], s["w"],
                s["h"] - s["case_from_spline_face"])
    ears = _box(cx - s["ear_l"] / 2, yc - s["w"] / 2, zs, s["ear_l"], s["w"], s["ear_t"])
    ears = ears.cut([_cyl((cx + sx * s["ear_hole_pitch"] / 2, yc + sy * s["ear_hole_dy"] / 2, zs - 1), (0, 0, 1),
                          s["ear_hole_d"] / 2, s["ear_t"] + 2) for sx in (-1, 1) for sy in (-1, 1)])
    boss = _cyl((kx, yc, z_face + s["spline_h"]), (0, 0, 1), s["boss_d"] / 2,
                s["case_from_spline_face"] - s["spline_h"])
    spline = _cyl((kx, yc, z_face), (0, 0, 1), s["spline_d"] / 2, s["spline_h"])
    xe = cx + side_sign * s["l"] / 2                          # the lead leaves the far end, near the case bottom
    lead = _box(xe if side_sign > 0 else xe - 6.0, yc - 4.0, z_face + s["h"] - 7.0, 6.0, 8.0, 3.0)
    return case.fuse([ears, boss, spline, lead]).removeSplitter()


# ---------------------------------------------------------------- knee actuator, damper, ball links
def actuator(a, k, yc, s):
    """L16 from its rear eye (hole on a) to its clevis (hole on k). Body: eye, housing, fixed tube; rod: the moving
    9 mm rod and the clevis end."""
    L = math.dist(a, k)
    h0 = s["rear_hole_to_housing"]
    h1 = h0 + s["house_l"]
    tube_end = s["closed"] - s["clevis_hole_to_tube"]
    body = _eye(0.0, yc, s["eye_w"] / 2, s["eye_t"], s["hole_d"] / 2)
    body = body.fuse([_box(0.0, yc - s["eye_t"] / 2, -s["eye_w"] / 2, h0 + 0.5, s["eye_t"], s["eye_w"]).cut(
                          _cyl((0, yc - s["eye_t"], 0), (0, 1, 0), s["hole_d"] / 2, 2 * s["eye_t"])),
                      _box(h0, yc - s["w_y"] / 2, -s["w_plane"] / 2, s["house_l"], s["w_y"], s["w_plane"]),
                      _cyl((h1, yc, 0), (1, 0, 0), s["tube_d"] / 2, tube_end - h1)]).removeSplitter()
    rod_len = max(L - s["closed"], 0.5)
    rod = _cyl((tube_end - 1.0, yc, 0), (1, 0, 0), s["rod_d"] / 2, rod_len + 1.0)
    clevis = _eye(L, yc, s["eye_w"] / 2, s["eye_t"], s["hole_d"] / 2).fuse(
        _box(L - s["clevis_hole_to_tube"], yc - s["eye_t"] / 2, -s["eye_w"] / 2,
             s["clevis_hole_to_tube"], s["eye_t"], s["eye_w"]).cut(
            _cyl((L, yc - s["eye_t"], 0), (0, 1, 0), s["hole_d"] / 2, 2 * s["eye_t"])))
    rod = rod.fuse(clevis).removeSplitter()
    return _place(body, a, k), _place(rod, a, k), L


def damper(pa, pb, yc, d):
    """Oil damper, body end on pa (front arm), rod end on pb (bogie): eyes, top cap, body, rod, rod-end cup."""
    L = math.dist(pa, pb)
    e = d["eye_d"] / 2
    body = _eye(0.0, yc, e, d["eye_t"], d["eye_hole_d"] / 2).fuse([
        _cyl((e - 1.0, yc, 0), (1, 0, 0), d["cap_d"] / 2, d["cap_l"]),
        _cyl((e - 1.0 + d["cap_l"], yc, 0), (1, 0, 0), d["body_d"] / 2, d["body_len"] - d["cap_l"])]).removeSplitter()
    r0 = e - 1.0 + d["body_len"]
    rod_end0 = L - e + 1.0 - d["rod_end_l"]
    rod = _cyl((r0, yc, 0), (1, 0, 0), d["rod_d"] / 2, max(rod_end0 - r0, 0.5)).fuse([
        _cyl((rod_end0, yc, 0), (1, 0, 0), d["rod_end_d"] / 2, d["rod_end_l"]),
        _eye(L, yc, e, d["eye_t"], d["eye_hole_d"] / 2)]).removeSplitter()
    return _place(body, pa, pb), _place(rod, pa, pb), L


def ball_stud(r, centre, axis, stand):
    """M3 ball stud: the ball and its shoulder down to the plate face it is screwed into, stand mm from the ball centre
    (axis points from the plate to the ball)."""
    c = V(*centre)
    ax = V(*axis).normalize()
    ball = Part.makeSphere(r["ball_d"] / 2, c)
    sh = Part.makeCylinder(r["shoulder_d"] / 2, stand, c.sub(V(ax).multiply(stand)), ax)
    return ball.fuse(sh).removeSplitter()


def link(r, p, q, ax_p, ax_q):
    """A ball link between ball centres p and q: an M3 threaded rod and a plastic cup on each ball, the cups' axes along
    their studs (ax_p, ax_q)."""
    d = q.sub(p)
    n = V(d).normalize()
    c = r["cup_d"] / 2
    rod = Part.makeCylinder(1.5, d.Length - 2 * c, p.add(V(n).multiply(c)), n)
    cups = []
    for o, ax in ((p, ax_p), (q, ax_q)):
        a = V(*ax).normalize()
        cups.append(Part.makeCylinder(c, r["cup_t"], o.sub(V(a).multiply(r["cup_t"] / 2)), a).cut(
            Part.makeSphere(r["ball_d"] / 2 + 0.05, o)))
    return rod.fuse(cups).removeSplitter()


# ---------------------------------------------------------------- AS5600 sensor cap (board inside)
def sensor_cap(b, centre, y0, long_deg, depth):
    """Printed cap on a hub face at y0 (opening toward -y, over the magnet on the fixed bolt's end), long side at
    long_deg in the x-z plane, with the AS5600 board in its pocket. One solid: cap + board."""
    cx, cz = centre
    w = b["board_l"] + 2 * b["wall"]
    h = b["board_w"] + 2 * b["wall"]
    cap = _box(-w / 2, y0, -h / 2, w, depth, h)
    pocket = _box(-b["board_l"] / 2 - 0.2, y0 - 1.0, -b["board_w"] / 2 - 0.2, b["board_l"] + 0.4,
                  depth - b["wall"] + 1.0, b["board_w"] + 0.4)
    board_y = y0 + b["board_y"]
    board = _box(-b["board_l"] / 2, board_y, -b["board_w"] / 2, b["board_l"], b["board_t"], b["board_w"])
    chip = _box(-2.5, board_y - 1.0, -2.0, 5.0, 1.0, 4.0)
    s = cap.cut(pocket).fuse([board, chip]).removeSplitter()
    s.rotate(V(0, 0, 0), V(0, 1, 0), -long_deg)
    s.translate(V(cx, 0, cz))
    return s
