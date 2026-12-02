"""CP-R1 of product/rover/PLAN.md (D-027): sizing sums for rover 2A, the six-wheel rocker-bogie rover.

    python sim/rover2_check.py   -> sim/out/rover2_check.json and a printed summary

What it answers:
1. Mass budget and centre of mass (every part labelled), with the owner's 2 mm aluminium body (D-033) and, for comparison, D-028's 1.5 mm steel.
2. Rocker-bogie geometry: wheel size, wheel spacing and bogie pivot height that climb the owner's 150 mm kerb straight
   on with all six wheels on the ground, from a quasi-static model (below).
3. Torque per wheel for the kerb, a 20 deg grass slope and steering; which 12 V gearmotor does it at 0.5 m/s.
4. Corner steering servo torque, 3S battery run time, static tipping angles.
5. A first split of the [removed] rover budget (CP-R3 replaces it with sourced prices).

The climbing model (one side, side view, both sides climbing together): when the left and right rockers turn the same
way the differential bar holds them to the body, so the body and both rockers act as one rigid frame and only the
bogies pivot. Three phases: the front wheel, then the middle wheel, then the rear wheel against the step, each just
lifting off. Each wheel's contact force is a normal force (>= 0) plus a drive force (|drive| <= grip x normal) set by
its own motor. Statics give 4 equations for 6 unknowns, so two drive forces are free: the step is climbable if some
split keeps every wheel inside its grip (checked exactly: the feasible region is a polygon in the plane of the two
free forces). The motor torque is the smallest "largest wheel torque" over that region. Rolling resistance, link and
wheel masses and dynamics are left out; the bogie damper is soft and carries no load when still.

PLC view: like sizing a conveyor drive for its worst transfer point, then checking the motor curve at the line speed.

Every input is labelled in ASSUMPTIONS (Owner / Design / Assumption / Supplier-published); every output is Calculated.
"""
from __future__ import annotations

import itertools
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "sim" / "out"
G = 9.81
KGCM = 1 / 0.0980665                      # kg.cm per N.m

ASSUMPTIONS = {
    # --- owner (grill 2026-11-15, D-027) ---
    "step_mm": (150.0, "Owner: a 150 mm campus kerb straight on, all six wheels on the ground"),
    "top_speed_mps": (0.5, "Owner: about 0.5 m/s on the flat"),
    "kerb_speed_mps": (0.15, "Owner: 0.1-0.2 m/s over kerbs"),
    "slope_deg": (20.0, "Owner (D-026, kept): slopes to 20 deg"),
    "body_t_mm": (2.0, "Owner (D-033, CP-M2): 2 mm 5052-H32 aluminium body (was 1.5 mm mild steel, D-028; 2 mm steel, "
                       "D-027)"),
    "body_material": ("aluminium", "Owner (D-033): 5052-H32 tray, deck, hatch and wall doublers"),
    "link_t_mm": (4.0, "Owner: 3-4 mm aluminium rockers and bogies (D-027); 4 mm taken"),
    "budget_rm": (None, "Owner (2026-11-17, after CP-R11): no budget limit while the concept is made to work; the cost is reported, not gated (was [removed], [removed] D-027, [removed] D-029, [removed])"),
    # --- ground ---
    "mu_kerb": (0.8, "Assumption: rubber on a dry concrete kerb (the kit's tyre_mu)"),
    "mu_grass": (0.6, "Assumption: rubber tread on dry short grass (offroad_check.py)"),
    "crr_grass": (0.10, "Assumption: small tyres on short grass (offroad_check.py)"),
    "crr_paving": (0.03, "Assumption: rover.json rolling_resistance"),
    # --- geometry rules ---
    "bogie_stop_deg": (55.0, "Design: the bogie turns at most 55 deg each way (stops)"),
    "wheel_gap_mm": (20.0, "Design: at least 20 mm between neighbouring tyres"),
    "belly_margin_mm": (10.0, "Design: the body clears the step edge by 10 mm while climbing"),
    "arm_clear_mm": (25.0, "Design: arm centrelines 25 mm from the step edge (20 mm half depth + 5 mm)"),
    "load_margin": (0.10, "Assumption (CP-R2): a wheel keeps at least 10 % of its fair share"),
    "body_len_frac": (0.75, "Design: the body is 75 % of the rear-to-front axle length, centred on the frame"),
    "body_width_mm": (200.0, "Design: body width between the rockers (electronics, two packs)"),
    "body_height_mm": (80.0, "Design: tray side height"),
    "track_mm": (500.0, "Owner (D-039, full rule 2026-11-30): 500, the 18 mm pivot hubs. D-028 / D-029: wheel track widened from 340 mm so the 70 mm motors clear the body and the rockers (474, CP-R6), then 484 so the middle motor clears the two-arm knee pivot (CP-R7)"),
    "tyre_width_mm": (50.0, "Assumption: 130-150 mm off-road tyre, about 50 mm wide"),
    "speed_fraction": (0.7, "Assumption: the kit's rule, top speed at 70 % of the no-load speed (rover.json)"),
    "stall_factor": (2.0, "Design: the worst case needs at most half the motor's stall torque"),
    # --- part masses (CP-R3 replaces them) ---
    "steel_density": (7.85, "Supplier-published: mild steel 7.85 g/cm3 (rover.json)"),
    "alu_density": (2.70, "Supplier-published: aluminium 2.70 g/cm3"),
    "lightening": (0.85, "Assumption: holes and cut-outs leave 85 % of the plate"),
    "motor_g": (205.0, "Supplier-published (D-037): Pololu 37D 70:1 with encoder, item 4754, 205 g"),
    "wheel_g": (170.0, "Supplier-published (D-037): 130 x 59 mm foam-core off-road wheels listed at 160-173 g with "
                       "hub; 170 g used"),
    "servo_g": (55.0, "Supplier-published: MG996R-class servo, 55 g"),
    "knuckle_g": (60.0, "Assumption: steering knuckle, motor clamp, bearing and bolts, per corner"),
    "bearings_g": (150.0, "Assumption: 10 flanged ball bearings, shafts and spacers at the pivots"),
    "diff_bar_g": (110.0, "Assumption: differential bar, two links and their rod ends"),
    "dampers_g": (80.0, "Assumption: 2 small coil-over dampers on the bogie pivots"),
    "lift_g": (180.0, "Assumption: belly-lift motor and linkage (CP-R7 sizes it)"),
    "angle_sensors_g": (30.0, "Assumption: 3 magnetic angle sensors and magnets"),
    "brain_g": (150.0, "Assumption: ESP32-S3 carrier, lasers, IMU (today's FYP Pro electronics)"),
    "drive_board_g": (80.0, "Assumption: 12 V drive board, 3 dual drivers, RP2040, servo driver"),
    "motor_pack_g": (330.0, "Assumption: 3S2P 18650 pack: 6 cells x 47 g + holder and BMS"),
    "control_pack_g": (130.0, "Assumption (D-025): a 2S 18650 control pack, as today"),
    "wiring_g": (537.0, "Assumption: the harness from its cut lengths (Calculated, E6_WIRING.md, CP-H4; CP-V3a: the e-stop cables) and assumed wire, plug and sleeve masses"),
    "fasteners_g": (250.0, "Assumption: bolts, nuts, standoffs (today's robot: 124 g)"),
    "deck_items_z_mm": (40.0, "Assumption: electronics and packs sit 40 mm above the tray floor"),
    # --- motors: a typical seller table, to be confirmed in CP-R3 ---
    "gearmotors": ([{"name": "Pololu 37D 12 V 50:1 with encoder", "rpm_12v": 200, "stall_kgcm_12v": 21.0, "i0_a": 0.2,
                     "cont_kgcm": 10.0},
                    {"name": "Pololu 37D 12 V 70:1 with encoder", "rpm_12v": 150, "stall_kgcm_12v": 27.0, "i0_a": 0.2,
                     "cont_kgcm": 10.0},
                    {"name": "Pololu 37D 12 V 100:1 with encoder", "rpm_12v": 100, "stall_kgcm_12v": 34.0, "i0_a": 0.2,
                     "cont_kgcm": 10.0},
                    {"name": "Pololu 37D 12 V 131:1 with encoder", "rpm_12v": 76, "stall_kgcm_12v": 45.0, "i0_a": 0.2,
                     "cont_kgcm": 10.0}],
                   "Supplier-published: Pololu 37D metal gearmotors, 12 V table (no-load rpm, stall torque, no-load "
                   "current 0.2 A; stall figures extrapolated by Pololu), read 15 Nov 2026 (CP-R3, rover2_bom.csv); "
                   "continuous-load limit 10 kg.cm read on the 70:1 page (item 4754) 28 Nov 2026 (D-037), taken as "
                   "the same for the other ratios (Assumption). The 25D (4 kg.cm continuous) failed the 20 deg slope "
                   "(D-037 amended)"),
    "pack_v": (11.1, "Supplier-published: 3S Li-ion nominal 3 x 3.7 V"),
    "pack_mah": (5000.0, "Assumption: 3S2P of 2500 mAh cells (rover.json cell)"),
    "usable": (0.8, "Assumption: rover.json usable_fraction"),
    "motor_eff": (0.45, "Assumption: small brushed gearmotor efficiency near its best point"),
    "servo_stall_kgcm": (9.4, "Supplier-published: MG996R about 9.4 kg.cm at 4.8 V"),
    "servo_idle_a": (0.01, "Assumption: per servo, holding without load"),
    "duty": ({"drive_grass": 0.4, "drive_paving": 0.2, "stopped": 0.4},
             "Assumption: a lab session's mix: 40 % driving on grass at 0.3 m/s, 20 % on paving at 0.5 m/s, 40 % stopped"),
}
sys.path.insert(0, str(ROOT / "sim"))
import bench_owner as OW  # noqa: E402

ASSUMPTIONS = OW.replace(ASSUMPTIONS, {"wheel_g": "wheel_mass_g"})       # CP-H7: the bench's values where measured
A = {k: v[0] for k, v in ASSUMPTIONS.items()}


# ---------------------------------------------------------------- small linear algebra
def solve(m, v):
    """Gaussian elimination (square)."""
    n = len(v)
    m = [row[:] + [v[i]] for i, row in enumerate(m)]
    for c in range(n):
        p = max(range(c, n), key=lambda r_: abs(m[r_][c]))
        m[c], m[p] = m[p], m[c]
        if abs(m[c][c]) < 1e-12:
            return None
        for r_ in range(n):
            if r_ != c:
                f = m[r_][c] / m[c][c]
                m[r_] = [m[r_][k] - f * m[c][k] for k in range(n + 1)]
    return [m[i][n] / m[i][i] for i in range(n)]


def cross(u, f):
    return u[0] * f[1] - u[1] * f[0]


def rot(v, th):
    c, s = math.cos(th), math.sin(th)
    return (v[0] * c - v[1] * s, v[0] * s + v[1] * c)


# ---------------------------------------------------------------- the rocker-bogie in the side view
def geometry(d_mm, a_mm, b_mm, e_mm, zu_mm):
    """Wheel diameter, rear-to-middle and middle-to-front axle spacing, the bogie pivot's height above the axle line
    (e) and the tray floor's height above the ground (zu), at rest. Frame origin: the rear wheel's contact point at
    rest; x forward, z up (m). (CP-R2 split the bogie pivot from the body: a high pivot unloads the top wheel.)"""
    r = d_mm / 2000
    a, b, e, zu = a_mm / 1000, b_mm / 1000, e_mm / 1000, zu_mm / 1000
    zb = r + e                                        # bogie pivot height
    xb = a + b / 2                                    # bogie pivot over the middle of its two axles
    return {"r": r, "a": a, "b": b, "e": e, "zu": zu, "zb": zb, "xb": xb, "L": a + b,
            "xc": 2 * xb / 3}                         # CoM 2/3 of the way to the bogie pivot: equal wheel loads


def contact(axle, r, h, kind):
    """Contact point, normal (into the wheel) and drive direction for a wheel whose axle is at `axle`.
    kind: 'ground' / 'top' (flat), 'step' (against a step of height h ahead of it)."""
    if kind in ("ground", "top"):
        return (axle[0], axle[1] - r), (0.0, 1.0), (1.0, 0.0)
    if h >= r:                                        # the vertical face, at the axle's height
        psi = math.pi / 2
    else:                                             # the edge
        psi = math.acos((r - h) / r)
    n = (-math.sin(psi), math.cos(psi))
    t = (math.cos(psi), math.sin(psi))
    return (axle[0] - r * n[0], axle[1] - r * n[1]), n, t


def phase(g, h, which, zc):
    """Positions for one climbing phase. which: 0 front at the step, 1 middle at the step (front on top),
    2 rear at the step (middle and front on top). Returns contacts, bogie pivot, CoM, or None if impossible."""
    r, a, b, zb, xb = g["r"], g["a"], g["b"], g["zb"], g["xb"]
    R = (0.0, r)
    if which == 0:
        th, phi = 0.0, 0.0
        M, F = (a, r), (a + b, r)
        kinds = ("ground", "ground", "step")
    elif which == 1:
        if h >= b:
            return None
        phi = math.asin(h / b)
        # frame pitch th so the bogie pivot fits both the frame and the tilted bogie
        lhs = (b / 2) * math.sin(phi) + (zb - r) * math.cos(phi)
        th = _pitch(xb, zb - r, lhs)
        if th is None:
            return None
        Bf = rot((xb, zb - r), th)
        B = (R[0] + Bf[0], R[1] + Bf[1])
        mid = rot((b / 2, zb - r), phi)
        M = (B[0] - mid[0], B[1] - mid[1])            # middle axle
        F = (M[0] + b * math.cos(phi), M[1] + b * math.sin(phi))
        kinds = ("ground", "step", "top")
    else:
        phi = 0.0
        th = _pitch(xb, zb - r, h + zb - r)
        if th is None:
            return None
        Bf = rot((xb, zb - r), th)
        B = (R[0] + Bf[0], R[1] + Bf[1])
        M, F = (B[0] - b / 2, B[1] - (zb - r)), (B[0] + b / 2, B[1] - (zb - r))
        kinds = ("step", "top", "top")
    if which != 1:
        Bf = rot((xb, zb - r), th)
        B = (R[0] + Bf[0], R[1] + Bf[1])
    cg = rot((g["xc"], zc - r), th)
    cg = (R[0] + cg[0], R[1] + cg[1])
    cons = [contact(p, r, h, k) for p, k in zip((R, M, F), kinds)]
    return {"th": th, "phi": phi, "B": B, "cg": cg, "cons": cons,
            "axles": (R, M, F)}


def _pitch(x, z, target):
    """Angle th with x sin th + z cos th = target (the frame pitching nose up), or None."""
    rr = math.hypot(x, z)
    if abs(target) > rr:
        return None
    return math.asin(target / rr) - math.atan2(z, x)


def climbable(g, h, which, zc, mu, W=1.0):
    """Is phase `which` feasible at step h? Returns (ok, smallest largest wheel force ratio |T|/W, wheel normals)."""
    ph = phase(g, h, which, zc)
    if ph is None:
        return False, None, None
    c = {0: 2, 1: 1, 2: 0}[which]                     # the climbing wheel: front, middle, rear
    free = [i for i in range(3) if i != c]
    pts = [k[0] for k in ph["cons"]]
    ns = [k[1] for k in ph["cons"]]
    ts = [k[2] for k in ph["cons"]]
    B = ph["B"]

    def rows(coef):                                   # coef: forces as (N_i, T_i) multipliers -> 4 equations
        out = [0.0] * 4
        for i, (nn, tt) in enumerate(coef):
            fx = nn * ns[i][0] + tt * ts[i][0]
            fz = nn * ns[i][1] + tt * ts[i][1]
            out[0] += fx
            out[1] += fz
            out[2] += cross(pts[i], (fx, fz))
            if i in (1, 2):
                out[3] += cross((pts[i][0] - B[0], pts[i][1] - B[1]), (fx, fz))
        return out

    # unknowns X = N_R, N_M, N_F, T_c; columns of the matrix
    cols = []
    for j in range(3):
        coef = [(0.0, 0.0)] * 3
        coef[j] = (1.0, 0.0)
        cols.append(rows(coef))
    coef = [(0.0, 0.0)] * 3
    coef[c] = (0.0, 1.0)
    cols.append(rows(coef))
    Mx = [[cols[j][i] for j in range(4)] for i in range(4)]
    rhs = [0.0, W, ph["cg"][0] * W, 0.0]

    def affine(ta, tb):
        coef = [(0.0, 0.0)] * 3
        coef[free[0]] = (0.0, ta)
        coef[free[1]] = (0.0, tb)
        e = rows(coef)
        return solve(Mx, [rhs[i] - e[i] for i in range(4)])

    base = affine(0.0, 0.0)
    if base is None:
        return False, None, None
    da = [x - y for x, y in zip(affine(1.0, 0.0), base)]
    db = [x - y for x, y in zip(affine(0.0, 1.0), base)]

    def full(ta, tb):
        x = [base[i] + da[i] * ta + db[i] * tb for i in range(4)]
        T = [0.0] * 3
        T[free[0]], T[free[1]], T[c] = ta, tb, x[3]
        return x[:3], T

    # constraints as half-planes k0 + k1 ta + k2 tb >= 0
    hp = []
    for i in range(3):
        hp.append((base[i], da[i], db[i]))            # N_i >= 0
    for i in range(3):                                 # mu N_i - T_i >= 0 and mu N_i + T_i >= 0
        if i == c:
            tk = (base[3], da[3], db[3])
        else:
            tk = (0.0, 1.0 if i == free[0] else 0.0, 1.0 if i == free[1] else 0.0)
        nk = (base[i], da[i], db[i])
        hp.append(tuple(mu * nk[q] - tk[q] for q in range(3)))
        hp.append(tuple(mu * nk[q] + tk[q] for q in range(3)))
    verts = []
    for p, q in itertools.combinations(hp, 2):
        det = p[1] * q[2] - p[2] * q[1]
        if abs(det) < 1e-12:
            continue
        ta = (-p[0] * q[2] + p[2] * q[0]) / det
        tb = (-p[1] * q[0] + p[0] * q[1]) / det
        if all(k[0] + k[1] * ta + k[2] * tb >= -1e-9 for k in hp):
            verts.append((ta, tb))
    if not verts:
        return False, None, None
    # smallest largest drive force: check the vertices and a fine grid between them
    lo_a, hi_a = min(v[0] for v in verts), max(v[0] for v in verts)
    lo_b, hi_b = min(v[1] for v in verts), max(v[1] for v in verts)
    cand = list(verts)
    n = 24
    for i in range(n + 1):
        for j in range(n + 1):
            ta, tb = lo_a + (hi_a - lo_a) * i / n, lo_b + (hi_b - lo_b) * j / n
            if all(k[0] + k[1] * ta + k[2] * tb >= -1e-9 for k in hp):
                cand.append((ta, tb))
    best = min(cand, key=lambda v: max(abs(t) for t in full(*v)[1]))
    N, T = full(*best)
    return True, max(abs(t) for t in T), N


def max_step(g, zc, mu):
    """Highest step all three phases manage, and the geometric limits (bogie stop, belly over the edge)."""
    def ok(h):
        if h / g["b"] > math.sin(math.radians(A["bogie_stop_deg"])):
            return False
        if top_wheel_share(g, h) < A["load_margin"] or not arms_clear(g, h, zc):
            return False
        for w in (0, 1, 2):
            if not climbable(g, h, w, zc, mu)[0]:
                return False
        return belly_clear(g, h, zc)
    lo, hi = 0.0, 0.4
    for _ in range(22):
        mid = (lo + hi) / 2
        if ok(mid):
            lo = mid
        else:
            hi = mid
    return lo


def top_wheel_share(g, h):
    """CP-R2: with the front wheel up on the step and the middle one still below, the bogie pivot swings over the
    lower wheel: the top wheel keeps (1/2 - e/b tan phi) of the bogie's load. Returned as a fraction of its fair
    share (1/2)."""
    s = h / g["b"]
    if s >= 1:
        return -1.0
    phi = math.asin(s)
    return (0.5 - g["e"] / g["b"] * math.tan(phi)) / 0.5


def _seg_dist(p, a, b):
    ax, az = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * az) / (ax * ax + az * az)))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * az)


def arms_clear(g, h, zc):
    """The bogie arms (axle to pivot) and the rocker (rear axle to bogie pivot) pass the step edge with room for
    their depth: centrelines at least arm_clear_mm from the edge in the middle and rear phases."""
    need = A["arm_clear_mm"] / 1000
    for w in (1, 2):
        ph = phase(g, h, w, zc)
        if ph is None:
            return False
        R, M, F = ph["axles"]
        c = ph["cons"][{1: 1, 2: 0}[w]][0]
        edge = (c[0], h) if h >= g["r"] else c
        segs = [(M, ph["B"]), (ph["B"], F)] + ([(R, ph["B"])] if w == 2 else [])
        if any(_seg_dist(edge, a, b) < need for a, b in segs):
            return False
    return True


def belly_clear(g, h, zc):
    """In the middle and rear phases the body passes over the step edge: its underside must clear it."""
    zu = g["zu"]
    span = A["body_len_frac"] * g["L"]
    x0 = (g["L"] - span) / 2
    for w in (1, 2):
        ph = phase(g, h, w, zc)
        if ph is None:
            return False
        edge_x = ph["cons"][{1: 1, 2: 0}[w]][0][0]     # the climbing wheel's contact point is at the face
        R = ph["axles"][0]
        # world x of a tray point (x', zu): R + rot((x', zu - r), th); find x' over the edge
        th, r = ph["th"], g["r"]
        xp = (edge_x - R[0] + (zu - r) * math.sin(th)) / math.cos(th)
        if not (x0 <= xp <= x0 + span):
            continue
        z = R[1] + xp * math.sin(th) + (zu - r) * math.cos(th)
        if z < h + A["belly_margin_mm"] / 1000:
            return False
    return True


# ---------------------------------------------------------------- mass budget
def mass_budget(g, body_t_mm, body_density=None):
    r_mm, L_mm = g["r"] * 1000, g["L"] * 1000
    zb_mm = g["zb"] * 1000
    piv_mm = g["zu"] * 1000 + 30                       # rocker pivots 30 mm above the tray floor (Design)
    span = A["body_len_frac"] * L_mm
    w, hgt = A["body_width_mm"], A["body_height_mm"]
    tray_area = span * w + 2 * span * hgt + 2 * w * hgt       # mm2: floor and four sides
    deck_area = span * w
    dens = A["alu_density"] if body_density is None else body_density   # D-033: aluminium body
    st = dens / 1000 * body_t_mm * A["lightening"]
    al = A["alu_density"] / 1000 * A["link_t_mm"] * A["lightening"]
    rocker_area = 2 * (g["xb"] * 1000 + 40) * 40               # two rockers, 40 mm deep
    bogie_area = 2 * (g["b"] * 1000 + 40) * 40
    zu = g["zu"] * 1000
    parts = {
        "tray": (tray_area * st, zu + hgt / 3),
        "deck": (deck_area * st, zu + hgt),
        "rockers (aluminium)": (rocker_area * al, (piv_mm + zb_mm) / 2),
        "bogies (aluminium)": (bogie_area * al, r_mm + g["e"] * 500),
        "motors x6": (6 * A["motor_g"], r_mm),
        "wheels x6": (6 * A["wheel_g"], r_mm),
        "steering servos x4": (4 * A["servo_g"], r_mm + 60),
        "knuckles x4": (4 * A["knuckle_g"], r_mm + 30),
        "bearings and shafts": (A["bearings_g"], zb_mm),
        "differential bar": (A["diff_bar_g"], zu + hgt + 10),
        "dampers": (A["dampers_g"], zb_mm),
        "_pivots": (0.0, piv_mm),
        "belly lift": (A["lift_g"], zu + 20),
        "angle sensors": (A["angle_sensors_g"], zb_mm),
        "brain and sensors": (A["brain_g"], zu + A["deck_items_z_mm"] + 20),
        "drive board": (A["drive_board_g"], zu + A["deck_items_z_mm"]),
        "motor pack 3S2P": (A["motor_pack_g"], zu + 25),
        "control pack 2S": (A["control_pack_g"], zu + 25),
        "wiring": (A["wiring_g"], zu + A["deck_items_z_mm"]),
        "fasteners": (A["fasteners_g"], piv_mm),
    }
    parts.pop("_pivots")
    m = sum(v[0] for v in parts.values())
    z = sum(v[0] * v[1] for v in parts.values()) / m
    return {"parts_g": {k: round(v[0], 1) for k, v in parts.items()}, "total_g": round(m, 1), "com_z_mm": round(z, 1),
            "body_g": round(parts["tray"][0] + parts["deck"][0], 1)}


# ---------------------------------------------------------------- the design search
def candidates():
    for d in (130, 140, 150):
        for b_extra in (40, 70, 100, 130):
            b = d + b_extra
            for a_extra in (40, 80, 120):
                a = d + A["wheel_gap_mm"] + a_extra
                for e in (20, 40, 60, 80):
                    for zu_extra in (40, 70, 100):
                        yield d, a, b, e, d / 2 + zu_extra


def search():
    rows = []
    for d, a, b, e, zu in candidates():
        g = geometry(d, a, b, e, zu)
        mb = mass_budget(g, A["body_t_mm"])
        zc = mb["com_z_mm"] / 1000
        h = max_step(g, zc, A["mu_kerb"])
        rows.append({"d_mm": d, "a_mm": a, "b_mm": b, "e_mm": e, "zu_mm": zu, "length_mm": round(a + b + d),
                     "max_step_mm": round(h * 1000, 1), "mass_g": mb["total_g"], "com_z_mm": mb["com_z_mm"]})
    ok = [r for r in rows if r["max_step_mm"] >= A["step_mm"]]
    best = (min(ok, key=lambda r: (r["mass_g"], r["length_mm"], r["com_z_mm"])) if ok
            else max(rows, key=lambda r: r["max_step_mm"]))
    return rows, best, bool(ok)


# ---------------------------------------------------------------- torque, motor, servo, battery, tipping
def drive_needs(g, mb):
    m = mb["total_g"] / 1000
    W = m * G
    r = g["r"]
    zc = mb["com_z_mm"] / 1000
    kerb = {}
    for w, name in ((0, "front"), (1, "middle"), (2, "rear")):
        ok, tmax, N = climbable(g, A["step_mm"] / 1000, w, zc, A["mu_kerb"], W / 2)
        kerb[name] = {"ok": ok, "drive_force_n": round(tmax, 2) if ok else None,
                      "torque_nm": round(tmax * r, 3) if ok else None,
                      "wheel_normals_n": [round(x, 1) for x in N] if ok else None}
    kerb_nm = max(v["torque_nm"] for v in kerb.values() if v["torque_nm"]) if all(v["ok"] for v in kerb.values()) else None
    th = math.radians(A["slope_deg"])
    slope_nm = m * G * (math.sin(th) + A["crr_grass"] * math.cos(th)) / 6 * r
    # a kerb at a 0.15 m/s crawl and the slope; corner steering: no tyre scrub, rolling only when turning
    worst = max(kerb_nm or 0.0, slope_nm)
    need_stall = worst * A["stall_factor"] * KGCM
    wheel_rpm_top = A["top_speed_mps"] / (math.pi * 2 * r) * 60
    no_load_rpm = wheel_rpm_top / A["speed_fraction"]
    v_scale = A["pack_v"] / 12.0
    rows = []
    for gm in A["gearmotors"]:
        rpm = gm["rpm_12v"] * v_scale
        stall = gm["stall_kgcm_12v"] * v_scale
        rows.append({"name": gm["name"], "rpm_at_pack": round(rpm, 1), "stall_kgcm_at_pack": round(stall, 1),
                     "top_speed_mps": round(rpm * A["speed_fraction"] * math.pi * 2 * r / 60, 2),
                     "torque_margin": round(stall / need_stall, 2) if need_stall else None,
                     "slope_kgcm": round(slope_nm * KGCM, 2), "cont_kgcm": gm["cont_kgcm"],
                     "fast_enough": rpm >= no_load_rpm, "strong_enough": stall >= need_stall,
                     "cool_enough": slope_nm * KGCM <= gm["cont_kgcm"]})       # D-037 rule (c)
    ok = [x for x in rows if x["fast_enough"] and x["strong_enough"] and x["cool_enough"]]
    if ok:
        choice, gap = max(ok, key=lambda x: x["torque_margin"]), None
    else:                                             # none passes all: the fastest strong-enough one, and say why
        strong = [x for x in rows if x["strong_enough"]]
        choice = max(strong, key=lambda x: x["top_speed_mps"]) if strong else None
        if not choice:
            gap = "none strong enough"
        else:
            why = []
            if not choice["fast_enough"]:
                why.append(f"reaches {choice['top_speed_mps']} m/s, not {A['top_speed_mps']} m/s")
            if not choice["cool_enough"]:
                why.append(f"the {A['slope_deg']:.0f} deg slope needs {choice['slope_kgcm']} kg.cm per wheel, over "
                           f"its {choice['cont_kgcm']} kg.cm continuous limit")
            gap = f"no gearmotor in the table passes all rules on 3S: {choice['name']} " + "; ".join(why)
    # steering servo: turning a loaded tyre at standstill, the patch scrubbing about its centre (no offset)
    n_wheel = W / 6
    steer_nm = A["mu_kerb"] * n_wheel * (A["tyre_width_mm"] / 1000) / 3
    return {"sized_at_kg": round(m, 2), "kerb": kerb, "kerb_torque_nm": kerb_nm, "slope_torque_nm": round(slope_nm, 3),
            "required_stall_kgcm": round(need_stall, 1), "wheel_rpm_at_top_speed": round(wheel_rpm_top, 1),
            "required_no_load_rpm": round(no_load_rpm, 1), "gearmotors": rows, "choice": choice, "gap": gap,
            "steer_torque_kgcm": round(steer_nm * KGCM, 2),
            "servo_margin": round(A["servo_stall_kgcm"] / (steer_nm * KGCM), 1)}


def battery(g, mb, choice):
    m = mb["total_g"] / 1000
    W = m * G
    du = A["duty"]
    rpm_max = choice["rpm_at_pack"] if choice else 100.0
    v_top = rpm_max * math.pi * 2 * g["r"] / 60

    def drive_w(v, crr):
        mech = crr * W * v
        i0 = 6 * A["gearmotors"][0]["i0_a"] * (v / v_top) * A["pack_v"]      # gearbox and motor losses spinning
        return mech / A["motor_eff"] + i0
    p = (du["drive_grass"] * drive_w(0.3, A["crr_grass"]) + du["drive_paving"] * drive_w(0.5, A["crr_paving"])
         + 4 * A["servo_idle_a"] * 5.0)
    wh = A["pack_v"] * A["pack_mah"] / 1000 * A["usable"]
    return {"avg_motor_pack_w": round(p, 1), "pack_wh_usable": round(wh, 1), "run_time_h": round(wh / p, 1)}


def tipping(g, mb):
    zc = mb["com_z_mm"] / 1000
    side = math.degrees(math.atan((A["track_mm"] / 2000) / zc))
    nose = math.degrees(math.atan((g["L"] - g["xc"]) / zc))
    tail = math.degrees(math.atan(g["xc"] / zc))
    return {"side_deg": round(side, 1), "nose_down_deg": round(nose, 1), "nose_up_deg": round(tail, 1),
            "lowest_deg": round(min(side, nose, tail), 1)}


def budget_sketch():
    """CP-R3's sourced parts list (product/rover/rover2_bom.json) once it exists; else CP-R1's first split."""
    bom = ROOT / "product" / "rover" / "rover2_bom.json"
    if bom.exists():
        b = json.loads(bom.read_text(encoding="utf-8"))
        return {"one_robot_parts_rm": b["one_robot_parts_rm"], "plan_total_rm": b["plan_total_rm"],
                "within_budget": b["within_budget"], "two_rovers_fit": b["two_rovers_fit"],
                "_label": "CP-R3: product/rover/rover2_bom.csv (sources and labels per line)"}
    return _first_budget_sketch()


def _first_budget_sketch():
    """A first split of the [removed] (Assumption prices; CP-R3 sources every line)."""
    lines = {"6 gearmotors with encoders (12 V)": 6 * 45, "6 wheels 140 mm": 6 * 25, "4 steering servos": 4 * 35,
             "bearings, shafts, rod ends": 120, "2 dampers": 60, "3 angle sensors": 45, "belly-lift motor and parts": 60,
             "3S2P pack, BMS, charger": 160, "aluminium body (laser cut, bent, 1 robot)": 250,
             "aluminium linkage (laser or water cut)": 250, "drive board PCB and parts (5 boards made)": 450,
             "wiring, connectors, fasteners": 120}
    one = sum(lines.values())
    plan = {"parts for one prototype": one, "second set of parts (spares, a second rover)": one,
            "tools, test rigs and jigs (kerb rig, wheel-load scale)": "[removed]", "shipping and re-cuts": "[removed]"}
    return {"one_robot_parts_rm": one, "lines_rm": lines, "plan_rm": plan, "plan_total_rm": sum(plan.values()),
            "within_budget": None if A["budget_rm"] is None else sum(plan.values()) <= A["budget_rm"],
            "_label": "Assumption prices (Malaysian online listings, rounded); CP-R3 replaces each with a sourced price"}


CAD_CHECKS = ROOT / "cad" / "rover" / "out" / "rover2_checks.json"


def cad_mass():
    """CP-R6 fed back: the drawn parts (cad/rover/build_rover2.py) plus CP-R1's allowances for what is not drawn yet.
    None before the CAD has been built."""
    if not CAD_CHECKS.exists():
        return None
    m = json.loads(CAD_CHECKS.read_text(encoding="utf-8"))["mass"]
    parts = dict(m["by_part_g"])
    parts.update({f"{k} (allowance)": v for k, v in m["allowances_g"].items()})
    weighed = OW.measured("mass_kg")                          # CP-H7: the finished robot on the scale
    return {"parts_g": parts, "total_g": round(weighed[0] * 1000, 1) if weighed else round(sum(parts.values()), 1),
            **({"weighed": weighed[1], "cad_total_g": round(sum(parts.values()), 1)} if weighed else {}), "com_z_mm": m["com_z_with_allowances_mm"],
            "body_g": round(sum(parts[k] for k in ("tray", "deck", "wall_doubler")), 1),
            "_label": "Calculated (CP-R6 CAD, cad/rover/out/rover2_checks.json): drawn parts plus CP-R1 allowances"}


def run():
    rows, best, met = search()
    g = geometry(best["d_mm"], best["a_mm"], best["b_mm"], best["e_mm"], best["zu_mm"])
    mb_est = mass_budget(g, A["body_t_mm"])
    mb = cad_mass() or mb_est                                 # the CAD's mass once CP-R6 has drawn the rover
    mb_steel = mass_budget(g, 1.5, A["steel_density"])          # D-028's 1.5 mm steel body, for comparison
    dn = drive_needs(g, mb)
    zc = mb["com_z_mm"] / 1000
    res = {
        "geometry": {"wheel_d_mm": best["d_mm"], "rear_to_middle_mm": best["a_mm"], "middle_to_front_mm": best["b_mm"],
                     "bogie_pivot_above_axle_mm": best["e_mm"], "tray_floor_z_mm": best["zu_mm"],
                     "bogie_pivot_z_mm": best["d_mm"] / 2 + best["e_mm"],
                     "axle_length_mm": best["a_mm"] + best["b_mm"],
                     "top_wheel_share_at_step": round(top_wheel_share(g, A["step_mm"] / 1000), 3),
                     "overall_length_mm": best["length_mm"], "track_mm": A["track_mm"],
                     "overall_width_mm": A["track_mm"] + A["tyre_width_mm"],
                     "bogie_angle_at_step_deg": round(math.degrees(math.asin(min(1.0, A["step_mm"] / best["b_mm"]))), 1)},
        "target_met": met,
        "max_step_mm": {"kerb_mu_0.8": best["max_step_mm"],
                        "grass_mu_0.6": round(max_step(g, zc, A["mu_grass"]) * 1000, 1)},
        "mass": mb,
        "mass_estimate_cp_r1": {"total_g": mb_est["total_g"], "com_z_mm": mb_est["com_z_mm"]},
        "mass_body_steel_1p5": {"total_g": mb_steel["total_g"], "body_g": mb_steel["body_g"],
                                "extra_g": round(mb_steel["total_g"] - mb_est["total_g"], 1),
                                "_label": "Calculated (CP-R1 estimate): the D-028 1.5 mm steel body against the D-033 "
                                          "2 mm aluminium one"},
        "drive": dn,
        "battery": battery(g, mb, dn["choice"]),
        "tipping": tipping(g, mb),
        "budget": budget_sketch(),
        "search": {"designs_tried": len(rows), "designs_meeting_step": sum(r["max_step_mm"] >= A["step_mm"] for r in rows)},
        "assumptions": {k: {"value": v[0], "source": v[1]} for k, v in ASSUMPTIONS.items()},
        "_note": "Quasi-static side-view model, both sides climbing together (the differential bar locks the rockers "
                 "to the body). Cross-axle ground and the dampers are CP-R2; real part masses and prices are CP-R3.",
    }
    return res


def main():
    res = run()
    OUT.mkdir(exist_ok=True)
    (OUT / "rover2_check.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
    g, m, d = res["geometry"], res["mass"], res["drive"]
    print(f"Geometry: {g['wheel_d_mm']} mm wheels, axles {g['rear_to_middle_mm']} + {g['middle_to_front_mm']} mm, "
          f"bogie pivot {g['bogie_pivot_above_axle_mm']} mm above the axles, tray floor {g['tray_floor_z_mm']} mm, "
          f"{g['overall_length_mm']} x {g['overall_width_mm']} mm, top wheel share {g['top_wheel_share_at_step']}")
    print(f"Step: {res['max_step_mm']} (target {A['step_mm']:.0f} mm met: {res['target_met']})")
    print(f"Mass {m['total_g'] / 1000:.2f} kg (aluminium body {m['body_g']:.0f} g; the 1.5 mm steel one added "
          f"{res['mass_body_steel_1p5']['extra_g']:.0f} g in the estimate), CoM {m['com_z_mm']} mm")
    print(f"Kerb torque {d['kerb_torque_nm']} N.m, slope {d['slope_torque_nm']} N.m, need stall {d['required_stall_kgcm']} "
          f"kg.cm, no-load {d['required_no_load_rpm']} rpm -> {d['choice']['name'] if d['choice'] else 'NONE'}")
    print(f"Servo {d['steer_torque_kgcm']} kg.cm (x{d['servo_margin']}); battery {res['battery']}; tipping {res['tipping']}")
    print(f"Budget plan RM {res['budget']['plan_total_rm']} (one robot's parts RM {res['budget']['one_robot_parts_rm']})")


if __name__ == "__main__":
    main()
