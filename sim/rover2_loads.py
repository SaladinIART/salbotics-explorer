"""CP-M1 of product/rover/PLAN.md (D-033): Explorer 6 load cases and mass baseline for the weight reduction.

    python sim/rover2_loads.py   -> sim/out/rover2_loads.json and a printed summary

The owner's rule (D-033): the worst simulated case with every wheel load scaled to 3 g, stress at most yield / 2, each
part bending at most 1 mm. This file turns the CP-R2 standing cases (sim/rover2_contact.py) and the CP-R1 drive sums
(sim/rover2_check.py) into the forces and moments each structural part carries, so the FEA (CP-M3) and the topology
study (CP-M4) start from one labelled list.

1. Wheel loads: each CP-R2 case x 3. On slopes each wheel also carries its share of the slope pull (N tan 20 deg, the
   CP-R2 equal-grip rule), uphill drive, downhill braking or side grip.
2. Arm free bodies, per side, at the contact sim's own pose for each case (x forward, y left, z up; the right side
   is mirrored onto the left parts), each part in its own frame: the bogie (middle and front corners, its
   pivot), the front arm (the bogie pivot force, the knee actuator, the rocker pivot), the rear arm (rocker:
   the rear corner, the actuator, the differential link at the horn, the pivot). The actuator force follows
   from the front arm's moment about the pivot, the link force from the rear arm's. Each corner's and arm's
   own mass is carried at 3 g too, so every free body closes.
3. Corner parts (knuckle, head, head doubler, servo plate): the largest wheel load of any case x 3 straight up, with
   the motor's stall drive force, or a side load, or the servo's stall torque.
4. The body: what the arms put into the stub shafts and the differential bar, against the contents at 3 g.
5. Mass baseline: every part's CAD mass, material and thickness, which CP may lighten it, and the gap to 7.5 kg.

Quasi-static at 3 g, the body's roll (5 deg at most) left out: a first-order load list for sizing, not a
dynamic simulation. The bogie's left-over moment (the corners' own masses, which CP-R2 lumps at the body)
goes to the damper; the differential bar's left-over moment is reported.

PLC view: like turning the load-cell readings of every test into the force on each bracket bolt before sizing them.
"""
from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "sim" / "out"
CAD = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
CONTACT = json.loads((OUT / "rover2_contact.json").read_text(encoding="utf-8"))
SIZE = json.loads((OUT / "rover2_check.json").read_text(encoding="utf-8"))
_spec = importlib.util.spec_from_file_location("rover2_contact", ROOT / "sim" / "rover2_contact.py")
C2 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(C2)                                   # the CP-R2 poses (side_pose) and cases
G = 9.81
P = {k: v["value"] for k, v in CAD["inputs"].items()}
MASS = CAD["mass"]["by_part_g"]

RULE = {
    "g_factor": (3.0, "Owner (D-033): the worst simulated case with every wheel load scaled to 3 g (Assumption: bumps "
                      "and small drops)"),
    "safety_factor": (2.0, "Owner (D-033): stress at most yield / 2"),
    "max_deflection_mm": (1.0, "Owner (D-033): each part bends at most 1 mm under its worst case"),
    "target_mass_kg": (None, "Owner (D-037, amended 2026-11-28): no mass target; the CAD mass is reported (D-033's "
                                "7.5 kg and D-037's 9.1 kg are withdrawn)"),
    "mu_kerb": (0.8, "Assumption (CP-R1): rubber on a dry concrete kerb"),
    "side_factor": (0.5, "Assumption: a sideways slide into an edge at 3 g passes half the vertical load sideways "
                         "(grip of dusty ground or grass, 0.5-0.6)"),
    "servo_stall_kgcm": (11.0, "Supplier-published (retail listings): MG996R class, 11 kg.cm stall at 6 V"),
    "slope_deg": (20.0, "Owner: 20 deg slopes (the CP-R2 slope cases)"),
}
GF = RULE["g_factor"][0]

# Supplier-published minimum or typical values (ASM / MatWeb data sheets; EN 10025 for S235)
MATERIALS = {
    "5052-H32": {"yield_mpa": 193.0, "uts_mpa": 228.0, "e_gpa": 70.3, "density_g_cm3": 2.68, "nu": 0.33,
                 "use": "bent aluminium parts (heads, knuckles, and the CP-M2 body); taken for every aluminium plate "
                        "(the weaker of the two alloys allowed, D-028 / CP-E5b)",
                 "source": "Supplier-published (ASM / MatWeb typical): 5052-H32"},
    "6061-T6": {"yield_mpa": 276.0, "uts_mpa": 310.0, "e_gpa": 68.9, "density_g_cm3": 2.70, "nu": 0.33,
                "use": "flat plates may be cut from it (not bent); the rocker blocks",
                "source": "Supplier-published (ASM / MatWeb typical): 6061-T6"},
    "mild steel": {"yield_mpa": 235.0, "uts_mpa": 360.0, "e_gpa": 200.0, "density_g_cm3": 7.85, "nu": 0.29,
                   "use": "today's 1.5 mm body (CP-M2 replaces it), shafts and pins",
                   "source": "Supplier-published: S235 class minimum yield (EN 10025)"},
}
for m in MATERIALS.values():
    m["allowable_mpa"] = round(m["yield_mpa"] / RULE["safety_factor"][0], 1)

# ---------------------------------------------------------------- geometry (mirrors cad/rover/build_rover2.py)
AT, ST = P["alu_t_mm"], P["body_t_mm"]
RW, WW = P["wheel_d_mm"] / 2, P["wheel_w_mm"]
LAY = CAD["layout_mm"]
X_AX = LAY["axles_x"]
Z_AX = LAY["axle_z"]
Y_W = LAY["wheel_y"]
X_BOG, _, Z_BOG = LAY["bogie_pivot"]
Z_ROCK = LAY["rocker_pivot"][2]
Y_ROCK = LAY["rocker_pivot"][1]
Y_FRONT = LAY["front_arm_y"]
Y_BOGIE = Y_FRONT + 2 * AT + 2.0 + 18.0 + 4.0                 # band 18 wide (actuator housing), 4 mm gap: 155
Y_BAND_C = sum(LAY["actuator_damper_band_y"]) / 2
K_PT = tuple(LAY["knee_pins_xz"]["front_arm"])                # actuator pin on the front arm (x, z)
A_PT = tuple(LAY["knee_pins_xz"]["rear_arm"])                 # actuator pin on the rear arm
Z_TOP = P["tray_floor_z_mm"] + P["body_h_mm"]
Z_LINK = Z_TOP + ST + 25.0 - 8.0                              # rod-end ball centres (horn and bar ends)
Y_LINK = Y_ROCK - 4.0
X_DIFF = 60.0
Z_BAR = Z_TOP + P["deck_t_mm"] + 5.0 + 2.0                  # CP-M11: on the 1.5 mm deck
Y_DROP = Y_W - WW / 2 - 5.0 - AT                              # knuckle drop plate inner face (motor face)
Z_KN_TOP = RW * 2 + 12.0
Z_HD_DBL = Z_KN_TOP + AT + 2.0
Z_HEAD = Z_HD_DBL + AT
Z_SEAT = LAY["kingpin"]["seat_z"]                             # middle of the two 608 (CP-P1f, 156.5)
Z_SPLATE = Z_HEAD + AT + 20.0
ARM_BOLT_Z = {"R": 178.0, "M": 174.0, "F": 174.0}
HEAD_FACE = {"R": Y_ROCK + AT, "M": Y_BOGIE + AT, "F": Y_BOGIE + AT}
ARM_MID_Y = {"rocker": Y_ROCK + AT / 2, "front_arm": Y_FRONT + AT / 2, "bogie": Y_BOGIE + AT / 2}
HD = {"so_x": 18.0, "so_y": 16.0, "lock_x": 17.0}
SRV = P["servo"]


def v_add(*vs):
    return [sum(c) for c in zip(*vs)]


def v_scale(v, s):
    return [c * s for c in v]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def moment(point, about, force):
    """Moment (N.m) of a force (N) at point (mm) about a point (mm)."""
    r = [(p - q) / 1000.0 for p, q in zip(point, about)]
    return cross(r, force)


def rnd(v, n=2):
    return [round(c, n) for c in v]


def load(at, point, force, mom=(0.0, 0.0, 0.0)):
    return {"at": at, "point_mm": rnd(point, 1), "force_n": rnd(force), "moment_nm": rnd(mom, 3)}


# ---------------------------------------------------------------- masses carried at 3 g
def per(name, n):
    return MASS.get(name, 0.0) / n


CORNER_PARTS = {"knuckle": 6, "motor": 6, "motor_shaft": 6, "hub": 6, "wheel": 6, "kingpin": 6, "kingpin_nut": 6,
                "spacer_kingpin": 6, "head": 6, "head_doubler": 6, "head_pad": 6, "bearing_head_a": 6, "bearing_head_b": 6,
                "fast_kn_F_J10": 2, "fast_kn_R_J10": 2}
STEER_PARTS = {"servo": 4, "servo_plate": 4, "standoffs": 4, "horn": 4, "steer_clamp": 4, "fast_kn_F_J38": 2, "fast_kn_R_J38": 2}
CORNER_G = sum(per(k, n) for k, n in CORNER_PARTS.items())
STEER_G = sum(per(k, n) for k, n in STEER_PARTS.items())
ARM_G = {
    "rocker": sum(per(k, 2) for k in ("rocker", "rocker_doubler", "rocker_ring", "bearing_rocker_a", "bearing_rocker_b",
                                      "fast_rocker_J03", "fast_rocker_J06", "fast_rocker_J08", "fast_rocker_J13",
                                      "fast_rocker_J14", "pin_knee_rear", "spacer_knee_rear", "link", "horn_ball")),
    "front_arm": sum(per(k, 2) for k in ("front_arm", "front_doubler", "front_ring", "bearing_front_a", "bearing_front_b",
                                         "fast_front_J04", "fast_front_J14", "fast_front_J15", "pin_knee_front", "spacer_knee_front",
                                         "pin_damper_top", "actuator", "damper")),
    "bogie": sum(per(k, 2) for k in ("bogie", "bogie_ring_in", "bogie_ring_out", "bearing_bogie_a", "bearing_bogie_b", "bogie_bolt",
                                     "bogie_nut", "sensor_cap_bogie", "pin_damper_bottom",
                                     "fast_bogie_J05", "fast_bogie_J07", "fast_bogie_J08", "fast_bogie_J09",
                                     "fast_bogie_J10", "fast_bogie_J13", "fast_bogie_J15")),
}
ARM_CG = {  # Calculated (rough centroid): halfway along each arm
    "rocker": ((X_AX["R"] / 2, ARM_MID_Y["rocker"], (Z_ROCK + ARM_BOLT_Z["R"]) / 2)),
    "front_arm": ((X_BOG / 2, ARM_MID_Y["front_arm"], (Z_ROCK + Z_BOG) / 2)),
    "bogie": ((X_BOG, ARM_MID_Y["bogie"], (Z_BOG + ARM_BOLT_Z["M"]) / 2)),
}
TOTAL_G = CAD["mass"]["total_g"]


LUMPED = {"on": False}                                         # True: every mass at the body (the CAD knee model)


def corner_g(c):
    if LUMPED["on"]:
        return 0.0
    return CORNER_G + (STEER_G if c in "RF" else 0.0)


def arm_g(k):
    return 0.0 if LUMPED["on"] else ARM_G[k]


SIDE_G = sum(corner_g(c) for c in "RMF") + sum(ARM_G.values())
BODY_G = TOTAL_G - 2 * SIDE_G


# ---------------------------------------------------------------- wheel loads per case (x 3)


def rot2(v, a):
    """Turn a vector (or a moment) about y by a (rad, nose up +, the contact sim's convention): x and z change."""
    c, s_ = math.cos(a), math.sin(a)
    return [v[0] * c - v[2] * s_, v[1], v[0] * s_ + v[2] * c]


def to_part(q, origin_w, origin_rest, ang):
    """A contact-sim side-view point (x, z in m, posed) in a part's rest frame (x, z in mm)."""
    d = rot2([(q[0] - origin_w[0]) * 1000.0, 0.0, (q[1] - origin_w[1]) * 1000.0], -ang)
    return origin_rest[0] + d[0], origin_rest[1] + d[2]


def arm_free_bodies(sp, wf, g_w, theta):
    """One side's arm free bodies at the contact sim's pose sp (rocker angle psi, bogie angle phi; body pitch theta).
    wf: corner -> ground force on the wheel (N, ground frame, x 3); g_w: the weight's direction (ground frame).
    Each part is worked in its own rest frame: the rocker's (rear and front arms) or the bogie's."""
    psi, phi = sp["psi"], sp["phi"]
    frame = {"R": psi, "M": phi, "F": phi}
    org = {"R": (sp["P"], (0.0, Z_ROCK)), "M": (sp["B"], (X_BOG, Z_BOG)), "F": (sp["B"], (X_BOG, Z_BOG))}

    def wt(gm, ang):
        return v_scale(rot2(g_w, -ang), gm / 1000.0 * G * GF)

    corner = {}
    for k, c in enumerate("RMF"):
        ow, orr = org[c]
        cx, cz = to_part(sp["contacts"][k], ow, orr, frame[c])
        cp = (cx, Y_W, cz)
        kp = (X_AX[c], Y_W, Z_SEAT)
        hb = (X_AX[c], HEAD_FACE[c], ARM_BOLT_Z[c])
        f_w, f_g = rot2(wf[c], -frame[c]), wt(corner_g(c), frame[c])
        corner[c] = {"bolts": hb, "contact": cp, "force": v_add(f_w, f_g),
                     "moment": v_add(moment(cp, hb, f_w), moment(kp, hb, f_g))}

    # bogie (its own frame): middle and front corners, own weight; the y-moment left over goes to the damper / stops
    bp = (X_BOG, ARM_MID_Y["bogie"], Z_BOG)
    w_b = wt(arm_g("bogie"), phi)
    f_b = v_add(corner["M"]["force"], corner["F"]["force"], w_b)
    m_b = v_add(corner["M"]["moment"], moment(corner["M"]["bolts"], bp, corner["M"]["force"]),
                corner["F"]["moment"], moment(corner["F"]["bolts"], bp, corner["F"]["force"]),
                moment(ARM_CG["bogie"], bp, w_b))
    bogie = {"loads": [load("corner M head bolts", corner["M"]["bolts"], corner["M"]["force"], corner["M"]["moment"]),
                       load("corner F head bolts", corner["F"]["bolts"], corner["F"]["force"], corner["F"]["moment"]),
                       load("own weight", ARM_CG["bogie"], w_b)],
             "support": load("bogie pivot (reaction)", bp, v_scale(f_b, -1), v_scale(m_b, -1)),
             "damper_moment_nm": round(m_b[1], 3), "pose_deg": round(math.degrees(phi - psi), 1)}

    # front arm (rocker frame): the bogie pivot force turned into this frame, the actuator at K, own weight
    rel = phi - psi
    f_bi, m_bi = rot2(f_b, rel), rot2(m_b, rel)
    rp_f = (0.0, ARM_MID_Y["front_arm"], Z_ROCK)
    kp3 = (K_PT[0], Y_BAND_C, K_PT[1])
    ap3 = (A_PT[0], Y_BAND_C, A_PT[1])
    u = [ap3[0] - kp3[0], 0.0, ap3[2] - kp3[2]]
    lu = math.hypot(u[0], u[2])
    u = [u[0] / lu, 0.0, u[2] / lu]                             # actuator line, K -> A (on the front arm: + = pulled)
    bog_in = (X_BOG, ARM_MID_Y["front_arm"], Z_BOG)
    w_f = wt(arm_g("front_arm"), psi)
    m_ext = v_add(moment(bog_in, rp_f, f_bi), m_bi, moment(ARM_CG["front_arm"], rp_f, w_f))
    act = -m_ext[1] / moment(kp3, rp_f, u)[1]                   # tension (+) or compression (-) in the actuator
    f_act_front = v_scale(u, act)
    f_f = v_add(f_bi, w_f, f_act_front)
    m_f = v_add(m_ext, moment(kp3, rp_f, f_act_front))
    front = {"loads": [load("bogie pivot", bog_in, f_bi, m_bi), load("knee actuator pin", kp3, f_act_front),
                       load("own weight", ARM_CG["front_arm"], w_f)],
             "support": load("rocker pivot bearings (reaction)", rp_f, v_scale(f_f, -1), v_scale(m_f, -1)),
             "actuator_n": round(act, 2)}

    # rear arm (rocker frame): rear corner, the actuator's other end, own weight, the differential link at the horn.
    # The link runs along the body's x (its bar end is fixed in the body), so in this frame it is turned by -(psi-theta)
    rp_r = (0.0, ARM_MID_Y["rocker"], Z_ROCK)
    w_r = wt(arm_g("rocker"), psi)
    f_act_rear = v_scale(f_act_front, -1)
    lk = (0.0, Y_LINK, Z_LINK)
    ul = rot2([1.0, 0.0, 0.0], -(psi - theta))
    m_ext = v_add(corner["R"]["moment"], moment(corner["R"]["bolts"], rp_r, corner["R"]["force"]),
                  moment(ap3, rp_r, f_act_rear), moment(ARM_CG["rocker"], rp_r, w_r))
    link = -m_ext[1] / moment(lk, rp_r, ul)[1]
    f_link = v_scale(ul, link)
    f_r = v_add(corner["R"]["force"], f_act_rear, w_r, f_link)
    m_r = v_add(m_ext, moment(lk, rp_r, f_link))
    rear = {"loads": [load("corner R head bolts", corner["R"]["bolts"], corner["R"]["force"], corner["R"]["moment"]),
                      load("knee actuator pin", ap3, f_act_rear), load("own weight", ARM_CG["rocker"], w_r),
                      load("differential link at the horn", lk, f_link)],
            "support": load("rocker pivot bearings (reaction)", rp_r, v_scale(f_r, -1), v_scale(m_r, -1)),
            "link_n": round(link, 2), "pose_deg": round(math.degrees(psi - theta), 1)}
    # into the body (body frame: turned by psi - theta): the arms' pivot forces on the stub shaft, the link on the bar
    tb = psi - theta
    body_in = {"stub_shaft_rear": load("rear arm on the stub shaft", rp_r, rot2(f_r, tb), rot2(m_r, tb)),
               "stub_shaft_front": load("front arm on the stub shaft", rp_f, rot2(f_f, tb), rot2(m_f, tb)),
               "link_on_bar": load("link on the bar end", (X_DIFF, Y_LINK, Z_LINK), [-link, 0.0, 0.0])}
    return {"bogie": bogie, "front_arm": front, "rocker": rear, "body_in": body_in,
            "contacts_mm": {c: rnd(corner[c]["contact"], 1) for c in "RMF"}}


def body_case(sides, g_body):
    """The body: both sides' stub-shaft forces and links, against the contents' weight at 3 g."""
    def mir(l):                                                 # right side back to the robot frame (y -> -y)
        p, f, m = l["point_mm"], l["force_n"], l["moment_nm"]
        return load(l["at"].replace("arm on", "arm (right) on").replace("link on", "right link on"),
                    (p[0], -p[1], p[2]), (f[0], -f[1], f[2]), (-m[0], m[1], -m[2]))
    ins = list(sides["left"]["body_in"].values()) + [mir(l) for l in sides["right"]["body_in"].values()]
    f = v_add(*[l["force_n"] for l in ins])
    w_vec = v_scale(g_body, (TOTAL_G if LUMPED["on"] else BODY_G) / 1000.0 * G * GF)
    l_l, l_r = sides["left"]["body_in"]["link_on_bar"], mir(sides["right"]["body_in"]["link_on_bar"])
    # the bar turns freely about z at its pivot: the two link forces must give no moment about it
    bar_m = (l_l["point_mm"][1] * -l_l["force_n"][0] + l_r["point_mm"][1] * -l_r["force_n"][0]) / 1000.0
    lever = (Z_LINK - Z_ROCK) / 1000.0
    torque = max(abs(sides[sd]["rocker"]["loads"][0]["force_n"][2]) * abs(X_AX["R"]) / 1000.0 for sd in sides)
    return {"loads": ins, "contents_weight_n": rnd(w_vec),
            "residual_force_n": rnd(v_add(f, w_vec)),
            "bar_moment_residual_nm": round(bar_m, 3),
            "rocker_torque_mismatch_nm": round(abs(l_l["force_n"][0] - l_r["force_n"][0]) * lever, 3),
            "rocker_torque_mismatch_share": round(abs(l_l["force_n"][0] - l_r["force_n"][0]) * lever / torque, 3),
            "bar_pivot": load("bar pivot on the deck (reaction)", (X_DIFF, 0.0, Z_BAR),
                              [-(l_l["force_n"][0] + l_r["force_n"][0]), 0.0, 0.0])}


def arm_cases(only=None, push=None):
    """push (CP-P2 run 3): {side: {corner: +1 out / -1 in}}: that wheel also takes side_factor x its 3 g load sideways."""
    cases = {}
    for name, (h, sx_deg, sy_deg) in C2.cases().items():
        if only is not None and name != only:
            continue
        c = CONTACT["cases"][name]
        if not c["ok"]:
            continue                                            # a case CP-R2 already rules out (a wheel lifts)
        al, be = math.radians(sx_deg), math.radians(sy_deg)
        kx, ky = math.tan(al), math.tan(be)
        g_w = [-math.sin(al) * math.cos(be), -math.sin(be), -math.cos(al) * math.cos(be)]
        poses = {"left": C2.side_pose(*h[:3]), "right": C2.side_pose(*h[3:])}
        theta = (poses["left"]["psi"] + poses["right"]["psi"]) / 2
        sides, wfs = {}, {}
        for s, i0, sg in (("left", 0, 1.0), ("right", 3, -1.0)):   # right mirrored onto the left parts (y -> -y)
            wf = {cc: v_scale([kx * n, sg * ky * n, n], GF) for cc, n in zip("RMF", c["loads_n"][i0:i0 + 3])}
            for cc, d in ((push or {}).get(s) or {}).items():
                wf[cc] = [wf[cc][0], wf[cc][1] + d * RULE["side_factor"][0] * wf[cc][2], wf[cc][2]]
            gw = [g_w[0], sg * g_w[1], g_w[2]]
            sides[s] = arm_free_bodies(poses[s], wf, gw, theta)
            wfs[s] = {k: rnd(v) for k, v in wf.items()}
        cases[name] = {"wheel_forces_n": wfs, "body_pitch_deg": round(math.degrees(theta), 1), "sides": sides,
                       "body": body_case(sides, rot2(g_w, -theta))}
    return cases


# ---------------------------------------------------------------- corner parts
def corner_cases():
    loads = [n for c in CONTACT["cases"].values() if c["ok"] for n in c["loads_n"]]
    for ph in SIZE["drive"]["kerb"].values():
        loads += ph["wheel_normals_n"]
    n_max = max(loads)
    n_d = n_max * GF
    stall_nm = SIZE["drive"]["choice"]["stall_kgcm_at_pack"] * G / 100.0
    t_stall = min(stall_nm / (RW / 1000.0), RULE["mu_kerb"][0] * n_d)
    s_d = RULE["side_factor"][0] * n_d
    tz = RULE["servo_stall_kgcm"][0] * G / 100.0
    wheel = {"vertical": [0.0, 0.0, n_d],
             "drive forward": [t_stall, 0.0, n_d], "drive back": [-t_stall, 0.0, n_d],
             "side outward": [0.0, s_d, n_d], "side inward": [0.0, -s_d, n_d],
             "steer at servo stall": [0.0, 0.0, n_d]}
    out = {}
    for c in "RMF":
        kx = X_AX[c]
        cp = (kx, Y_W, 0.0)
        face = (kx, Y_DROP, Z_AX)                                # motor boss in the knuckle's drop plate
        kpin = (kx, Y_W, Z_KN_TOP + AT / 2)
        seat = (kx, Y_W, Z_SEAT)
        bolts = (kx, HEAD_FACE[c], ARM_BOLT_Z[c])
        so = [(kx + sx * HD["so_x"], Y_W + sy * HD["so_y"], Z_HEAD + AT) for sx in (-1, 1) for sy in (-1, 1)]
        cc = {}
        for case, f in wheel.items():
            steer = case.startswith("steer") and c in "RF"
            if case.startswith("steer") and not steer:
                continue                                         # middle corners do not steer
            m_steer = [0.0, 0.0, tz if steer else 0.0]
            m_face = v_add(moment(cp, face, f), v_scale(m_steer, -1))   # the stuck wheel holds the servo's torque
            kn = {"loads": [load("motor boss (wheel force through the motor)", face, f, m_face)],
                  "support": load("kingpin hole and lock screws", kpin, v_scale(f, -1),
                                  v_scale(moment(cp, kpin, f), -1))}
            if steer:
                kn["loads"].append(load("servo torque into the kingpin", kpin, [0, 0, 0], m_steer))
            hd = {"loads": [load("kingpin bearing seat", seat, f, moment(cp, seat, f))],
                  "support": load("two head-to-arm bolts", bolts, v_scale(f, -1),
                                  v_scale(v_add(moment(cp, bolts, f), [0, 0, -tz if steer else 0.0]), -1))}
            if steer:
                hd["loads"].append(load("servo reaction through the 4 standoffs", (kx, Y_W, Z_HEAD + AT), [0, 0, 0],
                                        [0, 0, -tz]))
            e = {"knuckle": kn, "head": hd,
                 "head_doubler": {"note": "shares the bearing seat with the head: the head + doubler stack is checked "
                                          "together in CP-M3 under the head's loads"}}
            if steer:
                sx = kx + (1 if c == "R" else -1) * SRV["spline_off"]
                e["servo_plate"] = {"loads": [load("servo ear screws (stall reaction)", (sx, Y_W, Z_SPLATE + AT),
                                                   [0, 0, 0], [0, 0, -tz])],
                                    "support": {"at": "4 standoffs", "points_mm": [rnd(p, 1) for p in so]}}
            cc[case] = e
        out[c] = cc
    return {"n_max_static_n": round(n_max, 2), "n_design_n": round(n_d, 2),
            "drive_force_n": round(t_stall, 2), "drive_limit": "motor stall" if t_stall < RULE["mu_kerb"][0] * n_d
            else "grip", "side_force_n": round(s_d, 2), "servo_torque_nm": round(tz, 3),
            "_note": "Calculated: the largest standing wheel load of any CP-R2 case or CP-R1 kerb phase x 3, on every "
                     "corner; the drive force is the 70:1 motor's stall at the pack on a 65 mm wheel (or grip, if "
                     "lower)", "corners": out}


# ---------------------------------------------------------------- mass baseline
SCOPE = {  # part -> (material, thickness mm, CP that may lighten it)
    "tray": ("5052-H32", ST, "CP-M2 (2 mm 5052, done), then CP-M6 pockets"),
    "deck": ("5052-H32", P["deck_t_mm"], "CP-M2 (2 mm 5052), CP-M11 (1.5 mm, done)"),
    "deck_hatch": ("5052-H32", 2.0, "CP-M6"),
    "wall_doubler": ("5052-H32", ST, "CP-M2 (2 mm 5052, done)"),
    "head": ("5052-H32", 3.0, "CP-M10"), "head_doubler": ("5052-H32", 6.0, "CP-M10"), "head_pad": ("5052-H32", 6.0, "CP-P2"),
    "knuckle": ("5052-H32", AT, "CP-M5"),
    "rocker": ("5052-H32", AT, "CP-M6"), "front_arm": ("5052-H32", AT, "CP-M6"), "bogie": ("5052-H32", AT, "CP-M6"),
    "rocker_doubler": ("5052-H32", AT, "CP-M6"), "front_doubler": ("5052-H32", AT, "CP-M6"),
    "bogie_ring_in": ("5052-H32", 10.0, "CP-P2"), "bogie_ring_out": ("5052-H32", 10.0, "CP-P2"), "servo_plate": ("5052-H32", AT, "CP-M6"),
    "rocker_block": ("6061-T6", 20.0, "CP-P2"), "diff_bar": ("5052-H32", AT, "CP-M6"),
    "elec_shelf": ("5052-H32", None, "CP-M6"), "battery_tray": ("5052-H32", 1.5, "CP-M6"),
    "diff_bracket": ("5052-H32", None, "CP-M6"),
}
BASELINE_D033 = {"total_g": 9432.4, "body_steel_g": 2665.1,
                 "_label": "Calculated (CP-M1, commit 3d9ab06): the CAD before CP-M2, 1.5 mm mild steel body"}
AFTER_POCKETS_G = 9727.2                                      # Calculated (CP-M6, commit 8c964a4)
BASELINE_POCKETS = {"total_g": 10020.3,
                    "_label": "Calculated (CP-M4, commit f6511c9): the CAD before the pockets, after the CP-M3b/c "
                              "stiffening (thicker heads and knuckles, box tube arms)"}


D033_REF_G = 7500.0                                          # D-033 (withdrawn by D-037): reference only


def baseline():
    parts = {}
    for k, g in sorted(MASS.items(), key=lambda kv: -kv[1]):
        if k in SCOPE:
            mat, t, cp = SCOPE[k]
            parts[k] = {"mass_g": g, "material": mat, "t_mm": t, "lightened_by": cp}
    body = sum(MASS[k] for k in ("tray", "deck", "wall_doubler"))
    ref = D033_REF_G
    alu = sum(v["mass_g"] for v in parts.values())
    return {"total_g": round(TOTAL_G, 1), "target_g": None, "d033_reference_g": ref, "over_d033_g": round(TOTAL_G - ref, 1),
            "in_scope": parts, "body_g": round(body, 1), "before_cp_m2": BASELINE_D033,
            "change_since_cp_m1_g": round(TOTAL_G - BASELINE_D033["total_g"], 1),
            "before_pockets": BASELINE_POCKETS,
            "saved_by_pockets_g": round(BASELINE_POCKETS["total_g"] - AFTER_POCKETS_G, 1),
            "change_since_pockets_g": round(TOTAL_G - AFTER_POCKETS_G, 1),     # D-037: wheels, heads, deck
            "aluminium_in_scope_g": round(alu, 1),
            "stiffness_body_vs_1p5_steel": round((MATERIALS["5052-H32"]["e_gpa"] * ST ** 3)
                                                  / (MATERIALS["mild steel"]["e_gpa"] * 1.5 ** 3), 3),
            "_label": "Calculated: CAD masses (cad/rover/out/rover2_checks.json); no target since D-037 (amended): "
                      "over_d033_g is the mass over D-033's withdrawn 7.5 kg, for reference only; "
                      "aluminium_in_scope_g sums the plate parts listed in in_scope"}


def run():
    arms = arm_cases()
    LUMPED["on"] = True
    lumped = arm_cases()                                         # CP-R2's own mass model: every mass at the body
    LUMPED["on"] = False
    corners = corner_cases()
    env, closure = {}, []
    for set_name, cs in (("distributed", arms), ("lumped", lumped)):
        for name, c in cs.items():
            for s in ("left", "right"):
                sd = c["sides"][s]
                env.setdefault("actuator_n", []).append(abs(sd["front_arm"]["actuator_n"]))
                env.setdefault("link_n", []).append(abs(sd["rocker"]["link_n"]))
                env.setdefault("damper_moment_nm", []).append(abs(sd["bogie"]["damper_moment_nm"]))
                env.setdefault("rocker_pivot_n", []).append(math.hypot(*sd["rocker"]["support"]["force_n"]))
                env.setdefault("front_pivot_n", []).append(math.hypot(*sd["front_arm"]["support"]["force_n"]))
                env.setdefault("bogie_pivot_n", []).append(math.hypot(*sd["bogie"]["support"]["force_n"]))
            if set_name == "distributed":
                env.setdefault("rocker_torque_mismatch_share", []).append(c["body"]["rocker_torque_mismatch_share"])
            else:
                closure.append(max(c["body"]["rocker_torque_mismatch_share"],
                                   abs(c["sides"]["left"]["bogie"]["damper_moment_nm"]),
                                   abs(c["sides"]["right"]["bogie"]["damper_moment_nm"])))
    envelope = {k: round(max(v), 2) for k, v in env.items()}
    envelope["lumped_closure_worst"] = round(max(closure), 4)
    act_rated = P["actuator"]["force_n"]
    envelope["actuator_vs_rated"] = round(envelope["actuator_n"] / act_rated, 3)
    envelope["actuator_3g_from_cad_n"] = round(GF * CAD["knee_lift"]["actuator"]["force_max_n"], 1)
    envelope["actuator_design_n"] = max(envelope["actuator_n"], envelope["actuator_3g_from_cad_n"])
    # the CAD knee model (every mass at the body, flat, rest pose): the same free bodies with the masses lumped
    flat = lumped["flat"]["sides"]["left"]["front_arm"]["actuator_n"]
    table = CAD["knee_lift"]["actuator"]["table_knee_len_dh_force"]
    at_rest = min(table, key=lambda r: abs(r[0]))
    envelope["lumped_flat_actuator_n"] = round(abs(flat), 2)
    envelope["cad_rest_actuator_3g_n"] = round(GF * at_rest[3], 2)
    res = {"rule": {k: {"value": v, "source": s} for k, (v, s) in RULE.items()},
           "materials": MATERIALS,
           "carried_masses_g": {"corner_steered": round(corner_g("R"), 1), "corner_middle": round(corner_g("M"), 1),
                                "arms_per_side": {k: round(v, 1) for k, v in ARM_G.items()},
                                "body": round(BODY_G, 1), "total": round(TOTAL_G, 1)},
           "envelope": envelope,
           "corner_cases": corners,
           "arm_cases": arms,
           "arm_cases_lumped": lumped,
           "mass_baseline": baseline(),
           "_note": "Calculated, first order: the CP-R2 poses and loads, quasi-static at 3 g. arm_cases carry each "
                    "corner's and arm's own mass where it is; arm_cases_lumped put every mass at the body as CP-R2 does "
                    "(those close exactly); design each part to the worse of the two. "
                    "The knee pins are designed to the larger of the free-body actuator force and 3 x the CAD's worst knee force "
                    "(actuator_design_n). Points in mm on the left side (x forward, y left, z up); right-side cases are mirrored onto the "
                    "left parts. Forces in N on the part, moments in N.m about the given point."}
    OUT.mkdir(exist_ok=True)
    (OUT / "rover2_loads.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
    return res


if __name__ == "__main__":
    r = run()
    cc, e, b = r["corner_cases"], r["envelope"], r["mass_baseline"]
    print(f"Wheel: {cc['n_max_static_n']} N worst standing -> {cc['n_design_n']} N at 3 g; drive "
          f"{cc['drive_force_n']} N ({cc['drive_limit']}); side {cc['side_force_n']} N; servo {cc['servo_torque_nm']} N.m")
    print(f"Arms (all cases x 3): actuator {e['actuator_n']} N ({e['actuator_vs_rated']} of rated); link "
          f"{e['link_n']} N; pivots rear {e['rocker_pivot_n']} / front {e['front_pivot_n']} / bogie "
          f"{e['bogie_pivot_n']} N; damper moment {e['damper_moment_nm']} N.m; rocker torque mismatch "
          f"{e['rocker_torque_mismatch_share']}; knee pins designed to {e['actuator_design_n']} N (lumped check "
          f"{e['lumped_flat_actuator_n']} vs CAD {e['cad_rest_actuator_3g_n']} N)")
    print(f"Mass {b['total_g']} g (body {b['body_g']} g; {b['change_since_cp_m1_g']:+} g since CP-M1, "
          f"{b['saved_by_pockets_g']} g saved by the pockets, {b['change_since_pockets_g']:+} g since); no mass "
          f"target (D-037), {b['over_d033_g']} g over D-033's withdrawn {b['d033_reference_g']} g; "
          f"{b['aluminium_in_scope_g']} g of aluminium in scope")
