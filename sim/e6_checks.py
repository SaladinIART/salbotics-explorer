"""Explorer 6 engineering checks in MuJoCo (CP-V10, D-040): the moving robot against the paper sums.

    python sim/e6_checks.py          -> sim/out/e6_checks.json and product/rover/E6_SIM_CHECKS.md (about 15 min, six
                                        programs side by side)
    python sim/e6_checks.py --report -> only rewrite the report from the JSON

Model: sim/explorer6/explorer6.xml (CP-V9, from the CAD), with the wheel speed actuators swapped for torque motors
driven here by the firmware's own DC motor model (drive_link.h MotorModel: Pololu 37D 70:1 at 12 V) behind a speed
loop and the MDD3A's 3 A limit. Corners: the CP-V9 position servos. Knees: the CP-V9 speed servos, holding.

Owner grill (2026-12-06):
  1. Coast drag: gearbox friction from the no-load current (Calculated) plus 2 % tyre rolling resistance (Assumption),
     each coast also at x0.5 and x2 of that drag. Bench S8.12 measures the real value.
  2. After an e-stop the drivers are dead (D-042), so the motors are open circuit: no back-EMF braking. Each e-stop run
     is repeated with a dynamic brake (each motor shorted through 0 ohm or 1 ohm by relay contacts when K1 drops),
     a proposal only: no hardware changes here.
  3. Wheels: DC motor + 3 A limit + speed loop (not the ideal actuator).
  4. Kerb climb and drop at 0.15 m/s (Kerb setup, Owner) and 0.50 m/s (misuse: Kerb not selected); grip 0.8
     (Assumption, CP-R1 rubber on dry concrete), one climb at 0.5 (wet or dusty).
  5. E-stop in each setup: Flat 0.50, Rough 0.35 over 30 mm bumps, Slope 0.25 down 20 deg (and from rest, and from
     0.50), Kerb 0.15 half way up; Flat and Slope also in the tightest arc. Steering limp (0.05 N.m backdrive
     friction, Assumption); knees held by the L16 lead screw (Assumption, bench S8.11).
Every result runs at two time steps, the second half the first; the two must agree within 10 % (or a small absolute band).
The e-stop runs need finer steps (0.5 and 0.25 ms; the tightest turn on the slope 0.25 and 0.125 ms) and strict dry friction (noslip): with MuJoCo's soft friction a held
steering joint creeps, the limp front wheels turned outwards and braked the robot (found 2026-12-29).
On the slope the worst case counts (Owner, 2026-12-29): each run starts from several small wheel angles, because how soon the
limp wheels turn out, and so where it stops by itself, hangs on angles and friction that only the real parts can show.
All results are Simulated. Contact is MuJoCo's soft contact (default solref 0.02 s), not a tyre model.
PLC view: the commissioning dry run on the simulator: every interlock case driven once, the readings logged, the
pass rule written next to each reading before the run.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODEL_DIR = ROOT / "sim" / "explorer6"
OUT = ROOT / "sim" / "out"
REPORT = ROOT / "product" / "rover" / "E6_SIM_CHECKS.md"
LINKS = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_links.json").read_text(encoding="utf-8"))
CONTACT = json.loads((OUT / "rover2_contact.json").read_text(encoding="utf-8"))
G = 9.81

# ------------------------------------------------------------------ inputs (value, label)
RATED_V, STALL_A, NO_LOAD_A, NO_LOAD_RPM = 12.0, 5.5, 0.2, 150.0     # drive_link.h MotorModel (Supplier-published)
R_OHM = RATED_V / STALL_A
NO_LOAD_GEAR = 70.0                                                    # Supplier-published: 70:1 gearbox
KE = (RATED_V - NO_LOAD_A * R_OHM) / NO_LOAD_RPM * 60.0 / (2 * math.pi)  # V.s/rad at the wheel
A = {
    "motor": ({"rated_v": RATED_V, "stall_a": STALL_A, "no_load_a": NO_LOAD_A, "no_load_wheel_rpm": NO_LOAD_RPM},
              "Supplier-published: Pololu 37D 70:1 12 V, as drive_link.h MotorModel"),
    "ke_v_s_rad": (round(KE, 4), "Calculated: (12 V - 0.2 A x R) / 150 rpm, at the wheel"),
    "kt_nm_a": (round(1.40 / 3.0, 4), "Calculated (bench S2.7): 1.40 N.m at the MDD3A's 3 A, gearbox losses included"),
    "current_limit_a": (3.0, "Supplier-published: MDD3A continuous (E6_MOTION every setup)"),
    "gear_drag_nm": (round(KE * NO_LOAD_A, 4), "Calculated: the no-load current's torque, ke x 0.2 A, at each wheel"),
    "rotor_kgm2": (2.5e-6, "Assumption: 37D motor rotor (about 50 g of iron and copper, 10 mm radius; not published)"),
    "tyre_n_per_mm": (20.0, "Assumption: a 130 mm rubber crawler tyre, about 1 mm squash at its 20 N share; damping "
                            "ratio 0.5 on a 2 kg wheel share. Drops run with it and with MuJoCo's default contact (0.02 s time "
                            "constant, fully damped)"),
    "rolling_crr": (0.02, "Assumption: rubber tyre on concrete, 2 % of the wheel load"),
    "drag_sweep": ([0.5, 1.0, 2.0], "Owner (grill): each coast at x0.5, x1 and x2 of the drag"),
    "brake_ohm": ([0.0, 1.0], "Owner (grill): proposed dynamic brake, each motor shorted through 0 or 1 ohm"),
    "servo_limp_nm": (0.05, "Assumption: MG996R gear train back-driven unpowered"),
    "accel_mps2": (0.5, "Design: firmware kMoveAccel (rover_config.h)"),
    "mu": (0.8, "Assumption (CP-R1): rubber on a dry concrete kerb"),
    "mu_wet": (0.5, "Assumption: a wet or dusty kerb"),
    "kerb_mm": (150.0, "Owner: 150 mm kerb"),
    "slope_deg": (20.0, "Owner: the 20 deg design slope (Slope setup)"),
    "bump_mm": (30.0, "Assumption (CP-R2): a 30 mm root or stone, here 80 mm long, every 0.6 m"),
    "speeds_mps": ({"flat": 0.50, "rough": 0.35, "slope": 0.25, "kerb": 0.15}, "Owner/Assumption: E6_MOTION setups"),
    "stall_ms": ({"flat": 500, "rough": 800, "slope": 500, "kerb": 1500}, "Owner/Assumption: E6_MOTION wheel_stall_ms per setup"),
    "load_filter_ms": (10.0, "Assumption: the tyre and the arms pass no spike shorter than 10 ms; peaks averaged over it"),
    "g_rule": (3.0, "Owner (D-033): every wheel load at most 3 x its static load"),
    "knee_lever_mm": (47.2, "Calculated (CAD): the L16's least lever about the knee"),
    "knee_hold_worst_n": (107.4, "Calculated (E6_SAFETY section 2): L16 force at rest on raised knees"),
    "bench_ramp_mm": (1200.0, "Design (E6_BENCH_KIT): the 20 deg ramp deck, 1200 mm"),
    "timestep_s": ([0.002, 0.001], "Design: each run at 2 ms and halved"),
    "kerb_drop_share_of_step": (0.5, "Design: the drop off the kerb runs at half of timestep_s; at 2 ms the longest wheel in the air read 0.78 s, at 1 and 0.5 ms 1.03 s"),
    "estop_timestep_s": ([0.0005, 0.00025], "Design: the e-stop runs; at 2 ms the flat turn stopped 11 % short of its value at 0.125 ms"),
    "slope_turn_timestep_s": ([0.00025, 0.000125], "Design: the tightest turn on the slope; its speed after 1 s settles only here (0.555, 0.617, 0.614 m/s "
                                                   "at 0.5, 0.25, 0.125 ms)"),
    "noslip": (20, "Design: MuJoCo's strict dry friction, passes a step, e-stop runs only"),
    "start_deg": ({"as driven": [0, 0, 0, 0], "front out 0.5": [0, 0.5, 0, -0.5], "front out 2": [0, 2, 0, -2], "front in 2": [0, -2, 0, 2],
                   "mixed 2": [2, 2, -2, 2]}, "Assumption: servo and linkage play up to 2 deg (rl fl rr fr, + = left), added at the e-stop on "
                                              "the slope; to be measured"),
    "unseen": ({"starts": 8, "deg": 2.0, "seed": 2913}, "Design: random starts that are not among those above; none may be more than 10 % worse"),
    "agree": (0.10, "Design: the two timesteps agree within 10 % (or the absolute band of each result)"),
}
WHEELS = [f"wheel_{c}{s}" for s in "LR" for c in "RMF"]       # rl ml fl rr mr fr, the firmware's order
CORNERS = ["corner_RL", "corner_FL", "corner_RR", "corner_FR"]
R_W = LINKS["wheel"]["d_mm"] / 2000.0
LAY = {"x": {c: LINKS["links"][f"wheel_{c}L"]["joint"]["origin_mm"][0] / 1000.0 for c in "RMF"},
       "y": LINKS["links"]["wheel_ML"]["joint"]["origin_mm"][1] / 1000.0}
KP, KI = 2.0, 10.0                                            # Design: V per rad/s, V per rad (stand-in for CP-V11)
KICK = 0.10                                                   # floor pads sit on a 0.1 m base (ditches go down to it)


# ------------------------------------------------------------------ model
def robot_xml(dt):
    x = (MODEL_DIR / "explorer6.xml").read_text(encoding="utf-8")
    x = re.sub(r'<velocity name="(wheel_\w+)" joint="\1"[^>]*/>',
               lambda m: f'<motor name="{m.group(1)}" joint="{m.group(1)}" ctrlrange="-5 5"/>', x)
    # elliptic friction cone, impratio 10: MuJoCo's advice where grip matters (wheels at the 3 A limit on a kerb face)
    return x.replace('timestep="0.002" integrator="implicitfast"',
                     f'timestep="{dt}" integrator="implicitfast" cone="elliptic" impratio="10"')


def build(geoms, dt, mu, gravity_deg=0.0, tyre=False, noslip=0):
    """Scene: the robot plus world boxes given as (name, centre, half sizes[, deg the box rises along +x]);
    gravity tilted about y by gravity_deg
    (+ = the floor falls away ahead: driving +x is downhill)."""
    fr = f"{mu} 0.005 0.0001"
    g = [f'<geom name="{n}" type="box" pos="{" ".join(f"{v:.5g}" for v in c)}" size="{" ".join(f"{v:.5g}" for v in h)}"'
         + (f' quat="{math.cos(math.radians(e[0]) / 2):.6f} 0 {-math.sin(math.radians(e[0]) / 2):.6f} 0"' if e else "") +
         f' contype="1" conaffinity="2" friction="{fr}" rgba="0.8 0.8 0.75 1"/>' for n, c, h, *e in geoms]
    sc = ('<mujoco model="e6_check"><include file="explorer6.xml"/><worldbody>'
          f'<geom name="floor" type="plane" size="20 20 0.1" contype="1" conaffinity="2" friction="{fr}"/>'
          + "".join(g) + "</worldbody></mujoco>")
    robot = robot_xml(dt).replace('friction="1 0.005 0.0001"', f'friction="{fr}"')
    if tyre:
        k = A["tyre_n_per_mm"][0] * 1000.0
        b = 2 * 0.5 * math.sqrt(k * 2.0)
        robot = robot.replace('<default class="wheel"><geom ', f'<default class="wheel"><geom solref="{-k:.0f} {-b:.0f}" ')
    m = mujoco.MjModel.from_xml_string(sc, {"explorer6.xml": robot.encode()})
    if noslip:
        m.opt.noslip_iterations, m.opt.noslip_tolerance = noslip, 1e-12
    t = math.radians(gravity_deg)
    m.opt.gravity[:] = [G * math.sin(t), 0.0, -G * math.cos(t)]
    return m


class Robot:
    def __init__(self, m, drag=1.0, z0=0.0, x0=0.0):
        self.m, self.d = m, mujoco.MjData(m)
        jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
        aid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
        self.wdof = [m.jnt_dofadr[jid(w)] for w in WHEELS]
        self.wact = [aid(w) for w in WHEELS]
        self.cact = [aid(c) for c in CORNERS]
        self.cdof = [m.jnt_dofadr[jid(c)] for c in CORNERS]
        self.kact = [aid("knee_L"), aid("knee_R")]
        self.wgeom = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, w): i for i, w in enumerate(WHEELS)}
        self.q = {n: m.jnt_qposadr[jid(n)] for n in ("bogie_L", "bogie_R", "rocker_L", "front_L", "front_R")}
        self.body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "body")
        self.up = -np.array(m.opt.gravity) / np.linalg.norm(m.opt.gravity)
        w6 = LINKS["totals"]["total_g"] / 1000.0 * G / 6.0
        self.drag = drag * (A["gear_drag_nm"][0] + A["rolling_crr"][0] * w6 * R_W)
        for dof in self.wdof:
            m.dof_frictionloss[dof] = self.drag
            m.dof_armature[dof] = A["rotor_kgm2"][0] * (NO_LOAD_GEAR ** 2)    # the rotor seen at the wheel
        self.d.qpos[0] += x0
        self.d.qpos[2] += z0
        self.integ = np.zeros(6)
        self.mode = "drive"                                   # drive | coast | brake
        self.brake_ohm = 0.0
        self.amps = np.zeros(6)
        mujoco.mj_forward(m, self.d)

    # --- drive
    def omega(self):
        return np.array([self.d.qvel[i] for i in self.wdof])

    def wheels(self, target_rad_s, dt):
        w = self.omega()
        if self.mode == "coast":
            tau = np.zeros(6)
            self.amps[:] = 0.0
        elif self.mode == "brake":
            self.amps = -KE * w / (R_OHM + self.brake_ohm)
            tau = A["kt_nm_a"][0] * self.amps
        else:
            err = target_rad_s - w
            v_raw = KE * target_rad_s + KP * err + KI * (self.integ + err * dt)   # feed-forward + PI on wheel speed
            lim = A["current_limit_a"][0] * R_OHM
            v = np.clip(np.clip(v_raw, -RATED_V, RATED_V), KE * w - lim, KE * w + lim)   # firmware limit_volts
            self.integ += np.where(v == v_raw, err * dt, 0.0)                  # no wind-up while limited
            self.amps = (v - KE * w) / R_OHM
            tau = A["kt_nm_a"][0] * self.amps
        for a, t in zip(self.wact, tau):
            self.d.ctrl[a] = t

    def steer(self, rad):
        for a, r in zip(self.cact, rad):
            self.d.ctrl[a] = r

    def estop(self, brake_ohm=None, start_deg=None):
        """K1 drops: drivers dead (coast) or the proposed brake; servos limp; knees hold (ctrl 0 = no knee motion).
        start_deg: each corner's play, added to its angle at this moment."""
        self.mode = "coast" if brake_ohm is None else "brake"
        self.brake_ohm = brake_ohm or 0.0
        for a, dof in zip(self.cact, self.cdof):
            self.m.actuator_gainprm[a, 0] = 0.0
            self.m.actuator_biasprm[a, 1:3] = 0.0
            self.m.dof_frictionloss[dof] = A["servo_limp_nm"][0]
        for j, a in zip(CORNERS, start_deg or ()):
            q = self.m.jnt_qposadr[self.m.joint(j).id]
            lo, hi = self.m.joint(j).range
            self.d.qpos[q] = min(hi, max(lo, self.d.qpos[q] + math.radians(a)))
        mujoco.mj_forward(self.m, self.d)

    # --- readings
    def loads(self):
        f6 = np.zeros(6)
        out = np.zeros(6)
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            k = self.wgeom.get(c.geom1, self.wgeom.get(c.geom2))
            if k is None:
                continue
            mujoco.mj_contactForce(self.m, self.d, i, f6)
            fw = c.frame.reshape(3, 3).T @ f6[:3]               # contact frame -> world
            out[k] += abs(float(fw @ self.up))                  # the load across the ground (not a kerb face push)
        return out

    def touching(self):
        """Which tyres touch anything (ground or kerb face)."""
        t = np.zeros(6, bool)
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            for g in (c.geom1, c.geom2):
                if g in self.wgeom:
                    t[self.wgeom[g]] = True
        return t

    def touching_other(self):
        """Contacts of anything but a tyre (a box of the body or an arm on the ground)."""
        return sum(1 for i in range(self.d.ncon)
                   if self.d.contact[i].geom1 not in self.wgeom and self.d.contact[i].geom2 not in self.wgeom)

    def pos(self):
        return self.d.xpos[self.body].copy()

    def yaw(self):
        q = self.d.xquat[self.body]
        return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))

    def speed(self):
        return float(np.linalg.norm(self.d.qvel[0:2]))

    def deg(self, n):
        return math.degrees(self.d.qpos[self.q[n]])

    def knee_n(self):
        return max(abs(self.d.actuator_force[a]) for a in self.kact) / (A["knee_lever_mm"][0] / 1000.0)

    def step(self):
        mujoco.mj_step(self.m, self.d)


def arc(v, radius):
    """Tightest-arc steering as firmware rover2: turn centre on the middle axle's line, radius to the robot's centre.
    Returns (corner angles RL FL RR FR, wheel surface speeds rl ml fl rr mr fr)."""
    xm = LAY["x"]["M"]
    ang, spd = [], []
    for c, y in (("R", LAY["y"]), ("F", LAY["y"]), ("R", -LAY["y"]), ("F", -LAY["y"])):
        ang.append(math.atan2(LAY["x"][c] - xm, radius - y))
    for y in (LAY["y"], -LAY["y"]):
        for c in "RMF":
            spd.append(v / radius * math.hypot(LAY["x"][c] - xm, radius - y))
    return ang, spd


def min_radius():
    return LAY["y"] + max(abs(LAY["x"]["F"] - LAY["x"]["M"]), abs(LAY["x"]["R"] - LAY["x"]["M"])) / math.tan(
        math.radians(60.0))


class Log:
    """Per-wheel load peaks averaged over the filter window, and the extremes of the joints."""

    def __init__(self, dt):
        self.n = max(1, int(round(A["load_filter_ms"][0] / 1000.0 / dt)))
        self.buf = []
        self.peak = np.zeros(6)
        self.minshare = 9.9
        self.bogie = [0.0, 0.0]
        self.knee = 0.0
        self.other = 0
        self.dt = dt
        self.air = np.zeros(6)
        self.air_max = 0.0

    def add(self, r, track_share=False, w6=None):
        L = r.loads()
        self.buf.append(L)
        if len(self.buf) > self.n:
            self.buf.pop(0)
        avg = np.mean(self.buf, axis=0)
        self.peak = np.maximum(self.peak, avg)
        if track_share and w6:
            self.minshare = min(self.minshare, float(avg.min() / w6))
        for n in ("bogie_L", "bogie_R"):
            a = r.deg(n)
            self.bogie = [min(self.bogie[0], a), max(self.bogie[1], a)]
        self.knee = max(self.knee, r.knee_n())
        touching = r.touching()
        self.air = np.where(touching, 0.0, self.air + self.dt)
        self.air_max = max(self.air_max, float(self.air.max()))
        self.other = max(self.other, r.touching_other())


# ------------------------------------------------------------------ scenarios
def pads(h):
    """Six wheel pads, heights h (m, order rl ml fl rr mr fr) above the 0.1 m base."""
    out = []
    for i, w in enumerate(WHEELS):
        c, s = w[6], w[7]
        x, y = LAY["x"][c], LAY["y"] * (1 if s == "L" else -1)
        top = KICK + h[i]
        if top <= 1e-6:                                       # a 100 mm ditch: the wheel's floor is the plane
            continue
        out.append((f"pad_{i}", (x, y, top / 2), (0.09, 0.05, top / 2)))
    return out


def settle_on(geoms, dt, mu, z0, gdeg=0.0, seconds=3.0, free=False):
    """Drop onto the terrain and settle. free: wheels roll freely (no drive, no drag), as the paper's free body has no
    wheel forces along the ground; else the speed loops hold the wheels at 0 (on a slope they must)."""
    r = Robot(build(geoms, dt, mu, gdeg), z0=z0, drag=0.0 if free else 1.0)
    for _ in range(int(seconds / dt)):
        r.wheels(np.zeros(6), dt)
        r.step()
    if free:                                                  # then let go: the wheels' ground forces relax
        r.mode = "coast"
        for _ in range(int(0.3 / dt)):
            r.wheels(np.zeros(6), dt)
            r.step()
    return r


def static_squash_mm(dt=0.002):
    """How far MuJoCo's default contact lets a tyre sink at the flat standing load (it is not a tyre model)."""
    r = settle_on([], dt, A["mu"][0], 0.0)
    return round(1000.0 * float(np.mean([-r.d.contact[i].dist for i in range(r.d.ncon)])), 3)


def standing(dt):
    """CP-R2 standing cases on pads (and tilted gravity for the slopes), against sim/rover2_contact.py."""
    names = {"flat": ({}, 0), "front-left on a 150 mm block": ({"FL": .15}, 0),
             "both front wheels on the 150 mm kerb": ({"FL": .15, "FR": .15}, 0),
             "front and middle wheels on the kerb, rear below": ({"FL": .15, "FR": .15, "ML": .15, "MR": .15}, 0),
             "rear-left on a 150 mm block": ({"RL": .15}, 0), "middle-left over a 100 mm ditch": ({"ML": -.1}, 0),
             "both front wheels in a 100 mm ditch": ({"FL": -.1, "FR": -.1}, 0),
             "cross-axle: front-left up 100 mm": ({"FL": .1}, 0),
             "diagonal: front-left and rear-right up 100 mm": ({"FL": .1, "RR": .1}, 0),
             "20 deg uphill": ({}, -20), "20 deg downhill": ({}, 20)}
    order = ["RL", "ML", "FL", "RR", "MR", "FR"]
    w6 = LINKS["totals"]["total_g"] / 1000.0 * G / 6.0
    res = {}
    for name, (up, gd) in names.items():
        h = [up.get(k, 0.0) for k in order]
        r = settle_on(pads(h), dt, A["mu"][0], KICK + max(h) + 0.004, gd, free=gd == 0)
        L = r.loads()
        paper = CONTACT["cases"][name]["loads_n"]
        res[name] = {"loads_n": [round(v, 2) for v in L], "paper_n": paper,
                     "worst_diff_share": round(float(max(abs(a - b) for a, b in zip(L, paper)) / w6), 3),
                     "min_share": round(float(L.min() / w6), 3), "bogie_deg": [round(r.deg("bogie_L"), 1),
                                                                                round(r.deg("bogie_R"), 1)],
                     "others_touch": r.touching_other()}
    return res


def kerb_climb(dt, v, mu):
    """Straight at v toward a 150 mm kerb; climb until the rear wheels are on top. Kerb setup: corners at 0."""
    face = LAY["x"]["F"] + R_W + 0.10
    kerb = [("kerb", (face + 1.5, 0.0, A["kerb_mm"][0] / 2000.0), (1.5, 1.0, A["kerb_mm"][0] / 2000.0))]
    r = Robot(build(kerb, dt, mu), z0=0.0)
    log = Log(dt)
    w6 = LINKS["totals"]["total_g"] / 1000.0 * G / 6.0
    stall = np.zeros(6)
    stall_max = np.zeros(6)
    t, done, T = 0.0, None, 25.0 + 2.0 / v
    while t < T:
        vt = min(v, A["accel_mps2"][0] * t)
        r.steer([0.0] * 4)
        r.wheels(np.full(6, vt / R_W), dt)
        r.step()
        t += dt
        if t > 0.5:
            log.add(r)
        w = r.omega()
        slow = (np.abs(w) < 0.1 * vt / R_W) if vt > 0.5 * v else np.zeros(6, bool)
        stall = np.where(slow, stall + dt, 0.0)
        stall_max = np.maximum(stall_max, stall)
        zs = [r.d.xpos[mujoco.mj_name2id(r.m, mujoco.mjtObj.mjOBJ_BODY, wn)][2] for wn in WHEELS]
        if done is None and min(zs) > A["kerb_mm"][0] / 1000.0 + R_W - 0.01:
            done = t
            break
    return {"climbed": done is not None, "time_s": round(done, 2) if done else None,
            "stall_ms_max": int(round(stall_max.max() * 1000)), "airborne_ms_max": int(round(log.air_max * 1000)),
            "peak_load_n": [round(v, 1) for v in log.peak], "bogie_deg": [round(v, 1) for v in log.bogie],
            "others_touch": log.other}


def kerb_drop(dt, v, tyre=False):
    """On a 150 mm platform at v, straight off its edge; peak wheel loads against 3 x static."""
    k = A["kerb_mm"][0] / 1000.0
    edge = LAY["x"]["F"] + R_W + 0.15
    plat = [("plat", (edge - 2.0, 0.0, k / 2), (2.0, 1.0, k / 2))]
    r = Robot(build(plat, dt, A["mu"][0], tyre=tyre), z0=k + 0.002)
    log = Log(dt)
    for _ in range(int(1.0 / dt)):
        r.wheels(np.zeros(6), dt)
        r.step()
    static = r.loads()
    t = 0.0
    T = (edge - LAY["x"]["R"] + R_W + 0.4) / v + v / A["accel_mps2"][0] + 1.0
    while t < T:
        vt = min(v, A["accel_mps2"][0] * t)
        r.steer([0.0] * 4)
        r.wheels(np.full(6, vt / R_W), dt)
        r.step()
        t += dt
        log.add(r)
    ratio = log.peak / np.maximum(static, 1e-6)
    return {"static_n": [round(x, 1) for x in static], "peak_load_n": [round(x, 1) for x in log.peak],
            "peak_over_static": round(float(ratio.max()), 2), "worst_wheel": WHEELS[int(ratio.argmax())],
            "bogie_deg": [round(x, 1) for x in log.bogie], "others_touch": log.other,
            "airborne_ms_max": int(round(log.air_max * 1000)), "ok": bool(ratio.max() <= A["g_rule"][0])}


def slope_start_stop(dt, uphill):
    """On the 20 deg slope: stand, start to the Slope speed, run 1.5 s, stop on the speed loop (powered). Wheels must
    not slip back, the stop distance is logged."""
    v = A["speeds_mps"][0]["slope"]
    r = Robot(build([], dt, A["mu"][0], -20.0 if uphill else 20.0))
    for _ in range(int(1.5 / dt)):
        r.wheels(np.zeros(6), dt)
        r.step()
    x_rest = r.pos()[0]
    drift = 0.0
    t = 0.0
    seq = [(v / A["accel_mps2"][0] + 1.5, v), (v / A["accel_mps2"][0] + 1.5, 0.0)]
    vt = 0.0
    xs = None
    imax = 0.0
    for dur, target in seq:
        t0 = t
        if target == 0.0:
            xs = r.pos()[0]
        while t - t0 < dur:
            step = A["accel_mps2"][0] * dt
            vt = min(target, vt + step) if target > vt else max(target, vt - step)
            r.wheels(np.full(6, vt / R_W), dt)
            r.step()
            t += dt
            imax = max(imax, float(np.abs(r.amps).max()))
    x_end = r.pos()[0]
    for _ in range(int(1.0 / dt)):                            # held still on the loop: creep?
        r.wheels(np.zeros(6), dt)
        r.step()
    drift = abs(r.pos()[0] - x_end)
    return {"stop_mm": round(abs(x_end - xs) * 1000, 1), "hold_creep_mm_1s": round(drift * 1000, 2),
            "peak_amps": round(imax, 2), "moved_mm": round(abs(x_end - x_rest) * 1000, 1)}


def estop(dt, setup, v, *, arc_turn=False, drag=1.0, brake=None, from_rest=False, start_deg=None):
    """Drive to v (or stand), e-stop, log until stopped (speed < 0.01 m/s for 0.3 s), 3 m, or 10 s."""
    geoms, gdeg = [], 0.0
    if setup == "slope":
        gdeg = A["slope_deg"][0]
    if setup == "rough":
        h, L = A["bump_mm"][0] / 1000.0, 0.08
        geoms = [(f"bump{i}", (0.6 + 0.6 * i, 0.0, h / 2), (L / 2, 1.0, h / 2)) for i in range(8)]
    if setup == "kerb":
        face = LAY["x"]["F"] + R_W + 0.10
        geoms = [("kerb", (face + 1.5, 0.0, A["kerb_mm"][0] / 2000.0), (1.5, 1.0, A["kerb_mm"][0] / 2000.0))]
    r = Robot(build(geoms, dt, A["mu"][0], gdeg, noslip=A["noslip"][0]), drag=drag)
    log = Log(dt)
    ang, spd = (arc(1.0, min_radius()) if arc_turn else ([0.0] * 4, [1.0] * 6))
    spd = np.array(spd)
    t = 0.0
    for _ in range(int(0.6 / dt)):                            # stand on the loop first
        r.steer(ang)
        r.wheels(np.zeros(6), dt)
        r.step()
    cut_at = None
    if from_rest:
        cut_at = 0.0
    else:
        vt = 0.0
        tmax = 30.0
        while t < tmax:
            vt = min(v, vt + A["accel_mps2"][0] * dt)
            r.steer(ang)
            r.wheels(spd * vt / R_W, dt)
            r.step()
            t += dt
            if setup == "kerb":                                # half way up: the middle wheels on the face
                zm = r.d.xpos[mujoco.mj_name2id(r.m, mujoco.mjtObj.mjOBJ_BODY, "wheel_ML")][2]
                if zm > R_W + A["kerb_mm"][0] / 2000.0:
                    break
            elif vt >= v and t > v / A["accel_mps2"][0] + 1.0:
                break
    v0 = r.speed()
    p0, y0 = r.pos(), r.yaw()
    r.estop(brake, start_deg)
    t1, still, vmax, dist, T = 0.0, 0.0, 0.0, 0.0, 10.0
    marks = {}
    while t1 < T:
        r.wheels(np.zeros(6), dt)
        r.step()
        t1 += dt
        log.add(r)
        s = r.speed()
        vmax = max(vmax, s)
        dist = float(np.linalg.norm((r.pos() - p0)[:2]))
        for mark in (0.5, 1.0, 2.0):
            if mark not in marks and t1 >= mark:
                marks[mark] = {"dist_mm": round(dist * 1000, 1), "speed_mps": round(s, 3)}
        still = still + dt if s < 0.01 else 0.0
        if still > 0.3 or dist > 3.0:
            break
    stopped = still > 0.3
    return {"v_at_cut_mps": round(v0, 3), "stopped": stopped, "dist_mm": round(dist * 1000, 1),
            "time_s": round(t1, 2), "v_max_mps": round(vmax, 3), "v_end_mps": round(r.speed(), 3),
            "heading_change_deg": round(math.degrees(math.atan2(math.sin(r.yaw() - y0), math.cos(r.yaw() - y0))), 1),
            "marks": {f"{k:g}s": m for k, m in marks.items()}, "knee_n_max": round(log.knee, 1),
            "bogie_deg": [round(x, 1) for x in log.bogie]}


# ------------------------------------------------------------------ run all
def estop_cases():
    sp = A["speeds_mps"][0]
    base = [("Flat straight", "flat", sp["flat"], {}), ("Flat tightest arc", "flat", sp["flat"], {"arc_turn": True}),
            ("Rough straight over 30 mm bumps", "rough", sp["rough"], {}),
            ("Slope: from rest", "slope", 0.0, {"from_rest": True}),
            ("Slope straight down at 0.25 m/s", "slope", sp["slope"], {}),
            ("Slope straight down at 0.50 m/s", "slope", 0.50, {}),
            ("Slope tightest arc down", "slope", sp["slope"], {"arc_turn": True}),
            ("Kerb half way up", "kerb", sp["kerb"], {})]
    out = []
    for name, setup, v, kw in base:
        for k in A["drag_sweep"][0]:
            out.append((f"{name} | coast, drag x{k:g}", setup, v, {**kw, "drag": k}))
        for b in A["brake_ohm"][0]:
            out.append((f"{name} | brake {b:g} ohm", setup, v, {**kw, "brake": b}))
    return out


def run(dt):
    sp = A["speeds_mps"][0]
    dt_drop = dt * A["kerb_drop_share_of_step"][0]
    res = {"standing": standing(dt)}
    res["kerb_climb"] = {f"{v:.2f} m/s, mu {mu:g}": kerb_climb(dt, v, mu)
                         for v, mu in ((sp["kerb"], A["mu"][0]), (0.50, A["mu"][0]), (sp["kerb"], A["mu_wet"][0]))}
    res["kerb_drop"] = {f"{v:.2f} m/s, {'tyre spring' if ty else 'default contact'}": kerb_drop(dt_drop, v, ty)
                        for v in (sp["kerb"], 0.50) for ty in (False, True)}
    res["slope_start_stop"] = {"uphill": slope_start_stop(dt, True), "downhill": slope_start_stop(dt, False)}
    return res


def worst(runs, brake):
    """The worst of one slope run's starts. What hangs on how soon the limp wheels turn out is kept, but not judged."""
    top = lambda k: max(r[k] for r in runs)
    far = max(runs, key=lambda r: r["dist_mm"])
    out = {"v_at_cut_mps": runs[0]["v_at_cut_mps"], "stopped": all(r["stopped"] for r in runs), "dist_mm": top("dist_mm"), "v_max_mps": top("v_max_mps"),
           "marks": {k: {q: max(r["marks"][k][q] for r in runs if k in r["marks"]) for q in ("dist_mm", "speed_mps")}
                     for k in ("0.5s", "1s") if any(k in r["marks"] for r in runs)},
           "bogie_deg": [min(r["bogie_deg"][0] for r in runs), max(r["bogie_deg"][1] for r in runs)],
           "not_judged": {"starts_that_stopped": sum(r["stopped"] for r in runs), "starts": len(runs), "time_s": far["time_s"],
                          "knee_n_max": top("knee_n_max"),           # a loose corner hitting its end stop: a knock, never twice the same
                          "heading_change_deg": [min(r["heading_change_deg"] for r in runs), max(r["heading_change_deg"] for r in runs)],
                          "each_dist_mm": [r["dist_mm"] for r in runs]}}
    (out if brake else out["not_judged"])["v_end_mps"] = top("v_end_mps")      # the creep on the brake is quoted, so it is judged
    return out


def _job(j):
    dt, s, v, kw, st = j
    return estop(dt, s, v, **kw, start_deg=st)


def unseen_starts():
    u = A["unseen"][0]
    return np.random.default_rng(u["seed"]).uniform(-u["deg"], u["deg"], (u["starts"], 4)).round(2).tolist()


def knee(v):
    return v.get("not_judged", v)["knee_n_max"]


def knees(res):
    """The one knee force the pages use: the largest of all e-stop runs."""
    return {"largest": {"knee_n_max": max(map(knee, res.values()))}}


def steps(name):
    return A["slope_turn_timestep_s" if name.startswith("Slope tightest arc") else "estop_timestep_s"][0]


def run_estops(pool):
    """([{run: result} at the coarse step, the same at the fine one], {slope run: how the unseen starts compare with the worst case shown})."""
    cases = estop_cases()
    fixed = list(A["start_deg"][0].values())
    jobs = [(steps(n)[i], s, v, kw, st) for i in (0, 1) for n, s, v, kw in cases for st in (fixed if s == "slope" else [None])]
    new = [(steps(n)[0], s, v, kw, st) for n, s, v, kw in cases if s == "slope" for st in unseen_starts()]
    got = iter(pool.map(_job, jobs + new))
    res = [None, None]
    for i in (0, 1):
        res[i] = {n: worst([next(got) for _ in fixed], "brake" in kw) if s == "slope" else next(got) for n, s, _, kw in cases}
    return res, {n: beaten(worst([next(got) for _ in unseen_starts()], "brake" in kw), res[0][n]) for n, s, _, kw in cases if s == "slope"}


def beaten(new, shown):
    """The numbers of the unseen starts that are worse than the worst case shown by more than the agreement limit."""
    bad = [(p, a, b) for p, a, b in agree(new, shown) if (a is False if isinstance(a, bool) else abs(a) > abs(b))]
    return {"unseen": new, "worse_than_shown": [list(map(_plain, b)) for b in bad]}


def _plain(x):
    return x if isinstance(x, (str, bool)) or x is None else float(x)


def agree(a, b, rel=A["agree"][0], absol=None):
    """Compare two result trees: numbers agree within rel or the absolute band given per key."""
    absol = absol or {"dist_mm": 30.0, "stop_mm": 5.0, "hold_creep_mm_1s": 1.0, "heading_change_deg": 2.0,
                      "bogie_deg": 2.0, "time_s": 0.3, "stall_ms_max": 100.0, "loads_n": 1.5, "peak_load_n": 4.0,
                      "knee_n_max": 10.0, "speed_mps": 0.03, "v_max_mps": 0.02, "v_end_mps": 0.03, "v_at_cut_mps": 0.02, "airborne_ms_max": 50.0,
                      "min_share": 0.05, "worst_diff_share": 0.03, "peak_over_static": 0.2, "static_n": 1.0,
                      "peak_amps": 0.3, "moved_mm": 30.0}
    bad = []

    def walk(x, y, path, key):
        if isinstance(x, dict):
            for k in x:
                if k == "not_judged":
                    continue
                walk(x[k], y.get(k) if isinstance(y, dict) else None, f"{path}/{k}", k)
        elif key in ("peak_load_n", "static_n"):                 # per-wheel spikes: judged by peak_over_static
            return
        elif isinstance(x, list) and x and isinstance(x[0], (int, float)):
            for i, (p, q) in enumerate(zip(x, y or [])):
                walk(p, q, f"{path}[{i}]", key)
        elif isinstance(x, bool) or x is None or isinstance(x, str):
            if x != y and key not in ("worst_wheel",):
                bad.append((path, x, y))
        elif isinstance(x, (int, float)):
            if y is None or (abs(x - y) > rel * max(abs(x), abs(y)) and abs(x - y) > absol.get(key, 0.0)):
                bad.append((path, x, y))

    walk(a, b, "", "")
    return bad


def redo_drop():
    """The four drops again at both steps; every other result stays as it was run."""
    out = json.loads((OUT / "e6_checks.json").read_text(encoding="utf-8"))
    jobs = [(rs, dt * A["kerb_drop_share_of_step"][0], v, ty) for rs, dt in zip(("results_2ms", "results_1ms"), A["timestep_s"][0])
            for v in (A["speeds_mps"][0]["kerb"], 0.50) for ty in (False, True)]
    with ProcessPoolExecutor(max(1, min(4, (os.cpu_count() or 2) - 2))) as pool:
        done = [pool.submit(kerb_drop, *j[1:]) for j in jobs]
        for (rs, _, v, ty), f in zip(jobs, done):
            out[rs]["kerb_drop"][f"{v:.2f} m/s, {'tyre spring' if ty else 'default contact'}"] = json.loads(json.dumps(f.result(), default=float))
    stops = out["estop_coarse"], out["estop_fine"]
    disagree = agree(out["results_2ms"], out["results_1ms"]) + [("/estop" + p, x, y) for p, x, y in agree(*stops) + agree(knees(stops[0]), knees(stops[1]))]
    out["assumptions"] = {k: {"value": v[0], "source": v[1]} for k, v in A.items()}
    out["timestep_disagreements"] = [list(map(_plain, b)) for b in disagree]
    out["summary"] = summary({**out["results_2ms"], "estop": stops[1]}, disagree)
    (OUT / "e6_checks.json").write_text(json.dumps(out, indent=1, default=float), encoding="utf-8")
    REPORT.write_text(report(out), encoding="utf-8", newline="\n")
    print("timestep disagreements:", len(disagree), disagree)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--report", action="store_true", help="only rewrite the report from sim/out/e6_checks.json")
    ap.add_argument("--drop", action="store_true", help="repeat only the drop off the kerb, on the same model, and rewrite the report")
    a = ap.parse_args()
    if a.drop:
        redo_drop()
        return
    if a.report:
        REPORT.write_text(report(json.loads((OUT / "e6_checks.json").read_text(encoding="utf-8"))), encoding="utf-8",
                          newline="\n")
        return
    dts = A["timestep_s"][0]
    with ProcessPoolExecutor(max(1, min(6, (os.cpu_count() or 2) - 2))) as pool:
        first = [pool.submit(run, dt) for dt in dts]
        stops, unseen = run_estops(pool)
        runs = {dt: f.result() for dt, f in zip(dts, first)}
    disagree = agree(runs[dts[0]], runs[dts[1]]) + [("/estop" + p, x, y) for p, x, y in agree(stops[0], stops[1]) + agree(knees(stops[0]), knees(stops[1]))]
    res = {**runs[dts[0]], "estop": stops[1]}
    out = {"_note": "CP-V10: written by sim/e6_checks.py; every result Simulated (MuJoCo, sim/explorer6 from the CAD)",
           "assumptions": {k: {"value": v[0], "source": v[1]} for k, v in A.items()},
           "derived": {"wheel_drag_nm": round(Robot(build([], 0.002, 0.8)).drag, 4),
                       "min_radius_m": round(min_radius(), 3),
                       "default_contact_squash_mm": static_squash_mm(),
                       "rotor_at_wheel_kgm2": round(A["rotor_kgm2"][0] * NO_LOAD_GEAR ** 2, 5)},
           "results_2ms": runs[dts[0]], "results_1ms": runs[dts[1]], "estop_coarse": stops[0], "estop_fine": stops[1],
           "unseen_starts": unseen, "timestep_disagreements": [list(map(_plain, b)) for b in disagree]}
    out["summary"] = summary(res, disagree)
    OUT.mkdir(exist_ok=True)
    (OUT / "e6_checks.json").write_text(json.dumps(out, indent=1, default=float), encoding="utf-8")
    REPORT.write_text(report(out), encoding="utf-8", newline="\n")
    print(json.dumps(out["summary"], indent=1))
    print("timestep disagreements:", len(disagree))
    for b in disagree[:40]:
        print("  ", b)


def summary(res, disagree):
    e = res["estop"]
    w6 = LINKS["totals"]["total_g"] / 1000.0 * G / 6.0
    st = res["standing"]
    bog = [x for grp in (res["kerb_climb"], res["kerb_drop"], e) for v in grp.values() for x in v["bogie_deg"]]
    return {
        "standing_worst_diff_share": max(v["worst_diff_share"] for v in st.values()),
        "standing_ok": all(v["worst_diff_share"] <= STANDING_MAX_DIFF[0] and v["others_touch"] == 0 for v in st.values()),
        "kerb_drop_ok": all(v["ok"] for v in res["kerb_drop"].values()),
        "kerb_climb_ok": {k: v["climbed"] for k, v in res["kerb_climb"].items()},
        "kerb_drop_peak_over_static": {k: v["peak_over_static"] for k, v in res["kerb_drop"].items()},
        "bogie_range_seen_deg": [min(bog), max(bog)],
        "bogie_38_stop_hit": max(bog) >= LINKS["links"]["bogie_L"]["joint"]["range_deg"][1] - 0.5,
        "slope_rolls_from_rest_coast": not e["Slope: from rest | coast, drag x1"]["stopped"],
        "knee_n_max": knees(e)["largest"]["knee_n_max"],
        "timestep_ok": not disagree,
        "w6_n": round(w6, 2),
    }


STANDING_MAX_DIFF = (0.20, "Design: within 20 % of a fair share (W/6): the paper lumps the arms and wheels at the body")


def _f(v, n=1):
    return "-" if v is None else f"{v:.{n}f}"


def report(out):
    r, A_ = out["results_2ms"], out["assumptions"]
    sm, dv = out["summary"], out["derived"]
    e, unseen = out["estop_fine"], out["unseen_starts"]
    slope = {n: v for n, v in e.items() if n in unseen}
    w6 = sm["w6_n"]
    L = []
    add = L.append
    add("# Explorer 6: MuJoCo engineering checks (CP-V10)")
    add("")
    add("Generated by `python sim/e6_checks.py` (about 15 min) from the CP-V9 model `sim/explorer6/` (built from the CAD,")
    add(f"{LINKS['totals']['total_g'] / 1000:.2f} kg). Do not edit: change the script. Every result here is **Simulated** "
        "(MuJoCo 3, each run at two")
    add("time steps: the e-stop runs at 0.5 and 0.25 ms (the tightest turn on the slope at 0.25 and 0.125 ms), the finer shown; the drop off the kerb at 1 and 0.5 ms, 1 shown; the others at 2 and 1 ms, 2 shown). Raw numbers: `sim/out/e6_checks.json`. Owner grill 2026-12-06.")
    add("")
    add("**Not modelled:** the real firmware (CP-V11 runs it), wheel slip on loose ground, tyre wear, wind, sensor noise.")
    add("Contact is MuJoCo's soft contact (default 0.02 s time constant); a tyre spring is tried for the drops.")
    add("")
    add("## What it says")
    add("")
    sr = e["Slope: from rest | coast, drag x1"]
    s25 = e["Slope straight down at 0.25 m/s | coast, drag x1"]
    b0, b1 = e["Slope: from rest | brake 0 ohm"], e["Slope: from rest | brake 1 ohm"]
    fl = e["Flat straight | coast, drag x1"]
    flb = e["Flat straight | brake 0 ohm"]
    kc = r["kerb_climb"]
    kd = r["kerb_drop"]
    arcs = [v["heading_change_deg"] for n, v in e.items() if "Flat tightest arc" in n and "coast" in n]
    x2 = e["Slope: from rest | coast, drag x2"]
    add(f"1. **After an e-stop on the 20 deg slope the robot runs away.** With the drivers dead the wheels coast, and the "
        f"gearbox drag ({dv['wheel_drag_nm']} N.m a wheel) is less than the slope's pull (about 0.43 N.m a wheel). From "
        f"rest it rolls {sr['marks']['1s']['dist_mm']:.0f} mm in the first second and is at {sr['v_max_mps']:.1f} m/s "
        f"after 3 m; from the Slope speed {s25['marks']['1s']['dist_mm']:.0f} mm in 1 s. "
        + (f"Even at twice the drag it runs away, {x2['v_max_mps']:.1f} m/s after 3 m. " if not x2["stopped"] else "At twice the drag it stops. ")
        + "Some starts stop by themselves, because the limp front wheels turn outwards and plough: **never count on that** (section 5). "
        "The proposed dynamic brake does not hold it either, but turns the "
        f"runaway into a creep: {b0['v_end_mps']:.2f} m/s (0 ohm) or {b1['v_end_mps']:.2f} m/s (1 ohm). "
        "H10 is open: owner decision (new D-number).")
    add(f"2. **Driving off a 150 mm kerb breaks the 3 g rule several times over.** The worst wheel peaks at "
        f"{min(v['peak_over_static'] for v in kd.values()):.1f} to {max(v['peak_over_static'] for v in kd.values()):.1f}"
        " x its static load (10 ms average; the spread is the contact model and the speed). D-033's 3 g covers bumps "
        "and small drops (the dampers were sized for 50 mm), not a 150 mm drop: owner decision on how Kerb goes down.")
    k1 = kc["0.15 m/s, mu 0.8"]
    add(f"3. **The kerb climb works on dry concrete** (grip 0.8): {k1['time_s']} s at 0.15 m/s, the longest wheel stall "
        f"{k1['stall_ms_max']} ms (under Kerb's 1500 ms). At grip 0.5 the front wheels cannot lift onto the kerb "
        "(the paper's 213 mm step at grip 0.6 is optimistic for this mass). At 0.50 m/s (Kerb not selected) it also "
        f"climbs, longest stall {kc['0.50 m/s, mu 0.8']['stall_ms_max']} ms.")
    add(f"4. **Standing loads agree with the paper** sums within {sm['standing_worst_diff_share']:.0%} of a fair share "
        "(the paper puts the arms' and wheels' mass at the body). Nothing but the tyres touches the ground.")
    add(f"5. **The bogie never reaches its +38 deg stop** (widest {sm['bogie_range_seen_deg'][0]} to "
        f"{sm['bogie_range_seen_deg'][1]} deg).")
    add(f"6. **The knees must hold {sm['knee_n_max']:.0f} N, not 106 N**: rolling back off the kerb after an e-stop "
        "loads the L16 more than standing on raised knees. Bench S8.11 tests to this.")
    add(f"7. **On the flat it coasts {fl['dist_mm']:.0f} mm from 0.50 m/s** (spread "
        f"{e['Flat straight | coast, drag x2']['dist_mm']:.0f} to {e['Flat straight | coast, drag x0.5']['dist_mm']:.0f}"
        f" mm with the drag); the brake would cut that to {flb['dist_mm']:.0f} mm. With limp steering in the tightest "
        f"arc on the flat the heading turns another {min(arcs):.0f} to {max(arcs):.0f} deg while it coasts.")
    add("")
    add("## Inputs")
    add("")
    add("| Input | Value | Source |")
    add("|---|---|---|")
    for k, v in A_.items():
        add(f"| {k} | {json.dumps(v['value'])} | {v['source']} |")
    add(f"| wheel drag (x1) | {dv['wheel_drag_nm']} N.m a wheel | Calculated: gearbox drag + rolling resistance at W/6 |")
    add(f"| rotor at the wheel | {dv['rotor_at_wheel_kgm2']} kg.m2 | Calculated: rotor x 70^2 (as heavy as "
        f"{dv['rotor_at_wheel_kgm2'] / R_W ** 2:.1f} kg more at each wheel's rim) |")
    add(f"| tightest arc | {dv['min_radius_m']} m | Calculated: as firmware rover2 min_radius() |")
    add(f"| contact squash, default | {dv['default_contact_squash_mm']} mm at W/6 | Simulated |")
    add("")
    add("## 1. Standing on the CP-R2 terrains (against `sim/rover2_contact.py`)")
    add("")
    add(f"Wheels free to roll (the paper's free body has no wheel forces along the ground); on the slopes the speed loops "
        f"hold them. Pass: every wheel within {STANDING_MAX_DIFF[0]:.0%} of a fair share ({w6:.1f} N) of the paper "
        f"({STANDING_MAX_DIFF[1]}).")
    add("")
    add("| Case | Simulated rl ml fl rr mr fr (N) | Paper (N) | Worst difference / share | Pass |")
    add("|---|---|---|---|---|")
    for n, v in r["standing"].items():
        ok = v["worst_diff_share"] <= STANDING_MAX_DIFF[0]
        add(f"| {n} | {' '.join(_f(x) for x in v['loads_n'])} | {' '.join(_f(x) for x in v['paper_n'])} | "
            f"{v['worst_diff_share']:.2f} | {'yes' if ok else '**no**'} |")
    add("")
    add("## 2. Kerb climb (150 mm, straight, corners at 0)")
    add("")
    add("Pass: all six wheels on top; no wheel slower than 10 % of its target for longer than the setup's stall time "
        "(Kerb 1500 ms, Flat 500 ms).")
    add("")
    add("| Run | Climbed | Time (s) | Longest wheel stall (ms) | Longest wheel in the air (ms) | Bogie range (deg) |")
    add("|---|---|---|---|---|---|")
    for n, v in r["kerb_climb"].items():
        add(f"| {n} | {'yes' if v['climbed'] else '**no**'} | {_f(v['time_s'], 2)} | {v['stall_ms_max']} | "
            f"{v['airborne_ms_max']} | {v['bogie_deg'][0]} to {v['bogie_deg'][1]} |")
    add("")
    add("## 3. Driving off the 150 mm kerb (against the D-033 3 g rule)")
    add("")
    add(f"Peak wheel load averaged over {A_['load_filter_ms']['value']:g} ms, over that wheel's static load. "
        "Pass: at most 3.")
    add("")
    add("| Run | Static rl ml fl rr mr fr (N) | Peak (N) | Peak / static | Worst wheel | Pass |")
    add("|---|---|---|---|---|---|")
    for n, v in r["kerb_drop"].items():
        add(f"| {n} | {' '.join(_f(x) for x in v['static_n'])} | {' '.join(_f(x, 0) for x in v['peak_load_n'])} | "
            f"{v['peak_over_static']:.1f} | {v['worst_wheel']} | {'yes' if v['ok'] else '**no**'} |")
    add("")
    add("## 4. Start and stop on the 20 deg slope (powered)")
    add("")
    add("| Direction | Stop distance (mm) | Creep while held 1 s (mm) | Peak motor current (A) |")
    add("|---|---|---|---|")
    for n, v in r["slope_start_stop"].items():
        add(f"| {n} | {v['stop_mm']} | {v['hold_creep_mm_1s']} | {v['peak_amps']} |")
    add("")
    add("## 5. E-stop in each setup (E6_SAFETY section 2, H10, H13)")
    add("")
    add("Motor pack cut: today's design coasts (drivers dead, motors open circuit); the dynamic brake rows are the "
        "proposal (each motor shorted through 0 or 1 ohm when K1 drops). Logged until the robot stops "
        "(under 0.01 m/s for 0.3 s), 3 m, or 10 s. Steering limp, knees held.")
    add("")
    add(f"**On the slope the worst of {len(A_['start_deg']['value'])} starts is shown** (D-050, Owner, 2026-12-29). Each start adds a little play to the steering, up to 2 deg "
        "(`start_deg` above). Without power the wheels turn freely against the servo's friction. Where they turn outwards, they plough and brake the "
        "robot; where they stay straight, it rolls on. Which one happens hangs on angles and friction that only the real parts can show, so a run that "
        "stops by itself proves nothing. *Stopped* says yes only if every start stopped. The time and the heading of these runs are not judged and not shown. Their knee force is shown but not judged run by run: it peaks when a loose corner hits its 60 deg end stop, a knock that is never twice the same. Only the largest of all runs is used (section 6).")
    add("")
    add("| Run | Speed at cut (m/s) | Stopped | Distance (mm) | Time (s) | At 0.5 s (mm) | At 1 s (mm, m/s) | "
        "Top speed (m/s) | End speed (m/s) | Heading change (deg) | Knee L16 force (N) |")
    add("|---|---|---|---|---|---|---|---|---|---|---|")
    for n, v in e.items():
        m5, m1 = v["marks"].get("0.5s"), v["marks"].get("1s")
        u = v.get("not_judged")
        some = f" ({u['starts_that_stopped']} of {u['starts']} starts did)" if u and 0 < u["starts_that_stopped"] < u["starts"] else ""
        add(f"| {n.replace('|', '/')} | {v['v_at_cut_mps']:.2f} | {'yes' if v['stopped'] else '**no**' + some} | {v['dist_mm']:.0f} | "
            f"{'-' if u else format(v['time_s'], '.2f')} | {_f(m5['dist_mm'], 0) if m5 else '-'} | "
            f"{(_f(m1['dist_mm'], 0) + ', ' + _f(m1['speed_mps'], 2)) if m1 else '-'} | {v['v_max_mps']:.2f} | "
            f"{format(v['v_end_mps'], '.2f') if 'v_end_mps' in v else '-'} | {'-' if u else v['heading_change_deg']} | {knee(v):.0f} |")
    add("")
    over = {n: u["worse_than_shown"] for n, u in unseen.items() if u["worse_than_shown"]}
    un = A_["unseen"]["value"]
    add(f"**Starts it had not seen:** {un['starts']} random starts (every corner up to {un['deg']:g} deg) for each of the {len(slope)} slope runs. "
        + ("None was more than 10 % worse than the worst case above." if not over else f"**In {len(over)} runs one was more than 10 % worse:**"))
    for n, bad in over.items():
        for p_, x, y in bad:
            add(f"- {n.replace(' | ', ', ')}{p_}: {x} against {y} shown")
    kn = max(knee(u["unseen"]) for u in unseen.values())
    add("")
    add(f"Their largest knee force was {kn:.0f} N, {'under' if kn <= sm['knee_n_max'] else '**over**'} the {sm['knee_n_max']:.0f} N used in section 6.")
    add("")
    add("## 6. Stops and holds")
    add("")
    bstop = LINKS["links"]["bogie_L"]["joint"]["range_deg"]
    add(f"- Bogie: the widest swing seen in every run was {sm['bogie_range_seen_deg'][0]} to "
        f"{sm['bogie_range_seen_deg'][1]} deg; the stops are {bstop[0]} and +{bstop[1]} deg: the +{bstop[1]:g} deg "
        f"stop was {'**hit**' if sm['bogie_38_stop_hit'] else 'not hit'}.")
    add(f"- Knees: the largest L16 force in the e-stop runs was {sm['knee_n_max']:.0f} N (Simulated, at the "
        f"{A_['knee_lever_mm']['value']} mm least lever, so on the high side), against the "
        f"{A_['knee_hold_worst_n']['value']} N static worst case (Calculated) and the L16's 200 N rating "
        "(Supplier-published). Bench S8.11 must show the unpowered L16 holds at least this.")
    add("")
    add("## 7. Targets for bench S8.12 (coast and roll on the 20 deg ramp)")
    add("")
    add("Pass on the bench: within 50 % of the x1 value (BENCH_2A_STAGES). The x0.5 to x2 drag runs give the spread "
        "the real gearbox drag may cause.")
    add("")
    add("| Bench run | Simulated, drag x1 | Spread, drag x0.5 to x2 |")
    add("|---|---|---|")
    for lab, key in (("From rest, released (distance in 0.5 s / 1 s)", "Slope: from rest"),
                     ("From 0.25 m/s down, e-stop (distance in 0.5 s / 1 s)", "Slope straight down at 0.25 m/s")):
        def d(k, mk):
            m_ = e[f"{key} | coast, drag x{k}"]["marks"].get(mk)
            return m_["dist_mm"] if m_ else None
        add(f"| {lab} | {_f(d('1', '0.5s'), 0)} / {_f(d('1', '1s'), 0)} mm | "
            f"{_f(d('2', '1s'), 0)} to {_f(d('0.5', '1s'), 0)} mm in 1 s |")
    add("")
    add(f"The bench ramp is {A_['bench_ramp_mm']['value']:g} mm long and the robot 620 mm, so about 0.58 m of roll "
        "fits: a start at 0.50 m/s (the old S8.12 text) cannot be done on it; S8.12 now uses the Slope speed, 0.25 "
        "m/s, and a catch rope.")
    add("")
    add("## 8. Timestep check")
    add("")
    n_dis = len(out["timestep_disagreements"])
    add(f"The two time steps are compared number by number (within 10 % or a small absolute band): "
        f"{'all agree' if not n_dis else f'{n_dis} disagree'}. On the slope the worst cases are compared. Per-wheel peak loads are judged "
        "through the peak / static ratio only.")
    if n_dis:
        add("")
        add("**This check does not pass; the limits were not changed.** The runs that disagree:")
        add("")
        for p, x, y in out["timestep_disagreements"]:
            add(f"- {p.replace('/estop/', '').replace(' | ', ', ')}: {x} at the coarse step, {y} at the fine one")
    add("")
    add("**What was wrong until 2026-12-29.** The e-stop runs used 2 and 1 ms steps, one perfectly straight start, and MuJoCo's soft friction. Six numbers "
        "disagreed. Three causes: (1) with soft friction a steering joint creeps although the push is below its friction, so the front wheels turned "
        "outwards and braked the robot; (2) 2 ms was too coarse for the turn on the flat, which stopped 11 % short; (3) from a perfectly straight start, "
        "rounding decided when the wheels turned out. The old page said that at twice the drag the robot sometimes stops, which was too kind. "
        "The 10 % limit was not changed.")
    add("")
    add("**The first proof run of the new check did not pass either.** All rolling distances, top speeds and *rolls away* held, also from 160 unseen starts. Two things "
        "failed: the speed after 1 s in the tightest turn on the slope (10.05 % apart), which now runs at a finer step, and the knee force of single slope "
        "runs, which is now judged only as the largest of all runs, the number the pages use. The second proof used new random starts.")
    add("")
    add("**The drop off the kerb, 2026-12-29.** With the steering clamps (12.04 kg) one number disagreed: the longest wheel in the air at 0.50 m/s, 0.78 s "
        "against 1.04 s. Seven drops with slightly different speeds gave 0.77 to 0.80 s at 2 ms, and 1.02 to 1.04 s at 1 and at 0.5 ms, so 2 ms was too coarse. "
        "The drops now run at 1 and 0.5 ms; the limit was not changed.")
    add("")
    return "\n".join(L)


if __name__ == "__main__":
    main()
