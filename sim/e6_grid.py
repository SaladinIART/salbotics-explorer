"""Explorer 6 v1.1 (CP-N2, D-048): the VL53L5CX grid sensor on the MuJoCo robot, its hand-sum checks and the tilt sweep.

    .venv/Scripts/python.exe sim/e6_grid.py            # checks and sweep, about 1 min; writes sim/out/e6_grid_check.json

The model (Simulated; every input below carries its label):
- 8 x 8 zones, each a bundle of rays cast against the world AND the robot's own parts, so a wheel or an arm in the view
  is seen like anything else.
- What comes back from a surface: reflectance x cos(angle of incidence) / distance^2, added over the zone's rays. A zone
  reads only when that sum reaches what the datasheet's grey card gives at its guaranteed range. So a small, dark or
  grazing surface is lost earlier than a card held square to the sensor.
- Things closer together than the sensor can separate merge into one reading, their signal-weighted mean.
- The reading is the straight-ahead (perpendicular) distance, not the slant distance.
PLC view: 64 analogue distance inputs, each with a "quality good" bit.
"""
from __future__ import annotations

import json
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"):          # one thread a worker: the sweep already uses the cores
    os.environ.setdefault(_k, "1")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import e6_checks as C  # noqa: E402

OUT = HERE / "out" / "e6_grid_check.json"
DS = "ST DS13754 rev 13"
A = {
    "modes": ((4, 8), f"Supplier-published ({DS}): the same sensor reads 8 x 8 or 4 x 4 zones, set by software"),
    "fov_deg": (45.0, f"Supplier-published ({DS} table 2): 45 deg across and 45 deg up"),
    "frame_s": ({8: 1 / 15, 4: 1 / 30}, f"Supplier-published ({DS} tables 19, 20): the frame rates the ranges below are given at"),
    "range_m": ({8: {"dark": (0.90, 0.60), "sun": (0.60, 0.40)}, 4: {"dark": (1.90, 1.80), "sun": (0.90, 0.85)}},
                f"Supplier-published ({DS} tables 19, 20): guaranteed range (inner, corner zones) on a 17 % grey card, in "
                "the dark and in 5 klux of daylight; zones between are interpolated (Assumption)"),
    "card_rho": (0.17, f"Supplier-published ({DS}): the grey card's reflectance"),
    "err": ({8: {"dark": 0.05, "sun": 0.11}, 4: {"dark": 0.05, "sun": 0.08}},
            f"Supplier-published ({DS} table 21, grey card): error past 200 mm, 2.7 sigma"),
    "err_near_m": (0.015, f"Supplier-published ({DS} table 21): +/-15 mm up to 200 mm, 2.7 sigma"),
    "err_fixed_share": (0.5, "Assumption: half of the error's variance is a fixed offset of each zone, half is new each frame"),
    "merge_m": (0.60, "Assumption: two things in one zone closer than 600 mm merge (ST gives this for the sister part VL53L8CX)"),
    "perp": (True, "ST staff on the ST community forum: the chip turns slant distance into perpendicular distance; not in the "
                   "datasheet, so check it on the bench"),
    "rays": ({8: 4, 4: 8}, "Design: 1024 rays a sensor, 16 or 64 a zone"),
    "floor_rho": (0.17, "Assumption: a dark grey floor, like the datasheet's grey card. Black or shiny floors are worse"),
}
# Tilt, height and place from sweep(). The sideways angles are wider than its choice (5 and 15 deg) since CP-N5: with the real
# firmware, a 50 mm block at the outer side of a tyre was seen too late (sweep() only tried 50 and 225 mm from the middle).
# Drawn with brackets in the CAD since CP-N6 (build_rover2.py "grid"; a test keeps both the same). x forward, y left (a pair, one each side), z up from the floor at drive height.
FRONT = {"n": 8, "x": 0.200, "y": 0.020, "z": 0.225, "yaw_out": 27, "pitch": 30.0}
REAR = {"n": 8, "x": -0.190, "y": 0.030, "z": 0.195, "yaw_out": 25, "pitch": 35.0}
BRAKE_M = {0.50: 0.120, 0.25: 0.060}      # Simulated 120 mm at 0.50 m/s (CP-V11b); Calculated half at half the speed (upper bound)
KEEP_M = 0.050                            # Owner (D-048): at least 50 mm left
SCAN_S = 0.020                            # Design: the brain's scan
BODY_Z0 = -0.001                          # Simulated: the body frame at drive height (the mounts are given from the floor)
EDGE_DROPS = (0.15, 1.0)                  # Owner: the 150 mm kerb's edge; Assumption: a stair well or table, no floor in range
BLOCK_H = (0.05, 0.10)                    # Owner (D-048)
BLOCK_W, BLOCK_L = 0.10, 0.25             # Assumption: a foot
MOUNT_DEG = 2.5                           # Assumption: a printed bracket and its screws may sit this far off
LEAN_DEG = 2.0                            # Design: a body lean the comparison must not mistake for a block or an edge


def need_m(v, n=8):
    """How far ahead of the tyre something must be seen: 50 mm left + braking + the way covered while two frames agree,
    one frame is on its way and the brain scans."""
    return KEEP_M + BRAKE_M[v] + v * (3 * A["frame_s"][0][n] + SCAN_S)


class Grid:
    """One sensor fixed on the robot's body. pos_m: on the body frame (m). yaw: + = to the left. pitch: + = down."""

    def __init__(self, m, pos_m, yaw_deg, pitch_deg, light="sun", rng=None, rays=None, floor_rho=None, n=8):
        self.m, self.light, self.rng = m, light, rng
        self.body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "body")
        self.pos = np.array(pos_m, dtype=float)
        k = rays or A["rays"][0][n]
        self.n = n
        t = math.tan(math.radians(A["fov_deg"][0] / 2))
        e = (np.arange(n * k) + 0.5) / (n * k) * 2 * t - t       # equal steps on a flat wall (Assumption: a plain lens)
        up, left = np.meshgrid(-e, -e, indexing="ij")            # row 0 at the top, column 0 at the left of the scene
        v = np.stack([np.ones_like(up), left, up], -1)
        self.off = 1.0 / np.linalg.norm(v, axis=-1)              # cos of the ray's angle off the sensor's axis
        v *= self.off[..., None]
        z = lambda a: a.reshape(n, k, n, k, -1).transpose(0, 2, 1, 3, 4).reshape(n * n, k * k, -1)
        p, y = math.radians(pitch_deg), math.radians(yaw_deg)
        Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
        Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
        self.R = Rz @ Ry
        self.v, self.off = z(v) @ self.R.T, z(self.off)[..., 0]
        c = (np.arange(n) + 0.5) / (n / 2) - 1                   # 0 at the middle, 1 at the edge
        r = np.hypot(*np.meshgrid(c, c, indexing="ij")).ravel()
        r = (r - r.min()) / (r.max() - r.min())
        inner, corner = A["range_m"][0][n][light]
        self.range = inner + (corner - inner) * r
        self.need = (self.off ** 3).mean(1) / np.square(self.range)   # the grey card square to the sensor at that range:
        #                                                               a corner zone sees it slanted and further away
        self.rho_world = floor_rho or A["floor_rho"][0]
        nr = n * n * k * k
        self._id, self._d, self._n, self._nr = np.zeros(nr, np.int32), np.zeros(nr), np.zeros(3 * nr), nr
        self._sd = lambda q: np.where(q <= 0.2, A["err_near_m"][0], A["err"][0][n][light] * q) / 2.7
        self._live = math.sqrt(1 - A["err_fixed_share"][0])
        self.with_noise(rng)

    def with_noise(self, rng):
        self.rng = rng
        self._fixed = rng.normal(0, math.sqrt(A["err_fixed_share"][0]), self.n ** 2) if rng is not None else np.zeros(self.n ** 2)
        return self

    def look(self, d, lean_deg=0.0):
        """One frame without noise: (reading m, or inf for no target), signal over the needed signal, own-part zones."""
        return self.read(*self.cast(d, lean_deg))

    def cast(self, d, lean_deg=0.0):
        """The rays: distance, weight (what comes back) and whether a robot part was hit. The same in any light."""
        Rb = d.xmat[self.body].reshape(3, 3)
        if lean_deg:
            a = math.radians(lean_deg)
            Rb = Rb @ np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
        o = d.xpos[self.body] + Rb @ self.pos
        v = self.v @ Rb.T
        # no cut-off here: MuJoCo then also drops the endless floor once its centre is further away than the cut-off
        mujoco.mj_multiRay(self.m, d, o, v.ravel(), None, 1, -1, self._id, self._d, self._n, self._nr, mujoco.mjMAXVAL)
        shp = v.shape[:2]
        r = self._d.reshape(shp).copy()
        hit = r > 0
        r[~hit] = np.inf
        cosi = np.abs(np.einsum("ijk,ijk->ij", self._n.reshape(*shp, 3), v))
        gid = self._id.reshape(shp)
        own = hit & (self.m.geom_bodyid[np.maximum(gid, 0)] > 0)
        rho = np.where(own, A["card_rho"][0], self.rho_world) / A["card_rho"][0]
        with np.errstate(divide="ignore", invalid="ignore"):
            w = np.where(hit, rho * cosi / np.square(r), 0.0) / shp[1]
        return r, w, own

    def read(self, r, w, own):
        need = self.need
        out, sig = np.full(len(r), np.inf), np.zeros(len(r))
        left = np.isfinite(r)
        for _ in range(3):                                       # the nearest thing strong enough is reported
            near = np.where(left, r, np.inf).min(1)
            grp = left & (r <= near[:, None] + A["merge_m"][0])
            s = (w * grp).sum(1)
            dist = np.where(np.isfinite(r), r, 0.0) * (self.off if A["perp"][0] else 1.0)
            with np.errstate(divide="ignore", invalid="ignore"):
                q = (w * grp * dist).sum(1) / s
            new = ~np.isfinite(out) & (s >= need)
            out[new] = q[new]
            sig = np.where(np.isfinite(out) & ~new, sig, np.maximum(sig, s / np.maximum(need, 1e-9)))
            left &= ~grp
        return out, sig, own.any(1)

    def frame(self, d):
        """One frame as the brain gets it: 64 whole millimetres and 64 'good' bits (status 5), with noise if rng was given."""
        q, _, _ = self.look(d)
        ok = np.isfinite(q)
        q = np.where(ok, q, 0.0)
        if self.rng is not None:
            q = q + self._sd(q) * (self._fixed + self._live * self.rng.normal(size=q.size)) * ok
        return np.rint(np.maximum(q, 0) * 1000).astype(int), ok


def mount(m, p, sign=1, count=2, **kw):
    """The sensors of one end (sign +1 front, -1 rear), from the floor at drive height; count 1 = one in the middle."""
    dz = BODY_Z0
    turn = 0.0 if sign > 0 else 180.0
    if count == 1:
        return [Grid(m, (p["x"], 0.0, p["z"] - dz), turn, p["pitch"], n=p["n"], **kw)]
    return [Grid(m, (p["x"], s * p["y"], p["z"] - dz), turn + sign * s * p["yaw_out"], p["pitch"], n=p["n"], **kw)
            for s in (1, -1)]


# ------------------------------------------------------------------ worlds and poses
_POSES = {}
_WORLD = []
PLAT = 1.0                                                     # the robot stands on a 1 m high platform, so an edge can drop


def world():
    """Robot, platform, a movable block, a movable lower floor. Moving them needs only new geom positions."""
    g = [("plat", (0, 0, PLAT / 2), (3.0, 3.0, PLAT / 2)), ("low", (20, 0, 0.0), (3.0, 3.0, 0.01)),
         ("block", (30, 0, 0), (BLOCK_L / 2, BLOCK_W / 2, 0.05))]
    return C.build(g, 0.002, C.A["mu"][0])


def poses():
    """Settled robots on the level: drive height, knees at both ends, front and rear wheels steered 60 deg both ways."""
    if _POSES:
        return _POSES
    lo, hi = (math.radians(x) for x in C.LINKS["links"]["front_L"]["joint"]["range_deg"])
    for name, knee, steer in (("drive", 0, 0), ("knees_low", 1, 0), ("knees_high", -1, 0), ("steer_left", 0, 1), ("steer_right", 0, -1)):
        m = world()
        r = C.Robot(m, z0=PLAT)
        rate = (hi - lo) / 6.25
        for i in range(int((5.0 if knee else 1.5) / 0.002)):
            r.wheels(np.zeros(6), 0.002)
            r.steer([steer * math.radians(60) * k for k in (-1, 1, -1, 1)])
            for a in r.kact:
                r.d.ctrl[a] = knee * rate
            r.step()
        _POSES[name] = r.d.qpos.copy()
    return _POSES


def tyre_x(m, d, sign):
    """The outer face of the leading tyres in the direction of travel (sign +1 front, -1 rear)."""
    x = [sign * d.geom_xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, w)][0] for w in C.WHEELS]
    return max(x) + C.R_W


def place(m, d, what=None, gap=None, sign=1, y=0.0, h=0.05, drop=0.15, tyre=0.0):
    ids = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n) for n in ("plat", "low", "block")}
    m.geom_pos[ids["plat"]] = (0, 0, PLAT / 2)
    m.geom_pos[ids["low"]], m.geom_pos[ids["block"]] = (20, 0, 0), (30, 0, 0)
    if what == "edge":
        m.geom_pos[ids["plat"]][0] = sign * (tyre + gap - 3.0)
        m.geom_pos[ids["low"]] = (sign * (tyre + gap + 3.0), 0, PLAT - drop - 0.01)
    elif what in ("block", "wall"):
        w = (BLOCK_L / 2, BLOCK_W / 2, h / 2) if what == "block" else (BLOCK_L / 2, 1.0, 0.5)
        m.geom_size[ids["block"]] = w
        m.geom_rbound[ids["block"]] = float(np.linalg.norm(w))
        m.geom_aabb[ids["block"]] = [0, 0, 0, *w]
        m.geom_pos[ids["block"]] = (sign * (tyre + gap + BLOCK_L / 2), y, PLAT + w[2])
    mujoco.mj_kinematics(m, d)


KEYS = ("n", "x", "y", "z", "yaw_out", "pitch")


def told(q, base):
    """Zones that tell of something: (shorter = a low thing or a wall, longer or lost = an edge), beyond the noise and the
    lean. A plain yardstick to compare mountings with; the robot's own logic is CP-N3."""
    lim, q0, sig0 = base
    near = (q < q0 - lim) | (np.isfinite(q) & ~np.isfinite(q0))
    far = (sig0 >= 1.5) & (q > q0 + lim)                          # 1.5: a floor zone near its range limit may drop out by itself
    return near.sum(-1), far.sum(-1)


def baseline(s, d):
    q0, sig0, own = s.look(d)
    lean = np.zeros_like(q0)
    with np.errstate(invalid="ignore"):
        for a in (-LEAN_DEG, LEAN_DEG):
            q = s.look(d, a)[0]
            lean = np.maximum(lean, np.where(np.isfinite(q) & np.isfinite(q0), np.abs(q - q0), 0.0))
        lim = np.where(np.isfinite(q0), 3 * s._sd(np.where(np.isfinite(q0), q0, 1.0)) + lean, 0.0)
    return (lim, q0, sig0), own


GAPS = np.round(np.arange(0.50, 0.019, -0.02), 3)
LIGHTS = ("sun", "dark")


def cases(sign):
    out = {f"edge {int(x * 1000)} mm": dict(what="edge", drop=x) for x in EDGE_DROPS}
    for h in BLOCK_H:                                             # left only: the pair is symmetric
        for y in (0.225, 0.15, 0.05):                             # 225: the block's far side lines up with the tyre's outside
            out[f"block {int(h * 1000)} mm, y {int(y * 1000)}"] = dict(what="block", h=h, y=y)
    out["wall"] = dict(what="wall")
    return out


def judge(p, sign, count, pose="drive", saved=None):
    """For one mounting, in both lights: the largest gap (tyre to object) from which at least two zones of one sensor see
    each case, three 20 mm steps running (0 = never)."""
    _POSES.update(saved or {})
    if not _WORLD:                                                # one world a worker: only the block and the edge move
        _WORLD.append(world())
    m = _WORLD[0]
    d = mujoco.MjData(m)
    d.qpos[:] = poses()[pose]
    place(m, d)
    S = {li: mount(m, p, sign, count, light=li) for li in LIGHTS}
    B, own = {}, 0
    for li in LIGHTS:
        b, o = zip(*(baseline(s, d) for s in S[li]))
        B[li], own = b, int(sum(x.sum() for x in o))
    t = tyre_x(m, d, sign)
    out = {li: {} for li in LIGHTS}
    for name, c in cases(sign).items():
        k = 1 if c["what"] == "edge" else 0
        run, start = dict.fromkeys(LIGHTS, 0), {}
        for g in GAPS:
            todo = [li for li in LIGHTS if name not in out[li]]
            if not todo:
                break
            place(m, d, gap=float(g), sign=sign, tyre=t, **c)
            raw = [s.cast(d) for s in S["sun"]]
            for li in todo:
                if any(told(s.read(*x)[0], b)[k] >= 2 for s, x, b in zip(S[li], raw, B[li])):
                    if run[li] == 0:
                        start[li] = g
                    run[li] += 1
                    if run[li] == 3:
                        out[li][name] = int(round(start[li] * 1000))
                else:
                    run[li] = 0
        for li in LIGHTS:
            out[li].setdefault(name, 0)
    res = {"own_zones": own, "floor_zones": {li: [int(np.isfinite(b[1]).sum()) for b in B[li]] for li in LIGHTS}}
    for li in LIGHTS:
        pick = lambda w: min(v for k, v in out[li].items() if w in k)
        res[li] = {"edge_mm": pick("edge"), "low_mm": pick("block"), "wall_mm": out[li]["wall"], "cases": out[li]}
        res[li]["worst_mm"] = min(res[li]["edge_mm"], res[li]["low_mm"])
    return res


def _job(a):
    return judge(*a)


def score(r):
    return (r["own_zones"] == 0, r["dark"]["worst_mm"] + r["sun"]["worst_mm"], r["dark"]["low_mm"] + r["sun"]["low_mm"])


def sweep(pool):
    """Every mounting tried at both ends, then a finer pass around the best. Best = no robot part in view, then the worst
    distance seen, room light and daylight added, with the bracket up to 2.5 deg off."""
    ends = (("front", 1, FRONT["x"]), ("rear", -1, REAR["x"]))
    go = lambda jobs: [{**p, "count": c, **r} for (p, s, c), r in zip(jobs, pool.map(
        _job, [(p, s, c, "drive", dict(_POSES)) for p, s, c in jobs], chunksize=3))]
    jobs = [({"n": n, "x": x, "y": y, "z": z, "yaw_out": w, "pitch": pitch}, sign, count)
            for _, sign, x in ends for n in A["modes"][0] for pitch in (15, 20, 25, 30, 35, 40) for z in (0.185, 0.215)
            for y, w, count in ([(0.0, 0, 1)] if n == 8 else []) + [(0.08, w, 2) for w in (-20, 0, 10, 20)]
            + ([(0.03, w, 2) for w in (10, 20)] if z < 0.2 else [])]
    rows = go(jobs)
    res, fine = {}, []
    for end, sign, _ in ends:
        res[end] = [r for r, j in zip(rows, jobs) if j[1] == sign]
        b = max(res[end], key=score)
        fine += [({**{k: b[k] for k in KEYS}, "pitch": b["pitch"] + dp, "yaw_out": b["yaw_out"] + dw, "z": z}, sign, b["count"])
                 for dp in (-5, -2.5, 0, 2.5, 5) for dw in ((-5, 0, 5) if b["count"] == 2 else (0,)) for z in (b["z"], b["z"] + 0.01)]
    done = list(zip(go(fine), fine))
    best = {}
    for end, sign, _ in ends:                                     # the choice: judged with the mounting error in
        rows = [r for r, j in done if j[1] == sign]
        res[end] += rows
        at = {(r["pitch"], r["yaw_out"], r["z"]): r for r in rows}
        sure = []
        for (q, w, z), row in at.items():
            near = [at.get((q + a, w, z)) for a in (-MOUNT_DEG, 0, MOUNT_DEG)]
            if all(near):
                s = {li: {k: min(o[li][k] for o in near) for k in ("edge_mm", "low_mm", "wall_mm", "worst_mm")} for li in LIGHTS}
                sure.append((row, {**s, "own_zones": max(o["own_zones"] for o in near)}))
        best[end] = max(sure, key=lambda x: score(x[1]))
    return res, best


# ------------------------------------------------------------------ checks
def flat_world(extra=()):
    """The settled robot on MuJoCo's own floor, with world boxes."""
    m = C.build(list(extra), 0.002, C.A["mu"][0])
    d = mujoco.MjData(m)
    d.qpos[:] = poses()["drive"]
    d.qpos[2] -= PLAT
    mujoco.mj_kinematics(m, d)
    return m, d


def hand_sums(p=None):
    """The model against sums done by hand, one ray a zone, in the four middle columns:
    a point q ahead on the axis, t = tan(the row's angle under the axis), drops q (sin p + t cos p) and goes forward
    q (cos p - t sin p). Floor: drop = height. Step down: height + 150 mm. Wall face at X: forward = X."""
    p = {**(p or FRONT), "n": 8, "y": 0.0}
    rows = {}
    for what, extra in (("floor", ()), ("wall 0.30 m", [("w", (p["x"] + 0.30 + 0.05, 0, 0.5), (0.05, 1, 0.5))])):
        m, d = flat_world(extra)
        g = mount(m, p, 1, 1, light="dark", rays=1)[0]
        g.need[:] = 0.0                                          # geometry only: no range limit
        q = g.look(d)[0].reshape(8, 8)[:, 2:6]
        Rb = d.xmat[g.body].reshape(3, 3)
        a = math.radians(p["pitch"]) + math.asin(-Rb[2, 0])
        o = d.xpos[g.body] + Rb @ g.pos
        T = math.tan(math.radians(22.5))
        for i in range(8):
            tt = -T + (i + 0.5) * T / 4                           # under the axis is +
            down, fwd = math.sin(a) + tt * math.cos(a), math.cos(a) - tt * math.sin(a)
            hand = o[2] / down if down > 0 else math.inf
            if extra:
                hand = min(hand, (p["x"] + 0.30 - o[0]) / fwd)
            if hand < 3.0:
                rows[f"{what}, row {i}"] = {"hand_mm": round(hand * 1000, 1), "model_mm": round(float(q[i].mean()) * 1000, 1)}
    m = world()
    d = mujoco.MjData(m)
    d.qpos[:] = poses()["drive"]
    place(m, d, "edge", 0.0, 1, drop=0.15, tyre=p["x"])           # the floor ends right under the sensor
    g = mount(m, p, 1, 1, light="dark", rays=1)[0]
    g.need[:] = 0.0
    q = g.look(d)[0].reshape(8, 8)[:, 3]
    a = math.radians(p["pitch"]) + math.asin(-d.xmat[g.body].reshape(3, 3)[2, 0])
    z = (d.xpos[g.body] + d.xmat[g.body].reshape(3, 3) @ g.pos)[2] - PLAT
    for i in range(8):
        tt = -math.tan(math.radians(22.5)) * (1 - (i + 0.5) / 4)
        down = math.sin(a) + tt * math.cos(a)
        if down > 0 and (z + 0.15) / down < 3.0:
            rows[f"150 mm lower floor, row {i}"] = {"hand_mm": round((z + 0.15) / down * 1000, 1), "model_mm": round(float(q[i]) * 1000, 1)}
    worst = max(abs(r["model_mm"] - r["hand_mm"]) for r in rows.values())
    return {"rows": rows, "worst_mm": round(float(worst), 1), "ok": bool(worst <= 2.0)}


def range_card(n, light, zone):
    """How far a big square grey card still reads in one zone: must give back the datasheet's guaranteed range."""
    lo, hi = 0.1, 3.0
    for _ in range(18):
        x = (lo + hi) / 2
        m, d = flat_world([("card", (3.0 + x + 0.05, 0, 3.0), (0.05, 5, 5))])
        d.xpos[1], d.xmat[1] = (3.0, 0, 3.0), np.eye(3).ravel()
        g = Grid(m, (0, 0, 0), 0, 0, light=light, n=n, floor_rho=A["card_rho"][0])
        lo, hi = (x, hi) if np.isfinite(g.look(d)[0][zone]) else (lo, x)
    return lo


def _false(a):
    _POSES.update(a[3])
    return false_alarms(*a[:3])


def false_alarms(p, sign, light, minutes=10, seeds=6):
    """Level floor, robot still, sensor noise only: how often two zones of one sensor tell of something that is not there."""
    m = world()
    d = mujoco.MjData(m)
    d.qpos[:] = poses()["drive"]
    place(m, d)
    n = int(minutes * 60 / A["frame_s"][0][p["n"]])
    one = two = 0
    for seed in range(seeds):
        s = mount(m, p, sign, 2, light=light, rng=np.random.default_rng(seed))[0]
        base, _ = baseline(s, d)
        q0 = base[1]
        ok = np.isfinite(q0)
        qq = np.where(ok, q0, 1.0)
        e = s._sd(qq) * (s._fixed + s._live * s.rng.normal(size=(n, q0.size)))
        hit = np.stack(told(np.where(ok, qq + e, np.inf), base)) >= 2
        one += int(hit.any(0).sum())
        two += int((hit[:, 1:] & hit[:, :-1]).any(0).sum())
    return {"frames": n * seeds, "frames_with_a_false_reading": one, "two_frames_running": two}


def top_speed(seen_mm, n):
    """The speed whose needed distance fits in what is seen (Calculated: need_m with braking in proportion to speed)."""
    return round(max(0.0, (seen_mm / 1000 - KEEP_M) / (BRAKE_M[0.50] / 0.50 + 3 * A["frame_s"][0][n] + SCAN_S)), 2)


def fitted(pool):
    """The mounts in FRONT and REAR, judged like the sweep's choice: every pose, the bracket 2.5 deg off, false alarms."""
    out = {}
    for end, sign, p in (("front", 1, FRONT), ("rear", -1, REAR)):
        ps = list(pool.map(_job, [(p, sign, 2, q, dict(_POSES)) for q in poses()]))
        off = list(pool.map(_job, [({**p, "pitch": p["pitch"] + a}, sign, 2, "drive", dict(_POSES)) for a in (-MOUNT_DEG, 0, MOUNT_DEG)]))
        sure = {li: {k: min(o[li][k] for o in off) for k in ("edge_mm", "low_mm", "wall_mm", "worst_mm")} for li in LIGHTS}
        fa = list(pool.map(_false, [(p, sign, li, dict(_POSES)) for li in LIGHTS]))
        out[end] = {"mount": p, "poses": dict(zip(poses(), ps)), "with_mount_error": sure,
                    "top_speed_mps": {li: top_speed(sure[li]["worst_mm"], p["n"]) for li in LIGHTS}, "false_alarms": dict(zip(LIGHTS, fa))}
    return out


def main():
    poses()
    with ProcessPoolExecutor(min(6, max(1, (os.cpu_count() or 2) - 2))) as pool:
        sw, choice = sweep(pool)
        res = {"_note": "Simulated (CP-N2, D-048). A dark grey floor (17 %); 'dark' = no daylight (a room), 'sun' = 5 klux of "
                        "daylight on it. Distances from the leading tyre. One zone alone never counts.",
               "inputs": {k: {"value": str(v[0]), "source": v[1]} for k, v in A.items()},
               "need_mm": {f"{v:.2f} m/s, {n} x {n}": int(round(need_m(v, n) * 1000)) for v in (0.50, 0.25) for n in (8, 4)},
               "hand_sums": hand_sums(),
               "range_card_m": {f"{n} x {n}, {li}, {w}": round(range_card(n, li, z), 3) for n in (8, 4) for li in LIGHTS
                                for w, z in (("inner", n * n // 2 + n // 2), ("corner", 0))}, "ends": {}}
        for end, sign in (("front", 1), ("rear", -1)):
            rows = sw[end]
            pick = lambda f: max((r for r in rows if f(r)), key=score)
            best, sure = choice[end]
            p = {k: best[k] for k in KEYS}
            ps = list(pool.map(_job, [(p, sign, best["count"], q, dict(_POSES)) for q in poses()]))
            one = max((r for r in rows if r["n"] == best["n"] and r["count"] == 1 and r["pitch"] >= 25),
                      key=lambda r: (r["dark"]["edge_mm"], r["dark"]["cases"]["block 50 mm, y 50"]))
            fa = list(pool.map(_false, [(p, sign, li, dict(_POSES)) for li in LIGHTS]))
            short = lambda r: {**{k: r[k] for k in KEYS}, "count": r["count"], "own_zones": r["own_zones"],
                               **{li: {k: r[li][k] for k in ("edge_mm", "low_mm", "wall_mm")} for li in LIGHTS}}
            res["ends"][end] = {
                "tried": len(rows), "chosen": best, "poses": dict(zip(poses(), ps)),
                "with_mount_error": sure, "top_speed_mps": {li: top_speed(sure[li]["worst_mm"], best["n"]) for li in LIGHTS},
                "best_of": {"8 x 8, two sensors": short(pick(lambda r: r["n"] == 8 and r["count"] == 2)),
                            "4 x 4, two sensors": short(pick(lambda r: r["n"] == 4 and r["count"] == 2)),
                            "8 x 8, one sensor": {**short(one), "cases": {li: one[li]["cases"] for li in LIGHTS}}},
                "tilt": [short(max((r for r in rows if r["n"] == best["n"] and r["count"] == best["count"] and r["pitch"] == q),
                                   key=score)) for q in sorted({r["pitch"] for r in rows if r["n"] == best["n"]})
                         if any(r["count"] == best["count"] and r["pitch"] == q and r["n"] == best["n"] for r in rows)],
                "false_alarms": dict(zip(LIGHTS, fa))}
        res["fitted"] = fitted(pool)
    OUT.write_text(json.dumps(res, indent=1) + "\n", encoding="utf-8", newline="\n")
    return res


if __name__ == "__main__":
    if sys.argv[1:] == ["fitted"]:                                # after a change of FRONT or REAR only (seconds, not minutes)
        poses()
        with ProcessPoolExecutor(6) as ex:
            r = {**json.loads(OUT.read_text(encoding="utf-8")), "fitted": fitted(ex)}
        OUT.write_text(json.dumps(r, indent=1) + "\n", encoding="utf-8", newline="\n")
        for e, x in r["fitted"].items():
            print(e, x["mount"], x["top_speed_mps"], x["with_mount_error"], x["false_alarms"], {k: v["own_zones"] for k, v in x["poses"].items()})
        sys.exit()
    r = main()
    print("hand sums: worst", r["hand_sums"]["worst_mm"], "mm;", "needed:", r["need_mm"], r["range_card_m"])
    for e, x in r["ends"].items():
        print(e, "chosen", {k: x["chosen"][k] for k in KEYS}, "count", x["chosen"]["count"], "top speed", x["top_speed_mps"], "sure", x["with_mount_error"])
        for k, v in list(x["best_of"].items()) + [(f"tilt {v['pitch']}", v) for v in x["tilt"]]:
            print("  ", k, v)
        for k, v in x["poses"].items():
            print("  ", k, "own", v["own_zones"], *[(li, v[li]["edge_mm"], v[li]["low_mm"], v[li]["wall_mm"]) for li in LIGHTS])
        print("   false", x["false_alarms"], x["chosen"]["dark"]["cases"], x["chosen"]["sun"]["cases"])
