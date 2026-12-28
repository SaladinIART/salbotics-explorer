"""Explorer 6 map pack (CP-L1, D-049): an optional turning lidar on the MuJoCo robot, and rooms to map.

    r = SilRobot(room("rooms"), lidar=True)     # sim/sil/sil.py; off by default
    r.run(1.0); scans = r.lidar.take()          # the finished turns since the last take()

The model (Simulated; every input below carries its label):
- One beam turns about the lidar's upright axis and measures 5000 times a second, so a turn takes 100 ms. The robot moves
  meanwhile: the readings are cast from where the robot is, every 5 ms.
- The beam also hits the robot's own parts, and the floor when the robot tilts, like the real one.
- A reading comes back when reflectance x cos(angle of incidence) is enough for the distance; a dark or grazing wall is
  lost earlier than a white one met square on.
- Not in the model: the module's mass, glass and mirrors, sunlight, vibration, Wi-Fi. The robot's safety never uses it.
PLC view: one analogue distance input on a turntable, read out once a turn as a table.
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

DS = "LDROBOT D500 kit, Waveshare product page read 2026-12-28"
A = {
    "rate_hz": (5000, f"Supplier-published ({DS}): readings a second"),
    "turns_hz": (10, f"Supplier-published ({DS}): 6 to 13 turns a second, typically 10"),
    "range_m": ((0.03, 12.0), f"Supplier-published ({DS})"),
    "err_m": (((0.5, 0.010), (2.0, 0.020), (12.0, 0.030)), f"Supplier-published ({DS}): +/-10 mm to 0.5 m, 20 mm to 2 m, 30 mm to 12 m"),
    "err_sigma": (2.7, "Assumption: the supplier's +/- is 2.7 sigma, as ST gives it for the grid sensor"),
    "err_fixed_share": (0.5, "Assumption: half of the error's variance is one fixed offset of the unit, half is new each reading"),
    "range_rho": (0.8, "Assumption: the 12 m hold for a white wall met square on"),
    "wall_rho": (0.5, "Assumption: painted walls and furniture. Black things: about 0.05, set with `rho`"),
    "clockwise": (True, "Assumption: turns clockwise seen from above; check it on the real unit"),
}
# On the deck's front sensor holes (M3 at x 140 and 160, y +-40 and +-60; cad/rover/build_rover2.py DECK_HOLES). x forward, y left, z the
# beam's height, all on the body frame, which is about the floor at drive height (m). Design: at 0.300 the front arms cover up to
# 11.5 deg while the knees move to their ends, from 0.310 nothing was in view on the flat, stones, ramp and kerb (Simulated); 10 mm to spare.
MOUNT = (0.150, 0.0, 0.320)
STEP_MS = 5                         # Design: 25 readings at once keep the simulator fast; the robot moves 2.5 mm at most meanwhile


class Lidar:
    """The lidar on the robot's body. rho: {geom name: reflectance} for surfaces unlike a painted wall."""

    def __init__(self, m, pos_m=MOUNT, rng=None, rho=None):
        self.m, self.rng = m, rng
        self.body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "body")
        self.pos = np.array(pos_m, dtype=float)
        self.batch = A["rate_hz"][0] * STEP_MS // 1000
        self.n = A["rate_hz"][0] // A["turns_hz"][0]              # readings a turn
        turn = np.arange(self.n) * 2 * math.pi / self.n
        self.angle = (-turn if A["clockwise"][0] else turn)       # rad on the body, + = to the left, 0 = ahead
        self.v = np.stack([np.cos(self.angle), np.sin(self.angle), np.zeros(self.n)], -1)
        self.rho = np.full(m.ngeom, A["wall_rho"][0])
        for name, value in (rho or {}).items():
            self.rho[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, name)] = value
        self.offset = rng.normal(0, math.sqrt(A["err_fixed_share"][0])) if rng is not None else 0.0
        k = self.batch
        self._ids, self._ds, self._ns = np.zeros(k, np.int32), np.zeros(k), np.zeros(3 * k)
        self._k, self._calls, self._done = 0, 0, []
        self._new()

    def _new(self):
        self._t, self._d, self._cos, self._gid = np.zeros(self.n, int), np.zeros(self.n), np.zeros(self.n), np.zeros(self.n, int)

    def step(self, d, t_ms):
        """Once a millisecond. The beam is cast in batches: the readings of STEP_MS from where the robot is at their end."""
        self._calls += 1
        if self._calls % STEP_MS:
            return
        i = slice(self._k, self._k + self.batch)
        R = d.xmat[self.body].reshape(3, 3)
        v = self.v[i] @ R.T
        # no cut-off here: MuJoCo then also drops the endless floor once its centre is further away than the cut-off
        mujoco.mj_multiRay(self.m, d, d.xpos[self.body] + R @ self.pos, v.ravel(), None, 1, -1, self._ids, self._ds, self._ns,
                           self.batch, mujoco.mjMAXVAL)
        self._t[i], self._d[i], self._gid[i] = t_ms, self._ds, self._ids
        self._cos[i] = np.abs((self._ns.reshape(-1, 3) * v).sum(1))
        self._k = i.stop
        if self._k >= self.n:
            self._done.append(self._finish())
            self._k = 0
            self._new()

    def _finish(self):
        gid, r = np.maximum(self._gid, 0), self._d
        lo, hi = A["range_m"][0]
        ok = (r >= lo) & (r <= hi * np.sqrt(np.minimum(1.0, self.rho[gid] * self._cos / A["range_rho"][0])))
        if self.rng is not None:
            r = r + sd(r) * (self.offset + math.sqrt(1 - A["err_fixed_share"][0]) * self.rng.normal(size=self.n))
        return {"t_ms": self._t, "angle": self.angle, "r_m": np.where(ok, np.round(np.maximum(r, 0.0), 3), 0.0),
                "own": ok & (self.m.geom_bodyid[gid] > 0)}

    def take(self):
        """The finished turns since the last call: t_ms and angle of each reading, r_m (whole mm, 0 = nothing came back).
        own (a robot part) is for checks only: the real lidar does not tell."""
        out, self._done = self._done, []
        return out


def sd(r):
    """One sigma of the error at distance r (m)."""
    r = np.asarray(r)
    e = np.select([r <= far for far, _ in A["err_m"][0]], [err for _, err in A["err_m"][0]], A["err_m"][0][-1][1])
    return e / A["err_sigma"][0]


# ---------------------------------------------------------------- rooms: boxes (name, middle, half sizes) for e6_checks.build
WALL_H, WALL_T = 0.6, 0.10          # Assumption: walls higher than the beam; 100 mm thick


def _walls(tag, *lines):
    """Walls along the axes from (x0, y0) to (x1, y1), the line in the wall's middle."""
    out = []
    for i, (x0, y0, x1, y1) in enumerate(lines):
        half = (max(abs(x1 - x0) / 2, WALL_T / 2), max(abs(y1 - y0) / 2, WALL_T / 2), WALL_H / 2)
        out.append((f"wall_{tag}{i}", ((x0 + x1) / 2, (y0 + y1) / 2, WALL_H / 2), half))
    return out


def _thing(name, x, y, w, l, h=0.5):
    return (f"thing_{name}", (x, y, h / 2), (w / 2, l / 2, h / 2))


def _rooms():
    """Three furnished rooms on a hall, about 8 x 7 m. The robot starts in the hall."""
    return _walls("r", (-1.5, -4, 6.5, -4), (-1.5, 3, 6.5, 3), (-1.5, -4, -1.5, 3), (6.5, -4, 6.5, 3),        # outside
                  (-1.5, -1, 0.6, -1), (1.6, -1, 4.4, -1), (5.4, -1, 6.5, -1), (2.6, -4, 2.6, -1),            # two rooms on the right
                  (-1.5, 1, 1.8, 1), (2.8, 1, 6.5, 1)) + [                                                    # one on the left
        _thing("bed", -0.6, -3.1, 1.4, 0.9), _thing("desk", 2.1, -3.0, 0.7, 1.2), _thing("sofa", 4.6, -3.5, 1.6, 0.7),
        _thing("bin", 6.1, -1.5, 0.3, 0.3), _thing("cupboard", 5.9, 2.6, 0.9, 0.5), _thing("shelf", 0.0, 2.7, 1.8, 0.35),
        _thing("box", 3.6, 2.4, 0.4, 0.4)]


def _twins():
    """Two rooms that look the same from inside, on one hall; only the hall's ends differ."""
    out = _walls("t", (-1.5, -1, 0.5, -1), (1.5, -1, 4.5, -1), (5.5, -1, 7.5, -1), (-1.5, 1, 7.5, 1), (-1.5, -1, -1.5, 1), (7.5, -1, 7.5, 1),
                 (-1, -4, 3, -4), (-1, -4, -1, -1), (3, -4, 3, -1), (3, -4, 7, -4), (7, -4, 7, -1))
    for k, x in enumerate((0.0, 4.0)):
        out += [_thing(f"table{k}", x + 0.2, -3.2, 0.8, 0.6), _thing(f"chest{k}", x + 2.5, -2.0, 0.6, 1.0)]
    return out + [_thing("plant", 7.0, 0.6, 0.4, 0.4)]


def _corridor():
    """20 m long, 1.6 m wide, nothing in it."""
    return _walls("c", (-2, -0.85, 18, -0.85), (-2, 0.85, 18, 0.85), (-2, -0.85, -2, 0.85), (18, -0.85, 18, 0.85))


ROOMS = {"rooms": _rooms, "twins": _twins, "corridor": _corridor}


def room(name):
    return ROOMS[name]()
