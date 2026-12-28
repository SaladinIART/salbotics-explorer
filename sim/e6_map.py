"""Explorer 6 map pack (CP-L2, D-049): from lidar turns and the robot's own position estimate, a map and a corrected position.

    m = Mapper()
    m.odometry(t_ms, x, y, heading)                 # often: where the wheels and gyro say the robot is (m, rad)
    fix = m.scan(t_ms_each, angle_each, r_m_each)   # once a lidar turn: Fix(x, y, th, state, ...)

No simulator and no robot in here, only numpy, so the real module can use it as it is. It only makes maps: no safety function
may use it (D-049).

How it works:
1. The wheels say how far the robot moved since the last turn of the lidar. That is the first guess.
2. The guess is pushed until the readings lie on the walls already in the map (least squares on the distance to the nearest
   wall), held back by the guess itself: in a plain corridor the walls say nothing about the way along, the wheels do.
3. Now and then the turn is drawn into the map: a hit where each reading ends, free floor on the way there.
It says so when the readings do not lie on the map ("lost") or cannot fix one direction ("weak").
PLC view: the wheels are an incremental encoder that drifts, the lidar is the reference mark that corrects it all the time.
"""
from __future__ import annotations

import math
from typing import NamedTuple

import numpy as np

CELL_M = 0.05                     # Design: one map square
HALF_M = 20.0                     # Design: the map reaches 20 m each way from the start
CAP_M = 0.45                      # Design: further from a wall than this, a reading pulls no more
SIGMAS_M = (0.15, 0.08, 0.05)     # Design: first look widely, then closely
WHEELS_SD = (0.02, 0.02, math.radians(0.6))   # Design: how far one turn's guess may be off (0.1 s of driving)
READ_SD = 0.03                    # Design: a reading against the 50 mm squares of the map
READS_EACH = 8                    # Design: neighbouring readings see the same wall, so 8 of them count as one
USE_EVERY = 2                     # Design: every second reading is used to match, all are drawn
NEAR_WALL_M = 0.10                # Design: a reading this close to a mapped wall fits
FIT_LOST = 0.5                    # Design: with fewer fitting readings than this share the position is not trusted
MIN_KNOWN = 40                    # Design: too few readings on known ground: nothing to judge by
MIN_SIDE = 10                     # Design: judge the walls facing one way on their own from this many readings
FIT_FOUND, KNOWN_FOUND, TURNS_FOUND = 0.85, 0.7, 20   # Design: once lost, it is found again only when this share fits, on ground
#                                   that is mostly known, for 20 turns (2 s) in a row
CLASH, CLASH_FREE = 5, 3          # Design: this many readings that end on floor seen open this often contradict the map; in a "weak"
#                                   place, where only a few readings tell how far along it is, that already means lost
WALL_READS, WALL_SPAN_M, WALL_FLAT = 5, 0.6, 0.15     # Design: a reading and 5 neighbours each side make a piece of wall if they are
#                                   within this span and this flat (thickness over length)
WEAK_SD_M = 0.05                  # Design: the walls alone fix some direction worse than this
DRAW_M, DRAW_RAD = 0.15, 0.15     # Design: a turn is drawn after moving this far
LEVEL_RAD = math.radians(4)       # Design: tilted more, the beam may see the floor: not drawn
MIN_R_M = 0.20                    # Design: nearer is the robot itself


class Fix(NamedTuple):
    x: float
    y: float
    th: float
    state: str                    # "first", "ok", "weak" (one direction comes from the wheels only) or "lost" (wheels only)
    fit: float                    # share of the readings on known ground that lie on a mapped wall
    weak_dir: float               # rad: the direction the walls do not fix, if weak
    drawn: bool


def facing(xy):
    """For each reading the direction its piece of wall faces (a unit vector), or (0, 0) at corners and loose ends."""
    k = WALL_READS
    if len(xy) < 2 * k + 1:
        return np.zeros_like(xy)
    w = np.stack([np.roll(xy, j, 0) for j in range(-k, k + 1)], 1)
    d = w - w.mean(1, keepdims=True)
    a, b, c = (d[..., 0] ** 2).mean(1), (d[..., 1] ** 2).mean(1), (d[..., 0] * d[..., 1]).mean(1)
    along = 0.5 * np.arctan2(2 * c, a - b)                        # the piece's own direction
    half = np.sqrt(np.square((a - b) / 2) + c * c)
    thick, long = np.sqrt(np.maximum((a + b) / 2 - half, 0)), np.sqrt((a + b) / 2 + half)
    ok = (thick < WALL_FLAT * long) & (np.hypot(*(w[:, 0] - w[:, -1]).T) < WALL_SPAN_M * np.maximum(1, np.hypot(*xy.T) / 4))
    return np.stack([-np.sin(along), np.cos(along)], -1) * ok[:, None]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def compose(a, b):
    """Pose b, given as seen from pose a, in a's own frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]])


def between(a, b):
    """Pose b as seen from pose a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])])


def place(p, xy):
    """Points on the robot put in the map."""
    c, s = math.cos(p[2]), math.sin(p[2])
    return np.stack([p[0] + c * xy[:, 0] - s * xy[:, 1], p[1] + s * xy[:, 0] + c * xy[:, 1]], -1)


class Mapper:
    def __init__(self, lidar_xy=(0.150, 0.0), half_m=HALF_M):
        self.lidar_xy = lidar_xy                                 # where the lidar sits on the robot (m)
        self.n = int(round(2 * half_m / CELL_M))
        self.half = half_m
        self.hits = np.zeros((self.n, self.n), np.float32)
        self.free = np.zeros((self.n, self.n), np.float32)
        self.dist = np.full((self.n, self.n), CAP_M, np.float32)  # to the nearest wall, at most CAP_M
        self._odo = []
        self.pose = None                                         # where the robot is on the map, at the last turn
        self._guess_from = None                                  # the wheels' position at the last turn
        self._drawn_at = None
        self._lost, self._good = False, 0
        self._seen = None                                        # the squares drawn so far lie between these two

    # ------------------------------------------------------------ in
    def odometry(self, t_ms, x, y, th):
        if self._odo and t_ms <= self._odo[-1][0]:
            return
        if self._odo:
            th = self._odo[-1][3] + wrap(th - self._odo[-1][3])
        self._odo.append((t_ms, x, y, th))
        if len(self._odo) > 400:
            del self._odo[:200]

    def wheels_at(self, t_ms):
        o = np.array(self._odo)
        return np.stack([np.interp(t_ms, o[:, 0], o[:, k]) for k in (1, 2, 3)], -1)

    def scan(self, t_ms, angle, r_m, tilt_rad=0.0):
        """One turn of the lidar: when, in which direction (+ = left) and how far; 0 m = nothing came back. None: no wheels yet."""
        if not self._odo:
            return None
        xy, now = self._straighten(np.asarray(t_ms, float), np.asarray(angle), np.asarray(r_m, float))
        guess = now.copy() if self.pose is None else compose(self.pose, between(self._guess_from, now))
        state, fit, weak = "first", 1.0, 0.0
        if self._drawn_at is not None:
            n = facing(xy)
            p, H = self._match(guess, xy[::USE_EVERY], n[::USE_EVERY])
            fit, known, clash = self.fit(p, xy, n)
            w, v = np.linalg.eigh(np.linalg.inv(H + 1e-9 * np.eye(3))[:2, :2])
            is_weak = math.sqrt(w[1]) > WEAK_SD_M
            if self._lost:
                self._good = self._good + 1 if fit >= FIT_FOUND and clash < CLASH and known >= max(MIN_KNOWN, KNOWN_FOUND * len(xy)) else 0
                self._lost = self._good < TURNS_FOUND
            else:
                self._lost, self._good = known < MIN_KNOWN or fit < FIT_LOST or (is_weak and clash >= CLASH), 0
            if self._lost:
                state = "lost"
                p = p if self._good else guess                    # it may fit: follow it, but do not trust or draw it yet
            else:
                state = "ok"
                if is_weak:
                    state, weak = "weak", math.atan2(v[1, 1], v[0, 1])
            guess = p
        self.pose, self._guess_from = guess, now
        draw = len(xy) >= MIN_KNOWN and state != "lost" and abs(tilt_rad) < LEVEL_RAD and (
            self._drawn_at is None or math.hypot(*(guess - self._drawn_at)[:2]) > DRAW_M or abs(wrap(guess[2] - self._drawn_at[2])) > DRAW_RAD)
        if draw:
            self._draw(guess, xy)
            self._drawn_at = guess.copy()
        return Fix(guess[0], guess[1], wrap(guess[2]), state, fit, weak, draw)

    def _straighten(self, t_ms, angle, r):
        """The turn's points on the robot, all as if seen at its end: the robot moved while the lidar turned."""
        now = self.wheels_at(t_ms[-1])
        ok = r > MIN_R_M
        P, a, r = self.wheels_at(t_ms[ok]), angle[ok], r[ok]
        lx, ly = self.lidar_xy
        bx, by = lx + r * np.cos(a), ly + r * np.sin(a)
        c, s = np.cos(P[:, 2]), np.sin(P[:, 2])
        wx, wy = P[:, 0] + c * bx - s * by - now[0], P[:, 1] + s * bx + c * by - now[1]
        c, s = math.cos(now[2]), math.sin(now[2])
        return np.stack([c * wx + s * wy, -s * wx + c * wy], -1), now

    # ------------------------------------------------------------ matching
    def _at(self, field, q, fill):
        """The field between its squares, at q (in squares)."""
        i = np.floor(q).astype(int)
        ok = ((i >= 0) & (i < self.n - 1)).all(1)
        i = np.where(ok[:, None], i, 0)
        f = q - i
        a, b, u, v = i[:, 0], i[:, 1], f[:, 0], f[:, 1]
        z00, z10, z01, z11 = field[a, b], field[a + 1, b], field[a, b + 1], field[a + 1, b + 1]
        z = z00 * (1 - u) * (1 - v) + z10 * u * (1 - v) + z01 * (1 - u) * v + z11 * u * v
        gx = ((z10 - z00) * (1 - v) + (z11 - z01) * v) / CELL_M
        gy = ((z01 - z00) * (1 - u) + (z11 - z10) * u) / CELL_M
        return np.where(ok, z, fill), np.where(ok, gx, 0.0), np.where(ok, gy, 0.0)

    def _match(self, guess, xy, facing, sigmas=SIGMAS_M, trust=WHEELS_SD):
        """The pose near the guess where the points lie on the walls, and how firmly the walls alone hold it (3 x 3)."""
        p, hold = guess.copy(), np.diag(1.0 / np.square(trust))
        H = np.zeros((3, 3))
        for sg in sigmas:
            for _ in range(6):
                w = place(p, xy)
                z, gx, gy = self._at(self.dist, (w + self.half) / CELL_M, CAP_M)
                c, s = math.cos(p[2]), math.sin(p[2])             # a wall can only push the way it faces: the squares' steps must
                nx, ny = c * facing[:, 0] - s * facing[:, 1], s * facing[:, 0] + c * facing[:, 1]    # not hold the robot along it
                g = gx * nx + gy * ny
                gx, gy = g * nx, g * ny
                J = np.stack([gx, gy, -(w[:, 1] - p[1]) * gx + (w[:, 0] - p[0]) * gy], -1)
                k = np.exp(-0.5 * np.square(z / sg)) * (z < min(3 * sg, CAP_M - 1e-3)) / READ_SD ** 2 / READS_EACH * USE_EVERY
                H = (J * k[:, None]).T @ J
                step = np.linalg.solve(H + hold, (J * k[:, None]).T @ z + hold @ (p - guess))
                p = p - step
                if np.abs(step).max() < 1e-4:
                    break
        return p, H

    def fit(self, p, xy, facing):
        """(share of the readings on known ground that lie on a mapped wall, how many are on known ground, how many end on floor
        seen open before). The walls that face along and across are also judged on their own, and the worst counts: one wrong
        end wall in a long corridor is enough."""
        i = np.rint((place(p, xy) + self.half) / CELL_M).astype(int)
        inside = ((i >= 0) & (i < self.n)).all(1)
        i = np.where(inside[:, None], i, 0)
        near = inside & (self.dist[i[:, 0], i[:, 1]] <= NEAR_WALL_M)
        known = near | (inside & (self.free[i[:, 0], i[:, 1]] > 0))
        if not known.any():
            return 0.0, 0, 0
        clash = known & ~near & (self.free[i[:, 0], i[:, 1]] >= CLASH_FREE)
        share = [near.sum() / known.sum()]
        _, v = np.linalg.eigh(facing.T @ facing)
        for u in v.T:
            side = known & (np.abs(facing @ u) > 0.8)
            if side.sum() >= MIN_SIDE:
                share.append(near[side].sum() / side.sum())
        return float(min(share)), int(known.sum()), int(clash.sum())

    # ------------------------------------------------------------ the map
    def walls(self, part=(slice(None), slice(None))):
        return (self.hits[part] >= 1) & (self.hits[part] > 0.25 * self.free[part])

    def _draw(self, p, xy):
        w = place(p, xy)
        end = np.rint((w + self.half) / CELL_M).astype(int)
        ok = ((end >= 0) & (end < self.n)).all(1)
        w, end = w[ok], end[ok]
        o = place(p, np.array([self.lidar_xy]))[0]
        far = np.hypot(*(w - o).T)
        k = int(math.ceil(far.max() / CELL_M)) + 1
        d = np.arange(k) * CELL_M                                 # along each beam, up to one and a half squares before its end
        on = d[None, :] < far[:, None] - 1.5 * CELL_M
        unit = (w - o) / far[:, None]
        q = np.rint((o + unit[:, None, :] * d[None, :, None] + self.half) / CELL_M).astype(int)[on]
        q = np.unique(q[:, 0] * self.n + q[:, 1])                 # each square once a turn
        a = np.rint((o + self.half) / CELL_M).astype(int)
        lo, hi = np.minimum(end.min(0), a), np.maximum(end.max(0), a)
        self._seen = (np.minimum(lo, self._seen[0]), np.maximum(hi, self._seen[1])) if self._seen else (lo, hi)
        part = (slice(lo[0], hi[0] + 1), slice(lo[1], hi[1] + 1))
        before = self.walls(part)
        self.free.ravel()[q] += 1
        np.add.at(self.hits, (end[:, 0], end[:, 1]), 1)
        new = np.argwhere(self.walls(part) != before)
        if len(new):
            self._measure(lo + new.min(0), lo + new.max(0))

    def _measure(self, lo, hi):
        """The distance to the nearest wall again, where the map changed."""
        k = int(round(CAP_M / CELL_M))
        a = np.maximum(lo - 2 * k, 0)
        b = np.minimum(hi + 2 * k + 1, self.n)
        far = float(4 * k * k)
        z = np.where(self.walls((slice(a[0], b[0]), slice(a[1], b[1]))), 0.0, far).astype(np.float32)
        for axis in (0, 1):                                       # squared distance: first along one axis, then the other
            pad = [(k, k) if i == axis else (0, 0) for i in (0, 1)]
            y = np.pad(z, pad, constant_values=far)
            z = np.min([np.take(y, range(k + s, k + s + z.shape[axis]), axis) + s * s for s in range(-k, k + 1)], axis=0)
        z = np.minimum(np.sqrt(z) * CELL_M, CAP_M)
        i = [slice(0 if a[j] == 0 else k, None if b[j] == self.n else -k) for j in (0, 1)]     # the rim lacks its neighbours
        self.dist[a[0]:b[0], a[1]:b[1]][i[0], i[1]] = z[i[0], i[1]]

    def seen(self):
        """The corners (x, y) of the part mapped so far, or of nothing at the start."""
        s = self._seen
        return (s[0] * CELL_M - self.half, s[1] * CELL_M - self.half) if s else (np.zeros(2), np.zeros(2))

    def picture(self):
        """The map as grey values, x to the right and y up: 0 wall, 255 free floor, 160 not seen yet."""
        g = np.full((self.n, self.n), 160, np.uint8)
        g[self.free > 0] = 255
        g[self.walls()] = 0
        return g.T[::-1]
