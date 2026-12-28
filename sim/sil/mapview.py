"""The live map beside the keyboard demo (CP-L3, D-049): lidar turns and the robot's own `pose` lines go in, a picture comes out.

Used by demo.py (key M). It only listens: the robot's firmware knows nothing of the lidar or the map, and nothing goes back to it.
Everything is Simulated.
"""
from __future__ import annotations

import math
import multiprocessing
import queue
import re
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import e6_lidar as LD  # noqa: E402
import e6_map as M  # noqa: E402

POSE_MS = 50                                    # Design: how often the robot is asked for its position
POSE = re.compile(r"pose x (-?[\d.]+) cm +y (-?[\d.]+) cm +heading (-?[\d.]+) deg")
# colours that differ in brightness too, so they can be told apart without colour vision
UNSEEN, FLOOR, WALL = (150, 156, 164), (248, 249, 250), (20, 24, 28)
MAP_LINE, WHEEL_LINE, BEAM, ROBOT = (0, 90, 181), (220, 110, 0), (200, 30, 60), (0, 90, 181)
EVERY_S = 0.2                                   # Design: the picture five times a second
CLOSED = -1                                     # instead of a key: the map window was closed
SAYS = {"first": "starting", "ok": "sure", "weak": "unsure along the arrow", "lost": "LOST: does not fit the map"}
VIEW_M = 5.0                                    # Design: show at least this much


def tilt(d, body):
    """As the robot's tilt sensor sees it."""
    return math.acos(max(-1.0, min(1.0, d.xmat[body][8])))


class Feed:
    """The robot's side: puts the lidar on a running SilRobot, asks it for its position, and passes both on with to.put()."""

    def __init__(self, robot, to, noise=True):
        self.r, self.to = robot, to
        robot.lidar = LD.Lidar(robot.m, rng=np.random.default_rng([1, 49]) if noise else None)
        robot.L.sil_console(b"pose zero")
        self._wait = []
        to.put(("new", self._true()))

    def _true(self):
        d, b = self.r.d, self.r.r.body
        return np.array([*d.xpos[b][:2], math.atan2(d.xmat[b][3], d.xmat[b][0])])

    def tick(self):
        """Before every simulated millisecond. True: the robot was asked, read its answer right after."""
        if self.r.t_ms % POSE_MS == 0:
            self.r.L.sil_console(b"pose")
            return True
        return False

    def line(self, text):
        """A line the robot printed; True if it was the answer to our question, so nobody else needs to show it."""
        q = POSE.match(text)
        if not q:
            return False
        self.to.put(("pose", self.r.t_ms, float(q[1]) / 100, float(q[2]) / 100, math.radians(float(q[3])), self._true()))
        self._wait += self.r.lidar.take()
        # a turn waits until the wheels have reported from after its end: else the end of it is guessed
        while self._wait and self._wait[0]["t_ms"][-1] <= self.r.t_ms:
            s = self._wait.pop(0)
            self.to.put(("turn", s["t_ms"], s["angle"], s["r_m"], tilt(self.r.d, self.r.r.body)))
        return True


class LiveMap:
    """The map's side. put() takes what a Feed sends; the map starts where the robot stood at "new"."""

    def __init__(self):
        self.put(("new", np.zeros(3)))

    def put(self, msg):
        what = msg[0]
        if what == "new":
            self.start = msg[1]                                  # where the simulator knows it stands
            self.mapper = M.Mapper(lidar_xy=LD.MOUNT[:2])
            self.fix = None
            self.path, self.wheels, self.points = [], [], np.zeros((0, 2))
            self.error_m = self.wheel_error_m = 0.0
            self._last = self._now = None
        elif what == "pose":
            self._last, self._now = msg[1:5], M.between(self.start, msg[5])
            self.mapper.odometry(*self._last)
        elif what == "turn":
            self._scan(*msg[1:])

    def _scan(self, t_ms, angle, r_m, tilt_rad):
        f = self.mapper.scan(t_ms, angle, r_m, tilt_rad)
        if f is None:
            return
        self.fix = f
        w = self.mapper.wheels_at(t_ms[-1])
        since = M.between(w, np.array(self._last[1:]))           # driven since the turn's end, by the wheels: at most 50 ms
        self.error_m = math.hypot(*(M.compose(np.array(f[:3]), since) - self._now)[:2])
        self.wheel_error_m = math.hypot(*(np.array(self._last[1:3]) - self._now[:2]))
        for line, p in ((self.path, f), (self.wheels, w)):
            if not line or math.hypot(p[0] - line[-1][0], p[1] - line[-1][1]) > 0.03:
                line.append((float(p[0]), float(p[1])))
        ok = r_m > M.MIN_R_M
        xy = np.stack([LD.MOUNT[0] + r_m[ok] * np.cos(angle[ok]), LD.MOUNT[1] + r_m[ok] * np.sin(angle[ok])], -1)
        self.points = M.place(f[:3], xy)

    # ------------------------------------------------------------ out
    def text(self):
        """(labels, values) for the corner of the window."""
        if self.fix is None:
            return "Map", "waiting for the first turn of the lidar"
        rows = [("Position on the map", SAYS[self.fix.state]),
                ("Error with the map", f"{100 * self.error_m:.0f} cm"),
                ("Error, wheels only", f"{100 * self.wheel_error_m:.0f} cm")]
        return "\n".join(a for a, _ in rows), "\n".join(b for _, b in rows)

    def image(self, w, h):
        """The map as an RGB picture (h, w, 3), x to the right and y up, everything seen so far in view."""
        from PIL import Image, ImageDraw
        m, C = self.mapper, M.CELL_M
        at = np.array(self.fix[:2]) if self.fix else np.zeros(2)
        lo, hi = m.seen()
        lo, hi = np.minimum(lo, at), np.maximum(hi, at)
        mid = (lo + hi) / 2
        px = min(w / max(hi[0] - lo[0] + 0.6, VIEW_M), h / max(hi[1] - lo[1] + 0.6, VIEW_M))      # pixels a metre
        # each pixel asks which square it shows
        x = np.rint((mid[0] + (np.arange(w) + 0.5 - w / 2) / px + m.half) / C).astype(int)
        y = np.rint((mid[1] - (np.arange(h) + 0.5 - h / 2) / px + m.half) / C).astype(int)
        i, j = np.clip(x, 0, m.n - 1), np.clip(y, 0, m.n - 1)
        part = (slice(i.min(), i.max() + 1), slice(j.min(), j.max() + 1))
        kind = np.where(m.walls(part), 2, np.where(m.free[part] > 0, 1, 0)).astype(np.uint8)
        k = kind[np.ix_(i - i.min(), j - j.min())].T
        k[:, (x < 0) | (x >= m.n)] = 0
        k[(y < 0) | (y >= m.n)] = 0
        im = Image.fromarray(np.array([UNSEEN, FLOOR, WALL], np.uint8)[k])
        if self.fix is None:
            return np.asarray(im)
        d = ImageDraw.Draw(im)
        q = lambda p: [(float(w / 2 + (a - mid[0]) * px), float(h / 2 - (b - mid[1]) * px)) for a, b in np.asarray(p).reshape(-1, 2)]
        for a, b in q(self.points[::3]):
            d.rectangle((a - 1, b - 1, a + 1, b + 1), fill=BEAM)
        for line, colour, width in ((self.wheels, WHEEL_LINE, 2), (self.path, MAP_LINE, 3)):
            if len(line) > 1:
                d.line(q(line), fill=colour, width=width)
        body = lambda p: q(M.place(p, np.array([[0.26, 0], [-0.22, 0.17], [-0.14, 0], [-0.22, -0.17]])))
        d.polygon(body(np.array(self._last[1:])), outline=WHEEL_LINE)
        d.polygon(body(self.fix[:3]), fill=ROBOT if self.fix.state != "lost" else BEAM)
        if self.fix.state == "weak":
            u = 0.6 * np.array([math.cos(self.fix.weak_dir), math.sin(self.fix.weak_dir)])
            d.line(q([at - u, at + u]), fill=BEAM, width=3)
        bar = px                                                  # a metre, bottom right
        d.line((w - 20 - bar, h - 20, w - 20, h - 20), fill=WALL, width=3)
        d.text((w - 20 - bar / 2 - 8, h - 38), "1 m", fill=WALL)
        return np.asarray(im)


class MapWindow:
    """The second window: the map as it grows. Everything on it is Simulated."""
    TOP = 104                                               # pixels for the text above the map

    def __init__(self, hidden=False):
        import glfw
        import mujoco
        self.mj = mujoco
        self.g, self.back = glfw, glfw.get_current_context()
        glfw.window_hint(glfw.VISIBLE, not hidden)
        glfw.window_hint(glfw.FOCUS_ON_SHOW, False)         # the arrow keys keep driving
        self.win = glfw.create_window(820, 820, "Explorer 6 live map (option, Simulated)", None, None)
        glfw.make_context_current(self.win)
        glfw.swap_interval(0)
        self.ctx = mujoco.MjrContext(mujoco.MjModel.from_xml_string("<mujoco/>"), mujoco.mjtFontScale.mjFONTSCALE_100)
        if self.back:
            glfw.make_context_current(self.back)
        self.next = 0.0

    def draw(self, live, shot=None):
        size = self.g.get_framebuffer_size(self.win)
        now = time.perf_counter()
        if size[1] <= self.TOP + 50 or size[0] < 50 or (now < self.next and not shot):
            return
        self.next = now + EVERY_S
        mujoco = self.mj
        w, h = size
        rgb = np.full((h, w, 3), 40, dtype=np.uint8)
        rgb[self.TOP:] = live.image(w, h - self.TOP)
        self.g.make_context_current(self.win)
        full = mujoco.MjrRect(0, 0, w, h)
        mujoco.mjr_drawPixels(np.ascontiguousarray(rgb[::-1]).ravel(), None, full, self.ctx)
        font, pos = mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos
        mujoco.mjr_overlay(font, pos.mjGRID_TOPLEFT, full, *live.text(), self.ctx)
        mujoco.mjr_overlay(font, pos.mjGRID_TOPRIGHT, full, "Blue\nOrange\nRed", "with the map\nwheels only\nlidar, this turn", self.ctx)
        if shot:
            out = np.zeros((h, w, 3), dtype=np.uint8)
            mujoco.mjr_readPixels(out, None, full, self.ctx)
            from PIL import Image
            Image.fromarray(out[::-1]).save(shot)
        self.g.swap_buffers(self.win)
        if self.back:
            self.g.make_context_current(self.back)


def _serve(todo, keys):
    """The map window's own process: takes messages, maps, draws, and sends its key presses back."""
    import glfw
    if not glfw.init():
        keys.put((CLOSED, 1))
        return
    win, live = MapWindow(), LiveMap()
    glfw.set_key_callback(win.win, lambda w, key, sc, act, mods: act != glfw.REPEAT and keys.put((key, act)))
    glfw.set_window_focus_callback(win.win, lambda w, on: None if on else keys.put((CLOSED, 0)))      # let go of all keys
    while not glfw.window_should_close(win.win):
        glfw.poll_events()
        until = time.perf_counter() + EVERY_S                    # behind? then map first, but still show something
        try:
            msg = todo.get(timeout=0.02)
            while msg is not None and time.perf_counter() < until:
                live.put(msg)
                msg = todo.get_nowait()
            if msg is None:
                break
            live.put(msg)
        except queue.Empty:
            pass
        win.draw(live)
    keys.put((CLOSED, 1))
    glfw.terminate()


class MapProcess:
    """A LiveMap with its window in a process of its own. put() never waits."""

    def __init__(self):
        c = multiprocessing.get_context("spawn")
        self._todo, self._keys = c.Queue(), c.Queue()
        self.held = set()
        self.p = c.Process(target=_serve, args=(self._todo, self._keys), daemon=True)
        self.p.start()

    def put(self, msg):
        self._todo.put(msg)

    def pressed(self):
        """The keys pressed in the map window since the last call; CLOSED if it was closed. Keeps `held` up to date."""
        out = []
        while True:
            try:
                key, act = self._keys.get_nowait()
            except queue.Empty:
                break
            if key == CLOSED and not act:
                self.held.clear()
            elif act:
                self.held.add(key)
                out.append(key)
            else:
                self.held.discard(key)
        if not out and not self.p.is_alive():
            out.append(CLOSED)
        return out

    def close(self):
        self._todo.put(None)
        self.p.join(2)
        if self.p.is_alive():
            self.p.terminate()
        for q in (self._todo, self._keys):
            q.cancel_join_thread()
