"""The live map beside the keyboard demo (CP-L3, D-049): lidar turns and the robot's own `pose` lines go in, a picture comes out.

Used by demo.py (key M), where everything is Simulated, and by sim/e6_map_link.py for the real module (CP-L9). It only listens: the
robot's firmware knows nothing of the lidar or the map, and nothing goes back to it.
"""
from __future__ import annotations

import math
import multiprocessing
import os
import queue
import re
import sys
import time
import zipfile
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
AUTOSAVE_S = 5.0                                # Design: how often, and how long the robot must stay sure before a copy counts
TITLE = "Explorer 6 live map (option, Simulated)"
CLOSED = -1                                     # instead of a key: the map window was closed
SAYS = {"first": "starting", "ok": "sure", "weak": "unsure along the arrow", "lost": "LOST: does not fit the map",
        "search": "NOT SURE: drive a little"}
VIEW_M = 5.0                                    # Design: show at least this much


def tilt(d, body):
    """As the robot's tilt sensor sees it."""
    return math.acos(max(-1.0, min(1.0, d.xmat[body][8])))


class Feed:
    """The robot's side: puts the lidar on a running SilRobot, asks it for its position, and passes both on with to.put()."""

    def __init__(self, robot, to, noise=True, auto=None):
        """auto: the file the map is saved in by itself; None: only when asked."""
        self.r, self.to = robot, to
        robot.lidar = LD.Lidar(robot.m, rng=np.random.default_rng([1, 49]) if noise else None)
        robot.L.sil_console(b"pose zero")
        self._wait = []
        to.put(("new", self._true(), auto))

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
            self.real = msg[1] is None                           # a real robot: nobody knows the true position
            self.start = np.zeros(3) if self.real else msg[1]    # where the simulator knows it stands
            self.link = ("", "")
            self.mapper = M.Mapper(lidar_xy=LD.MOUNT[:2])
            self.fix = None
            self.path, self.wheels, self.points = [], [], np.zeros((0, 2))
            self.error_m = self.wheel_error_m = self.error_rad = 0.0
            self._last = self._true = None
            self._wheels_on_map = np.zeros(3)                    # where the wheels' own start lies on the map; None: not known
            self.note = ""
            self.auto = Path(msg[2]) if len(msg) > 2 and msg[2] else None
            self._waiting = None                                 # robot time of the copy that does not count yet
            self._replaces = self.auto is None or not self.auto.exists()      # may an autosave replace the file that is there?
            if self.auto and (self.auto.exists() or self._by_hand().exists()):
                self.note = "there is one from last time: L loads it"
        elif what == "pose":
            self._last, self._true = msg[1:5], msg[5]
            self.mapper.odometry(*self._last)
        elif what == "turn":
            self._scan(*msg[1:])
        elif what == "link":
            self.link = msg[1:]
        elif what == "save":
            self.note = self._save(msg[1])
        elif what == "load":
            self.note = self._load(msg[1])

    def searching(self):
        return self.mapper.finder is not None

    def _save(self, path):
        if self.fix is None or self.fix.state not in ("ok", "weak", "first"):
            return "not saved: it does not know its place"       # a map may be spoiled before it notices; do not keep that
        try:
            self.mapper.save(path, start=self.start)
        except (OSError, ValueError) as e:
            return f"not saved: {e}"
        return f"saved as {Path(path).name}"

    def _by_hand(self):
        return self.auto.with_name(self.auto.name.replace(".auto.", "."))

    def _autosave(self, state, t_ms):
        """Every AUTOSAVE_S while it is sure of its place. A map can be spoiled before the robot notices (someone lifts it), so a copy
        counts only if the robot was sure all the time until the next one. It never touches the map saved by hand."""
        if self.auto is None:
            return
        if state != "ok":
            self._waiting = None
            return
        if self._waiting is not None and t_ms - self._waiting < 1000 * AUTOSAVE_S:
            return
        copy = self.auto.with_name(self.auto.stem + "_waiting.npz")
        try:
            if self._waiting is not None and self._may_replace(copy):
                os.replace(copy, self.auto)
                self._replaces, self.note = True, time.strftime("autosaved at %H:%M:%S")
            self.mapper.save(copy, start=self.start)
            self._waiting = t_ms
        except (OSError, ValueError) as e:
            self._waiting, self.note = None, f"autosave failed: {e}"

    def _may_replace(self, copy):
        """A map just begun must not replace a bigger one from last time."""
        if self._replaces:
            return True
        floor = []
        for p in (copy, self.auto):
            try:
                floor.append(int((M.Mapper.load(p)[0].free > 0).sum()))
            except (OSError, ValueError, KeyError, zipfile.BadZipFile):
                floor.append(0)
        return floor[0] > floor[1]

    def _load(self, path):
        """The newest of the map saved by hand and the autosaved one; the other one if that cannot be read."""
        files = sorted((p for p in {Path(path), self.auto} if p and p.exists()), key=lambda p: p.stat().st_mtime, reverse=True)
        if not files:
            return "none saved here yet: S saves"
        bad = ""
        for p in files:
            try:
                mapper, more = M.Mapper.load(p)
                start = more["start"]                            # only for the errors shown, which only a simulator knows
            except (OSError, ValueError, KeyError, zipfile.BadZipFile) as e:
                bad = bad or f"{p.name} cannot be read: {e}"
                continue
            self.mapper, self.start = mapper, start
            self.fix, self._wheels_on_map, self._waiting = None, None, None
            self.path, self.wheels, self.points = [], [], np.zeros((0, 2))
            self._replaces = self._replaces or p == self.auto
            return f"{p.name} loaded" + (f" ({bad})" if bad else "")
        return bad

    def _scan(self, t_ms, angle, r_m, tilt_rad):
        f = self.mapper.scan(t_ms, angle, r_m, tilt_rad)
        if f is None:
            return
        self.fix = f
        self._autosave(f.state, int(t_ms[-1]))
        if f.state == "search":
            self.path, self.wheels, self.points, self._wheels_on_map = [], [], np.zeros((0, 2)), None
            return
        raw, last = self.mapper.wheels_at(t_ms[-1]), np.array(self._last[1:])
        since = M.between(raw, last)                             # driven since the turn's end, by the wheels: at most 50 ms
        if self._wheels_on_map is None:                          # just found: from here the wheels are compared again
            self._wheels_on_map = M.compose(np.array(f[:3]), M.between(raw, np.zeros(3)))
        w, last = M.compose(self._wheels_on_map, raw), M.compose(self._wheels_on_map, last)
        self.wheels_now = last
        if not self.real:
            now = M.between(self.start, self._true)
            off = M.between(now, M.compose(np.array(f[:3]), since))
            self.error_m, self.error_rad = math.hypot(off[0], off[1]), abs(off[2])
            self.wheel_error_m = math.hypot(*(last - now)[:2])
        for line, p in ((self.path, f), (self.wheels, w)):
            if not line or math.hypot(p[0] - line[-1][0], p[1] - line[-1][1]) > 0.03:
                line.append((float(p[0]), float(p[1])))
        ok = r_m > M.MIN_R_M
        xy = np.stack([LD.MOUNT[0] + r_m[ok] * np.cos(angle[ok]), LD.MOUNT[1] + r_m[ok] * np.sin(angle[ok])], -1)
        self.points = M.place(f[:3], xy)

    # ------------------------------------------------------------ out
    def text(self):
        """(labels, values) for the corner of the window."""
        if self.real:
            return ("Position on the map\nLidar module\nRobot\nMap file",
                    "\n".join([SAYS[self.fix.state] if self.fix else "waiting for the first turn of the lidar", *self.link, self.note or "-"]))
        if self.fix is None:
            return "Map\nMap file", f"waiting for the first turn of the lidar\n{self.note or '-'}"
        rows = [("Position on the map", SAYS[self.fix.state]),
                ("Error with the map", "?" if self.searching() else f"{100 * self.error_m:.0f} cm"),
                ("Error, wheels only", "?" if self.searching() else f"{100 * self.wheel_error_m:.0f} cm"),
                ("Map file", self.note or "-")]
        return "\n".join(a for a, _ in rows), "\n".join(b for _, b in rows)

    def image(self, w, h):
        """The map as an RGB picture (h, w, 3), x to the right and y up, everything seen so far in view."""
        from PIL import Image, ImageDraw
        m, C = self.mapper, M.CELL_M
        known = self.fix is not None and self.fix.state != "search"
        at = np.array(self.fix[:2]) if known else np.zeros(2)
        lo, hi = m.seen()
        if known:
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
        body = lambda p: q(M.place(p, np.array([[0.26, 0], [-0.22, 0.17], [-0.14, 0], [-0.22, -0.17]])))
        if not known:
            for p in self.mapper.finder.left():                  # every place it could be
                d.polygon(body(p), outline=BEAM, width=2)
            return np.asarray(im)
        for a, b in q(self.points[::3]):
            d.rectangle((a - 1, b - 1, a + 1, b + 1), fill=BEAM)
        for line, colour, width in ((self.wheels, WHEEL_LINE, 2), (self.path, MAP_LINE, 3)):
            if len(line) > 1:
                d.line(q(line), fill=colour, width=width)
        d.polygon(body(self.wheels_now), outline=WHEEL_LINE)
        d.polygon(body(self.fix[:3]), fill=ROBOT if self.fix.state != "lost" else BEAM)
        if self.fix.state == "weak":
            u = 0.6 * np.array([math.cos(self.fix.weak_dir), math.sin(self.fix.weak_dir)])
            d.line(q([at - u, at + u]), fill=BEAM, width=3)
        bar = px                                                  # a metre, bottom right
        d.line((w - 20 - bar, h - 20, w - 20, h - 20), fill=WALL, width=3)
        d.text((w - 20 - bar / 2 - 8, h - 38), "1 m", fill=WALL)
        return np.asarray(im)


class MapWindow:
    """The second window: the map as it grows."""
    TOP = 104                                               # pixels for the text above the map

    def __init__(self, hidden=False, title=TITLE):
        import glfw
        import mujoco
        self.mj = mujoco
        self.g, self.back = glfw, glfw.get_current_context()
        glfw.window_hint(glfw.VISIBLE, not hidden)
        glfw.window_hint(glfw.FOCUS_ON_SHOW, False)         # the arrow keys keep driving
        self.win = glfw.create_window(820, 820, title, None, None)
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


def _serve(todo, keys, title=TITLE):
    """The map window's own process: takes messages, maps, draws, and sends its key presses back."""
    import glfw
    if not glfw.init():
        keys.put((CLOSED, 1))
        return
    win, live = MapWindow(title=title), LiveMap()
    glfw.set_key_callback(win.win, lambda w, key, sc, act, mods: act != glfw.REPEAT and keys.put((key, act)))
    glfw.set_window_focus_callback(win.win, lambda w, on: None if on else keys.put((CLOSED, 0)))      # let go of all keys
    while not glfw.window_should_close(win.win):
        glfw.poll_events()
        until = time.perf_counter() + EVERY_S                    # behind? then map first, but still show something
        try:
            msg = todo.get(timeout=0.02)
            while msg is not None and time.perf_counter() < until:
                if not (msg[0] == "turn" and live.searching() and todo.qsize() > 10):     # a search takes 1 s: skip old turns
                    live.put(msg)
                msg = todo.get_nowait()
            if msg is None:
                break
            live.put(msg)                                        # time was up with this one in hand
        except queue.Empty:
            pass
        win.draw(live)
    keys.put((CLOSED, 1))
    glfw.terminate()


class MapProcess:
    """A LiveMap with its window in a process of its own. put() never waits."""

    def __init__(self, title=TITLE):
        c = multiprocessing.get_context("spawn")
        self._todo, self._keys = c.Queue(), c.Queue()
        self.held = set()
        self.p = c.Process(target=_serve, args=(self._todo, self._keys, title), daemon=True)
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
