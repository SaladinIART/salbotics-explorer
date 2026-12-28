"""Drive Explorer 6 by keyboard in a MuJoCo window, on this PC alone (no ROS 2, no WSL).

    .venv/Scripts/python sim/sil/demo.py            opens on the flat floor
    .venv/Scripts/python sim/sil/demo.py kerb       opens on another scene: flat rough slope kerb steep
    .venv/Scripts/python sim/sil/demo.py rooms      rooms to map (key M: the map pack, an option): rooms twins corridor

The real firmware (sim/sil/sil.py) decides everything; this file is only the operator's panel: it turns keys into the
brain's console lines and draws the robot. Everything on screen is Simulated.
PLC view: this window is the HMI, MuJoCo is the machine, the firmware is the PLC program.
"""
from __future__ import annotations

import math
import random
import re
import sys
import textwrap
import time
from pathlib import Path

import mujoco

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mapview  # noqa: E402
from sil import SilRobot  # noqa: E402

VEL_MPS = 0.5                       # Design: what the keys ask for; the firmware's setup caps it
TURN_RADPS = 0.5                    # Design: the rate checked in E6_SIM_SUMMARY.md. Faster spins
                                    # are smooth too since the fix of 2026-12-25 (E6_GAPS.md A1)
KNEE = {"up": 1000, "drive": 500, "down": 20}   # Design: 20, not 0: at 0 the simulated knee ends in a knee fault
MAX_FRAME_S = 0.15                  # Design: with 0.05 a busy laptop (50-90 ms a frame, 2026-12-28) ran at 0.5 to 0.8 of real time
REFRESH_MS = 100                    # Design: a held key repeats its command this often (dead-man)
KERB_M, KERB_X = 0.15, 1.5          # Owner (D-046): 150 mm kerb; 1.5 m ahead as sim/e6_worlds.py
RAMP_X = 0.8                        # Design: foot of the ramps, as sim/e6_worlds.py
SCENES = ("flat", "rough", "slope", "kerb", "steep")
ROOMS = tuple(mapview.LD.ROOMS)      # places for the optional map pack (D-049, sim/e6_lidar.py)
MAPS = Path(__file__).resolve().parent / "maps"      # saved maps, one a scene; not in git
SETUPS = ("flat", "rough", "slope", "kerb")
# Fault cards for lesson 4: wheels whose motor wire is broken, in link order (0 rear-left, 1 middle-left, 2 front-left,
# 3 rear-right, 4 middle-right, 5 front-right). The answers are in manual_e6/lesson_4_teacher.md; the window does not tell.
CARDS = {"A": (0, 1), "B": (), "C": (0, 2, 4), "D": (0, 1, 2, 4)}
HELP = {"flat": "a box ahead: drive at it and watch the obstacle stop",
        "rough": "30-40 mm stones: pick setup 2 (Rough) first",
        "slope": "a 20 deg ramp: pick setup 3 (Slope) first",
        "kerb": "a 150 mm kerb: pick setup 4 (Kerb) first",
        "steep": "a 32 deg ramp, too steep on purpose: it stops at the foot; press again and again to meet the 30 deg tilt hold",
        "rooms": "three furnished rooms on a hall: M opens the map, then drive into each room",
        "twins": "two rooms that look the same: M opens the map",
        "corridor": "20 m long and plain: M opens the map, watch what it says about its position"}


def ramp(deg, length, half_w=1.0, thick=0.3):
    """A slab whose top face rises from the floor at RAMP_X."""
    t = math.radians(deg)
    cx = RAMP_X + math.cos(t) * length / 2 + math.sin(t) * thick / 2
    cz = math.sin(t) * length / 2 - math.cos(t) * thick / 2
    return ("ramp", (cx, 0.0, cz), (length / 2, half_w, thick / 2), deg)


def world(scene):
    if scene in ROOMS:
        return mapview.LD.room(scene)
    if scene == "flat":
        return [("box", (1.8, 0.0, 0.2), (0.2, 0.4, 0.2))]
    if scene == "rough":
        rnd, out = random.Random(14), []                    # the same stones as sim/e6_worlds.py
        for i in range(225):
            d = rnd.uniform(0.030, 0.040)
            x, y = rnd.uniform(0.5, 3.5), rnd.uniform(-1.5, 1.5)
            rnd.uniform(0, 3.14)
            out.append((f"s{i}", (x, y, 0.0), (d / 2, d / 2, d * 0.9)))
        return out
    if scene == "kerb":
        return [("kerb", (KERB_X + 1.5, 0.0, KERB_M / 2), (1.5, 1.5, KERB_M / 2))]
    deg, length = (20.0, 3.0) if scene == "slope" else (32.0, 3.0)
    t = math.radians(deg)
    x, z = RAMP_X + length * math.cos(t), length * math.sin(t)
    return [ramp(deg, length), ("top", (x + 1.5, 0.0, z / 2), (1.5, 1.0, z / 2))]


class Demo:
    """The panel without the window, so tests can press its keys."""

    def __init__(self, scene="flat", card="", autosave=False):
        self.autosave = autosave                            # only the real window: tests must not write among the owner's maps
        self.mapping, self.map, self.feed = False, None, None     # map: a mapview.LiveMap or MapProcess
        self.load(scene, card)

    def load(self, scene, card=""):
        self.scene, self.card, self.r = scene, card, SilRobot(world(scene))
        self.r.dead_motors = set(CARDS[card]) if card else set()
        self.r.console("reset", 0.3)                        # the RESET push after power-up
        self.notes, self.status, self.estop = [], "", False
        self.latched = self.moving = False
        self.feed = self._feed() if self.mapping else None
        self.say(f"Ready. Fault card {card}: is something wrong with this robot?" if card else "Ready. " + HELP[scene])

    def say(self, text):
        self.notes = ([n for n in self.notes if n != text] + [text])[-7:]    # a repeated message shows once, newest last

    def send(self, line):
        self.r.L.sil_console(line.encode())

    def setup(self, n):
        self.send("setup " + SETUPS[n])

    def knees(self, where):
        self.send(f"knee {KNEE[where]}")

    def reset(self):
        self.send("reset")

    def toggle_estop(self):
        self.estop = not self.estop
        self.r.estop(self.estop)
        self.say("PANEL: E-STOP pressed, motor power is off" if self.estop
                 else "PANEL: E-stop released, power is back. Press R (reset) to allow motion")

    def show_map(self, on, to=None):
        """The map pack on or off. It starts a new map where the robot stands; the robot itself notices nothing.
        to: who draws it; the window uses a process of its own."""
        self.mapping = on
        self.map = (to or mapview.LiveMap()) if on else None
        self.feed = self._feed() if on else None
        if not on:
            self.r.lidar = None

    def _feed(self):
        return mapview.Feed(self.r, self.map, auto=str(MAPS / f"{self.scene}.auto.npz") if self.autosave else None)

    def save_map(self):
        if self.mapping:
            self.map.put(("save", str(MAPS / f"{self.scene}.npz")))
        else:
            self.say("PANEL: no map is open. M opens one")

    def load_map(self):
        """The newest saved map of this scene, by hand or by itself; the robot then looks for its place on it."""
        self.map.put(("load", str(MAPS / f"{self.scene}.npz")))

    def carry(self, to=None):
        """Someone lifts the robot and puts it down elsewhere: at `to` (x, y, deg) or anywhere free. The wheels notice nothing."""
        if self.scene not in ROOMS:
            return self.say("PANEL: carrying works in the places to map (key N)")
        if self.moving or abs(self.speed()) > 0.02:
            return self.say("PANEL: stop before you lift the robot")
        boxes = world(self.scene)
        gap = lambda x, y: min(math.hypot(max(abs(x - c[0]) - h[0], 0), max(abs(y - c[1]) - h[1], 0)) for _, c, h in boxes)
        while to is None:
            x = random.uniform(min(c[0] for _, c, _ in boxes), max(c[0] for _, c, _ in boxes))
            y = random.uniform(min(c[1] for _, c, _ in boxes), max(c[1] for _, c, _ in boxes))
            if gap(x, y) > 0.45:                                 # Design: the robot's half diagonal is about 0.4 m
                to = (x, y, random.uniform(-180, 180))
        d, a = self.r.d, math.radians(to[2]) / 2
        d.qpos[0:2], d.qpos[3:7], d.qvel[:] = to[:2], (math.cos(a), 0, 0, math.sin(a)), 0
        mujoco.mj_forward(self.r.m, d)
        self.say("PANEL: the robot was carried to another place")

    def step(self, seconds, fwd=0, turn=0):
        """Run for `seconds` with the drive keys held as given (-1, 0 or 1 each)."""
        for _ in range(max(1, int(round(seconds * 1000)))):
            if not (fwd or turn):
                if self.moving:
                    self.send("vel 0 0")
                self.moving = self.latched = False
            elif self.r.t_ms % REFRESH_MS == 0 and not self.latched:
                self.send(f"vel {fwd * VEL_MPS:g} {turn * TURN_RADPS:g}")
                self.moving = True
            if self.r.t_ms % 250 == 0:
                self.send("status")
            asked = self.feed is not None and self.feed.tick()
            self.r.step_ms()
            if asked or self.r.t_ms % 20 == 0:
                self._read()

    def _read(self):
        for ln in self.r.read().splitlines():
            ln = ln.strip()
            if self.feed is not None and self.feed.line(ln):
                continue
            if ln.startswith("six-wheel |"):
                self.status = ln
            elif ln and not ln.startswith(("six-wheel counts", "six-wheel motors", "control ")):
                self.say(ln)
                if ln.startswith(("STOP", "Stopped")) and self.moving:
                    self.latched = True                     # a stop needs a fresh key press, like a start push button

    def tilt_deg(self):
        x = self.r.d.xmat[self.r.r.body]
        return math.degrees(math.acos(max(-1.0, min(1.0, x[8]))))

    def speed(self):
        """Along the robot, + = forward."""
        v, x = self.r.d.qvel, self.r.d.xmat[self.r.r.body]
        return float(v[0] * x[0] + v[1] * x[3] + v[2] * x[6])

    def panel(self):
        g = lambda pat: (re.search(pat, self.status) or [None, "?"])[1]
        las = " / ".join("clear" if v > 1200 else f"{v} mm" for v in self.r.tof_mm)
        rows = [("Scene", f"{self.scene}{', fault card ' + self.card if self.card else ''} (Simulated)"), ("Setup", g(r"setup (\w+)")),
                ("Speed", f"{self.speed():+.2f} m/s"), ("Tilt", f"{self.tilt_deg():.0f} deg"),
                ("Lasers L / R / front", las), ("Knees", g(r"knees (\d+ / \d+)") + " of 1000"),
                ("Motor power", "OFF (e-stop)" if self.estop else "on"),
                ("Drive keys", "release, then press again" if self.latched else "ready")]
        return "\n".join(a for a, _ in rows), "\n".join(b for _, b in rows)


KEYS = (("Arrows (hold)", "drive and turn"), ("Space", "stop"), ("1 2 3 4", "setup: Flat Rough Slope Kerb"),
        ("PgUp / PgDn", "body up / down"), ("Home", "body to drive height"), ("E", "e-stop press / release"),
        ("R", "reset"), ("F1 .. F5", "scene: flat rough slope kerb steep"), ("F6 .. F9", "fault card A B C D in this scene"),
        ("Backspace", "start scene again"), ("M", "live map on / off (option)"), ("N", "next place to map"),
        ("S / L", "save / load the map (it also saves itself)"), ("P", "carry the robot somewhere else"),
        ("Mouse", "drag: look round, wheel: zoom"), ("Esc", "quit"))


def grid(scn):
    """Floor lines every 0.5 m, so movement shows."""
    import numpy as np
    for k in range(-16, 17):
        for a, b in (((-8, k / 2), (8, k / 2)), ((k / 2, -8), (k / 2, 8))):
            if scn.ngeom >= scn.maxgeom:
                return
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_LINE, np.zeros(3), np.zeros(3), np.zeros(9),
                                np.array([0.35, 0.4, 0.45, 1], dtype=np.float32))
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_LINE, 1.5, np.array([*a, 0.002], dtype=float),
                                 np.array([*b, 0.002], dtype=float))
            scn.ngeom += 1


def window(scene="flat", shot=None, script=None):
    """The window. shot: draw hidden after `script(demo)`, save one PNG there and quit (a check without a person);
    with the map on, a second one beside it, named *_map.png."""
    import glfw
    import numpy as np
    if not glfw.init():
        raise SystemExit("No window: GLFW did not start (graphics driver?)")
    if shot:
        glfw.window_hint(glfw.VISIBLE, False)
    win = glfw.create_window(1280, 800, "Explorer 6 simulator (MuJoCo, real firmware)", None, None)
    if not win:
        glfw.terminate()
        raise SystemExit("No window: OpenGL is not available")
    glfw.make_context_current(win)
    glfw.swap_interval(1)
    demo = Demo(scene, autosave=not shot)
    if script:
        script(demo)
    cam, opt = mujoco.MjvCamera(), mujoco.MjvOption()
    mujoco.mjv_defaultCamera(cam)
    camera = lambda name: (3.2, -58.0) if name in ROOMS else (2.6, -22.0)      # in rooms from above, over the walls
    cam.distance, cam.elevation = camera(demo.scene)
    look = [35.0]                                           # camera angle from straight behind the robot, deg
    gl = {}

    def graphics():
        m = demo.r.m                                        # colours and light only: nothing the physics reads
        m.vis.headlight.ambient[:], m.vis.headlight.diffuse[:] = 0.45, 0.6
        for i in range(m.ngeom):
            n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) or ""
            if n == "floor":
                m.geom_rgba[i] = (0.62, 0.66, 0.70, 1)
            elif n in ("box", "kerb", "ramp", "top") or re.fullmatch(r"s\d+", n) or n.startswith("thing_"):
                m.geom_rgba[i] = (0.85, 0.55, 0.25, 1)
            elif n.startswith("wall_"):
                m.geom_rgba[i] = (0.88, 0.89, 0.86, 1)
        gl["scn"] = mujoco.MjvScene(demo.r.m, maxgeom=2000)
        gl["ctx"] = mujoco.MjrContext(demo.r.m, mujoco.mjtFontScale.mjFONTSCALE_100)

    def go(name, card=""):
        if (name in ROOMS) != (demo.scene in ROOMS):
            cam.distance, cam.elevation = camera(name)
        gl["ctx"].free()
        demo.load(name, card)
        graphics()

    def open_map(on):
        """The map window is a program of its own, so a slow picture never slows the robot down."""
        if demo.mapping and not on:
            demo.map.close()
        demo.show_map(on, mapview.MapProcess() if on else None)

    def on_key(w, key, sc, act, mods):
        if act != glfw.PRESS:
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(win, True)
        elif glfw.KEY_1 <= key <= glfw.KEY_4:
            demo.setup(key - glfw.KEY_1)
        elif glfw.KEY_F1 <= key <= glfw.KEY_F5:
            go(SCENES[key - glfw.KEY_F1])
        elif glfw.KEY_F6 <= key <= glfw.KEY_F9:
            go(demo.scene, "ABCD"[key - glfw.KEY_F6])
        elif key == glfw.KEY_M:
            if not demo.mapping and demo.scene not in ROOMS:
                go(ROOMS[0])                                # the other scenes have nothing as high as the lidar
            open_map(not demo.mapping)
        elif key == glfw.KEY_L:
            if demo.scene not in ROOMS:
                go(ROOMS[0])
            if not demo.mapping:
                open_map(True)
            demo.load_map()
        elif key == glfw.KEY_N:
            go(ROOMS[(ROOMS.index(demo.scene) + 1) % len(ROOMS)] if demo.scene in ROOMS else ROOMS[0])
        elif key in actions:
            actions[key]()

    actions = {glfw.KEY_SPACE: lambda: demo.send("vel 0 0"), glfw.KEY_E: demo.toggle_estop, glfw.KEY_R: demo.reset,
               glfw.KEY_S: demo.save_map, glfw.KEY_P: demo.carry,
               glfw.KEY_PAGE_UP: lambda: demo.knees("up"), glfw.KEY_PAGE_DOWN: lambda: demo.knees("down"),
               glfw.KEY_HOME: lambda: demo.knees("drive"), glfw.KEY_BACKSPACE: lambda: go(demo.scene, demo.card)}
    last = [0.0, 0.0]

    def on_move(w, x, y):
        dx, dy = x - last[0], y - last[1]
        last[:] = x, y
        if glfw.get_mouse_button(w, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS:
            look[0] -= 0.3 * dx
            cam.elevation = max(-89.0, min(-2.0, cam.elevation - 0.3 * dy))

    def on_scroll(w, dx, dy):
        cam.distance = max(0.8, min(12.0, cam.distance * 0.9 ** dy))

    glfw.set_key_callback(win, on_key)
    glfw.set_cursor_pos_callback(win, on_move)
    glfw.set_scroll_callback(win, on_scroll)
    graphics()
    held = lambda k: glfw.get_key(win, k) == glfw.PRESS or (demo.mapping and not shot and k in demo.map.held)
    t0 = time.perf_counter()
    try:
        while not glfw.window_should_close(win):
            glfw.poll_events()
            if demo.mapping and not shot:                   # keys pressed in the map window count here too
                for key in demo.map.pressed():
                    if key == mapview.CLOSED:
                        open_map(False)
                        break
                    on_key(win, key, 0, glfw.PRESS, 0)
            now = time.perf_counter()
            dt, t0 = min(now - t0, MAX_FRAME_S), now        # a slow frame is made up for, a pause is not
            if not shot:
                stop = held(glfw.KEY_SPACE)
                demo.step(dt, 0 if stop else held(glfw.KEY_UP) - held(glfw.KEY_DOWN),
                          0 if stop else held(glfw.KEY_LEFT) - held(glfw.KEY_RIGHT))
            w, h = glfw.get_framebuffer_size(win)
            if w and h:
                cam.lookat[:] = demo.r.d.xpos[demo.r.r.body]
                x = demo.r.d.xmat[demo.r.r.body]
                cam.azimuth = math.degrees(math.atan2(x[3], x[0])) + look[0]
                view, scn, ctx = mujoco.MjrRect(0, 0, w, h), gl["scn"], gl["ctx"]
                mujoco.mjv_updateScene(demo.r.m, demo.r.d, opt, None, cam, mujoco.mjtCatBit.mjCAT_ALL, scn)
                grid(scn)
                mujoco.mjr_render(view, scn, ctx)
                font, pos = mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos
                text = lambda where, a, b: mujoco.mjr_overlay(font, where, view, a.encode("ascii", "replace").decode(),
                                                              b.encode("ascii", "replace").decode(), ctx)
                text(pos.mjGRID_TOPLEFT, *demo.panel())
                text(pos.mjGRID_TOPRIGHT, "\n".join(k for k, _ in KEYS), "\n".join(v for _, v in KEYS))
                text(pos.mjGRID_BOTTOMLEFT, "The robot says:\n" + "\n".join(textwrap.fill(n, 100, subsequent_indent="   ") for n in demo.notes), "")
                if shot:
                    rgb = np.zeros((h, w, 3), dtype=np.uint8)
                    mujoco.mjr_readPixels(rgb, None, view, ctx)
                    from PIL import Image
                    Image.fromarray(rgb[::-1]).save(shot)
                    if demo.mapping:
                        mapview.MapWindow(hidden=True).draw(demo.map, str(Path(shot).with_suffix("")) + "_map.png")
                    return
            glfw.swap_buffers(win)
    finally:
        if demo.mapping and not shot:
            demo.map.close()
        gl["ctx"].free()
        glfw.terminate()


if __name__ == "__main__":
    name = sys.argv[1] if len(sys.argv) > 1 else "flat"
    if name not in SCENES + ROOMS:
        raise SystemExit("Scenes: " + " ".join(SCENES + ROOMS))
    window(name)
