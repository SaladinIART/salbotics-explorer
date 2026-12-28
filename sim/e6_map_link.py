"""Explorer 6 map pack (CP-L9, D-049): the laptop's end of the real lidar module. NOT yet tried on real hardware.

    .venv/Scripts/python sim/e6_map_link.py [--name home]        join the robot's Wi-Fi first; S saves the map, L loads it

Two streams come in over the robot's own hotspot, and one map comes out:
- the lidar module's packets (UDP, firmware/lib/rover_core/src/map_module.h);
- the robot's dashboard data (WebSocket, 10 a second): position by its wheels, and tilt. This program only listens there. It cannot
  send the robot anything, so it cannot drive it, and the phone keeps control.

Each of the three has its own clock. A packet can only be late, never early, so the quickest one of the last half minute
tells how a clock lies against the laptop's. PLC view: three stations without a common clock, lined up by time stamps.
"""
from __future__ import annotations

import argparse
import base64
import collections
import hashlib
import json
import math
import os
import queue
import socket
import struct
import sys
import threading
import time
from pathlib import Path

import numpy as np

PORT, ASK, MAGIC = 5906, b"E6L?", b"E6L1"         # as map_module.h
HEAD, POINTS = struct.Struct("<4sIIIHBB"), 12
FRAME = np.dtype([("age", "<u2"), ("start", "<u2"), ("end", "<u2"), ("p", [("mm", "<u2"), ("strength", "u1")], POINTS)])
READ_MS = 0.2                       # Supplier-published: 5000 readings a second
SERIAL_MS = 2.0                     # Calculated: 47 bytes at 230400 baud, before the module sees a frame's end
RANGE_M = (0.03, 12.0)              # Supplier-published
ROBOT = "192.168.4.1"               # the robot's hotspot
FIRST, LAST = 2, 9                  # Design: the module is one of the first guests; each address is asked, as hotspots may not pass on broadcasts

CLOCK_MS = 30_000                   # Design: the quickest packet of so long sets the clocks
HOLD_MS = 120                       # Design: a missing packet is waited for so long
TURN_SHARE = 0.7                    # Design: a turn with fewer of its readings than this is not used. With 0.4 a map begun with half a turn got lost
SETTLE = 10                         # Design: so many packets and positions first, else the clocks may still be 0.1 s off
POSE_GAP_MS = 350                   # Design: over a longer hole in the robot's data a turn is not placed
GIVE_UP_MS = 1500                   # Design: a turn waits so long for the robot's position
SILENT_MS = 2500                    # Design: then the screen says that a stream has stopped
FAST_M_S, FAST_RAD_S = 1.0, 3.0     # Design: twice what the robot can do; a bigger step means its position was set to zero

# Where the robot's own arms and wheels can be at the beam's height, over their whole travel, from the middle of the robot (m):
# cad/rover/out/map_module_checks.json, arms_reach_mm (Calculated, CP-L9), and 15 mm for the lidar's error near by.
OWN_X, OWN_Y, OWN_MORE = (0.0349, 0.343), 0.3193, 0.015
LIDAR_X = 0.150


def own_parts(angle, r_m):
    """True where a reading may be the robot itself: a wall cannot be there unless it touches the robot."""
    x, y = LIDAR_X + r_m * np.cos(angle), r_m * np.sin(angle)
    return (x > OWN_X[0] - OWN_MORE) & (x < OWN_X[1] + OWN_MORE) & (np.abs(y) < OWN_Y + OWN_MORE)


class Clock:
    """Turns a device's milliseconds into the laptop's."""

    def __init__(self):
        self.count, self._low = 0, collections.deque()           # (when, laptop - device), the smallest first

    def heard(self, device_ms, here_ms):
        self.count += 1
        d = here_ms - device_ms
        while self._low and self._low[-1][1] >= d:
            self._low.pop()
        self._low.append((here_ms, d))
        while here_ms - self._low[0][0] > CLOCK_MS:
            self._low.popleft()

    def here(self, device_ms):
        return device_ms + self._low[0][1]


class Turns:
    """The module's packets in, whole turns of the lidar out: (t_ms, angle, r_m) by the laptop's clock, + = left, 0 m = nothing."""

    def __init__(self):
        self.lost = self.bad = self.turns = 0
        self.lidar_ok, self.heard_at = False, None
        self._boot = None
        self._old = collections.deque(maxlen=4)                  # late packets of an earlier start of the module
        self._start_again()

    def _start_again(self):
        self.clock, self._next, self._held = Clock(), None, {}
        self._parts, self._turn_ms = [], 100.0

    def add(self, data, here_ms):
        """One packet; the turns that it finished. Anything that is not a packet of ours is ignored."""
        if len(data) < HEAD.size:
            return []
        magic, boot, seq, sent, speed, n, bad = HEAD.unpack_from(data)
        if magic != MAGIC or len(data) != HEAD.size + n * FRAME.itemsize or boot in self._old:
            return []
        if boot != self._boot:                                   # the module started again: its clock and numbers too
            if self._boot is not None:
                self._old.append(self._boot)
            self._boot = boot
            self._start_again()
        if self._next is not None and seq < self._next or seq in self._held:
            return []                                            # twice, or after we stopped waiting for it
        self.clock.heard(sent, here_ms)
        self.heard_at, self.lidar_ok = here_ms, n > 0
        self.bad += bad
        self._held[seq] = (here_ms, sent, speed, np.frombuffer(data, FRAME, offset=HEAD.size))
        return self.tick(here_ms)

    def tick(self, here_ms):
        """Goes on when a missing packet has been waited for long enough."""
        out = []
        while self._held:
            seq = min(self._held)
            if self._next is not None and seq != self._next:
                if here_ms - self._held[seq][0] < HOLD_MS:
                    break
                self.lost += seq - self._next
            self._next = seq + 1
            out += self._read(*self._held.pop(seq)[1:])
        return out

    def _read(self, sent, speed, f):
        if not len(f):
            return []
        if speed:
            self._turn_ms = 360_000 / speed
        start, end = f["start"].astype(int), f["end"].astype(int)
        k = np.arange(POINTS)
        raw = (start[:, None] + ((end - start) % 36000)[:, None] * k / (POINTS - 1)).ravel() % 36000
        t = (sent - f["age"].astype(float) - SERIAL_MS)[:, None] - READ_MS * (POINTS - 1 - k)
        r = f["p"]["mm"].ravel() / 1000.0
        part = np.stack([t.ravel(), raw, np.where((r >= RANGE_M[0]) & (r <= RANGE_M[1]), r, 0.0)])
        out = []
        before = self._parts[-1][:, -1:] if self._parts else part[:, :1]
        back, gap = np.diff(part[1], prepend=before[1]), np.diff(part[0], prepend=before[0])
        # past the zero mark; a small step back is only the speed changing, unless something is missing in between
        ends = np.flatnonzero((back < -18000) | ((back < 0) & (gap > 5)) | (gap > 0.9 * self._turn_ms))
        for a, b in zip([0, *ends], [*ends, part.shape[1]]):
            if a in ends:
                out += self._finish()
            if b > a:
                self._parts.append(part[:, a:b])
        return out

    def _finish(self):
        p, self._parts = np.concatenate(self._parts, 1) if self._parts else np.zeros((3, 0)), []
        if p.shape[1] < TURN_SHARE * self._turn_ms / READ_MS:
            return []
        self.turns += 1
        angle = -np.radians(p[1] / 100)                          # the lidar counts clockwise
        return [(self.clock.here(p[0]), angle, np.where(own_parts(angle, p[2]), 0.0, p[2]))]


class Robot:
    """The robot's dashboard data in, its position by the wheels out: it starts at (0, 0, 0) and never jumps."""

    def __init__(self):
        self.clock, self.tilt_deg, self.heard_at = Clock(), None, None
        self._t = self._raw = None                               # the last one by the robot's own clock and count
        self._out, self._base = np.zeros(3), None
        self.times = collections.deque(maxlen=60)                # laptop ms of the last positions

    def add(self, text, here_ms):
        """One message; (t_ms, x_m, y_m, heading_rad) or None."""
        try:
            m = json.loads(text)
            t, raw = float(m["t"]), np.array([float(m["x"]), float(m["y"]), math.radians(float(m["th"]))])
            tilt = None if m.get("tilt") is None else float(m["tilt"])
        except (ValueError, KeyError, TypeError, AttributeError):
            return None
        if not (np.isfinite(raw).all() and math.isfinite(t)):
            return None
        again = self._t is not None and t < self._t              # the robot was switched off and on
        if again:
            self.clock = Clock()
        if self._t is None or again or self._jump(t, raw):
            self._base = _compose(self._out, _between(raw, np.zeros(3)))      # go on from the last position
        elif t == self._t:
            return None
        self.clock.heard(t, here_ms)
        self._t, self._raw, self.tilt_deg, self.heard_at = t, raw, tilt, here_ms
        self._out = _compose(self._base, raw)
        at = self.clock.here(t)
        if self.times:
            at = max(at, self.times[-1] + 1)                     # a better clock may set it back a little
        self.times.append(at)
        return (at, *map(float, self._out))

    def _jump(self, t, raw):
        """The console's `pose zero` and the phone's buttons put the count back to zero while the robot stands where it is."""
        s, d = (t - self._t) / 1000, _between(self._raw, raw)
        return math.hypot(d[0], d[1]) > FAST_M_S * s + 0.03 or abs(d[2]) > FAST_RAD_S * s + 0.05

    def covers(self, a, b):
        """Were positions heard all the time from a to b (laptop ms)?"""
        t = np.array(self.times)
        t = t[max(0, np.searchsorted(t, a, "right") - 1):np.searchsorted(t, b) + 1]
        return len(t) > 1 and t[0] <= a and t[-1] >= b and np.diff(t).max() < POSE_GAP_MS


def _compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]])


def _between(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, (b[2] - a[2] + math.pi) % (2 * math.pi) - math.pi])


class Link:
    """Both streams in, the messages of mapview.LiveMap out: to.put()."""

    def __init__(self, to, auto=None):
        self.to, self.lidar, self.robot = to, Turns(), Robot()
        self._wait, self._said, self._began = collections.deque(), None, None
        self.used = self.dropped = 0
        to.put(("new", None, auto))                              # None: nobody knows the true position

    def packet(self, data, here_ms):
        self._wait += self.lidar.add(data, here_ms)
        self._pass_on(here_ms)

    def message(self, text, here_ms):
        p = self.robot.add(text, here_ms)
        if p:
            self.to.put(("pose", *p, None))
            self._pass_on(here_ms)

    def tick(self, here_ms):
        self._wait += self.lidar.tick(here_ms)
        self._pass_on(here_ms)

    def _pass_on(self, here_ms):
        """A turn is placed once the wheels have reported from after its end, and only if they were heard all through it."""
        while self._wait:
            t, angle, r = self._wait[0]
            if not self.robot.times or self.robot.times[-1] < t[-1]:
                if here_ms - t[-1] < GIVE_UP_MS:
                    break
                self._wait.popleft()
                self.dropped += 1
                continue
            self._wait.popleft()
            if self.robot.covers(t[0], t[-1]) and min(self.lidar.clock.count, self.robot.clock.count) >= SETTLE:
                tilt = self.robot.tilt_deg                       # unknown: the map must not draw, the beam may see the floor
                self.to.put(("turn", t, angle, r, math.nan if tilt is None else math.radians(tilt)))
                self.used += 1
            else:
                self.dropped += 1
        self._began = here_ms if self._began is None else self._began
        says = self.says(here_ms)
        if says != self._said:
            self._said = says
            self.to.put(("link", *says))

    def says(self, here_ms):
        """What the screen says about the two streams."""
        def quiet(at):
            return at is None or here_ms - at > SILENT_MS
        a, b = self.lidar, self.robot
        lidar = ("NOT FOUND: is the module on?" if a.heard_at is None else "SILENT: no Wi-Fi data" if quiet(a.heard_at) else
                 "module answers, but the lidar sends nothing" if not a.lidar_ok else "ok")
        robot = ("NOT FOUND: joined its Wi-Fi?" if b.heard_at is None else "SILENT: no Wi-Fi data" if quiet(b.heard_at) else
                 "ok, but its tilt is unknown: no drawing" if b.tilt_deg is None else "ok")
        return lidar, robot


# ---------------------------------------------------------------- the network
class Listen(threading.Thread):
    """The robot's dashboard data. A WebSocket client that can only listen; it joins again by itself."""

    def __init__(self, host, port, out):
        super().__init__(daemon=True)
        self.at, self.out, self.stop = (host, port), out, threading.Event()

    def run(self):
        while not self.stop.is_set():
            try:
                with socket.create_connection(self.at, 3) as s:
                    s.settimeout(3)
                    for text in messages(s, self.at[0]):
                        self.out.put((text, now_ms()))
                        if self.stop.is_set():
                            return
            except (OSError, ValueError):
                pass
            self.stop.wait(1)


def messages(s, host):
    """Opens a WebSocket on a connected socket and gives its text messages. All we ever send: the request, and answers to pings."""
    key = base64.b64encode(os.urandom(16)).decode()
    s.sendall(f"GET /ws HTTP/1.1\r\nHost: {host}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
              f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n".encode())
    buf = b""

    def more():
        nonlocal buf
        d = s.recv(4096)
        if not d:
            raise ValueError("closed")
        buf += d

    def take(n):
        nonlocal buf
        while len(buf) < n:
            more()
        out, buf = buf[:n], buf[n:]
        return out
    while b"\r\n\r\n" not in buf:
        if len(buf) > 4096:
            raise ValueError("not a WebSocket")
        more()
    head, buf = buf.split(b"\r\n\r\n", 1)
    want = base64.b64encode(hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest())
    if b" 101 " not in head.split(b"\r\n")[0] or want not in head:
        raise ValueError("not a WebSocket")
    while True:
        a, b = take(2)
        n = b & 127
        if n == 126:
            n = int.from_bytes(take(2), "big")
        if n > 4096 or b & 128:
            raise ValueError("not from the robot")
        data = take(n)
        if a == 0x81:
            yield data.decode("utf-8", "replace")
        elif a & 15 == 9 and n < 126:                            # a ping: an answer carries a mask, here of zeros
            s.sendall(bytes([0x8A, 128 | n]) + bytes(4) + data)
        elif a & 15 != 10:
            raise ValueError("closed")


def now_ms():
    return time.perf_counter() * 1000


class Module:
    """Finds the lidar module and receives its packets."""

    def __init__(self, places):
        self.places, self.found, self._asked, self._heard = places, None, -1e9, 0.0
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 18)
        self.s.bind(("", 0))
        self.s.settimeout(0.02)

    def ask(self, now):
        """Once a second; the module sends to nobody that does not ask."""
        if now - self._asked < 1000:
            return
        self._asked = now
        if self.found and now - self._heard > 5000:
            self.found = None                                    # it may have a new address
        for p in [self.found] if self.found else self.places:
            try:
                self.s.sendto(ASK, p)
            except OSError:
                pass                                             # no such network yet

    def get(self):
        """The next packet or None. Windows reports an address where nobody listens as an error here."""
        try:
            data, who = self.s.recvfrom(2048)
        except OSError:
            return None
        if data[:4] != MAGIC or who not in self.places:
            return None
        self.found, self._heard = who, now_ms()
        return data

    def close(self):
        self.s.close()


def run(link, module, robot, going):
    """Moves everything along until going() is False."""
    said = queue.Queue()
    listen = Listen(*robot, said)
    listen.start()
    try:
        while going():
            now = now_ms()
            module.ask(now)
            data = module.get()
            if data:
                link.packet(data, now_ms())
            while True:
                try:
                    link.message(*said.get_nowait())
                except queue.Empty:
                    break
            link.tick(now_ms())
    finally:
        listen.stop.set()
        module.close()


def main():
    a = argparse.ArgumentParser(description="Explorer 6 map pack: the live map of the real robot (not yet tried on real hardware)")
    a.add_argument("--name", default="real", help="name of the map file")
    a.add_argument("--robot", default=ROBOT, help="address of the robot")
    a.add_argument("--module", help="address of the lidar module, if it is not found by itself")
    a = a.parse_args()
    sys.path.insert(0, str(Path(__file__).resolve().parent / "sil"))
    import glfw
    import mapview
    maps = Path(__file__).resolve().parent / "sil" / "maps"      # not in git: a map of a home is private
    maps.mkdir(exist_ok=True)
    name = "".join(c for c in a.name if c.isalnum() or c in "-_") or "real"
    net = a.robot.rsplit(".", 1)[0]
    places = [(a.module, PORT)] if a.module else [(f"{net}.{k}", PORT) for k in range(FIRST, LAST + 1)]
    window = mapview.MapProcess(title="Explorer 6 live map")

    def going():
        for key in window.pressed():
            if key == mapview.CLOSED:
                return False
            if key == glfw.KEY_S:
                window.put(("save", str(maps / f"{name}.npz")))
            elif key == glfw.KEY_L:
                window.put(("load", str(maps / f"{name}.npz")))
        return True
    print("Map window open. S saves the map, L loads it, closing the window ends. This program only listens to the robot.")
    try:
        run(Link(window, auto=str(maps / f"{name}.auto.npz")), Module(places), (a.robot, 80), going)
    except KeyboardInterrupt:
        pass
    finally:
        window.close()


if __name__ == "__main__":
    main()
