"""CP-L9 (D-049): the laptop's end of the lidar module: packets, clocks, lost and late data, the robot's own arms, and real sockets.
No real lidar, module or robot has been tried."""
import base64
import hashlib
import json
import math
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "sim" / "sil"), str(ROOT / "sim")]
import e6_map_link as K  # noqa: E402


def packet(seq, first=0, frames=21, boot=5, sent=None, mm=2000, speed=3600, bad=0):
    """Frames first, first + 1 ... of a lidar that turns 10 times a second: frame k ends k x 2.4 ms after the start."""
    sent = first * 2.4 + frames * 2.4 if sent is None else sent
    out = K.HEAD.pack(K.MAGIC, boot, seq, round(sent), speed, frames, bad)
    for k in range(first, first + frames):
        out += struct.pack("<HHH", max(0, round(sent - k * 2.4)), k * 864 % 36000, (k * 864 + 792) % 36000) + struct.pack("<HB", mm, 200) * 12
    return out


def feed(t, order, late=5.0):
    out = []
    for seq in order:
        p = packet(seq, seq * 21)
        out += t.add(p, K.HEAD.unpack_from(p)[3] + 1000 + late)
    return out


def test_packets_become_whole_turns_on_the_laptops_clock():
    turns = feed(K.Turns(), range(20))
    assert len(turns) == 10 or len(turns) == 9
    for t, a, r in turns[1:]:
        assert 480 <= len(t) <= 520 and (np.diff(t) > -1.1).all()          # whole milliseconds in the packet
        assert 95 < t[-1] - t[0] < 105 and (r == 2.0).all()
        assert a[0] == pytest.approx(0, abs=0.02) and (np.diff(a) < 0).all()            # clockwise from ahead
    gap = [b[0][0] - a[0][-1] for a, b in zip(turns, turns[1:])]
    assert max(map(abs, gap)) < 2


def test_swapped_and_doubled_packets_change_nothing():
    a, b = feed(K.Turns(), range(12)), feed(K.Turns(), [0, 1, 1, 3, 2, 4, 6, 5, 5, 7, 3, 9, 8, 10, 11, 11])
    assert len(a) == len(b)
    for x, y in zip(a, b):
        assert np.array_equal(x[1], y[1]) and np.array_equal(x[2], y[2]) and np.allclose(x[0], y[0], atol=30)


def test_a_lost_packet_costs_its_turn_and_no_other():
    t = K.Turns()
    good = len(feed(K.Turns(), range(30)))
    got = feed(t, [k for k in range(30) if k != 10])
    assert t.lost == 1 and good - 2 <= len(got) < good
    assert all(len(x[0]) > 0.7 * 500 for x in got)


def test_the_module_starting_again_is_a_new_start():
    t = K.Turns()
    feed(t, range(10))
    out = []
    for seq in range(10):
        p = packet(seq, seq * 21, boot=6)
        out += t.add(p, K.HEAD.unpack_from(p)[3] + 9000)
    assert len(out) >= 4 and out[0][0][0] > 8990                   # its clock too
    assert t.add(packet(11, 231, boot=5), 9600) == [] and t._boot == 6             # a late one of the old start


@pytest.mark.parametrize("data", [b"", b"E6L1", b"x" * 902, packet(0)[:-1], packet(0) + b"0", b"E6L2" + packet(0)[4:]])
def test_anything_else_is_ignored(data):
    t = K.Turns()
    assert t.add(data, 0) == [] and t.heard_at is None


def test_the_clock_follows_the_quickest_packet_and_forgets_it():
    c, rng = K.Clock(), np.random.default_rng(1)
    for t in range(0, 60_000, 50):
        c.heard(t, 1.0001 * t + 700 + 3 + rng.exponential(30))     # 100 ppm between the two clocks
    assert abs(c.here(60_000) - (1.0001 * 60_000 + 703)) < 6


def said(t, x=0.0, y=0.0, th=0.0, tilt=0.0):
    return json.dumps({"t": t, "x": x, "y": y, "th": th, "tilt": tilt})


def test_the_robots_position_never_jumps():
    r = K.Robot()
    assert r.add(said(1000, 5.0, 2.0, 90), 0)[1:] == pytest.approx((0, 0, 0))            # the map starts where it stands
    assert r.add(said(1100, 5.0, 2.04, 90), 100)[1:] == pytest.approx((0.04, 0, 0))
    assert r.add(said(1200, 0.0, 0.0, 0), 200)[1:] == pytest.approx((0.04, 0, 0))        # `pose zero`
    assert r.add(said(1300, 0.03, 0.0, 0), 300)[1:] == pytest.approx((0.07, 0, 0))
    assert r.add(said(50, 0.0, 0.0, 0), 9000)[1:] == pytest.approx((0.07, 0, 0))         # switched off and on
    t, *p = r.add(said(150, 0.05, 0.0, 0), 9100)
    assert p == pytest.approx((0.12, 0, 0)) and t == pytest.approx(9100)
    assert r.add(said(5150, 1.05, 0.0, 0), 14100)[1:] == pytest.approx((1.12, 0, 0))     # 5 s without Wi-Fi: it did drive on


@pytest.mark.parametrize("text", ["", "hello", "[]", "3", '{"t":1}', '{"t":1,"x":null,"y":0,"th":0}', '{"t":1,"x":NaN,"y":0,"th":0}', '{"t":"a"}'])
def test_broken_messages_are_ignored(text):
    assert K.Robot().add(text, 0) is None


class Got:
    def __init__(self):
        self.all = []

    def put(self, m):
        self.all.append(m)

    def of(self, what):
        return [m for m in self.all if m[0] == what]


def both(link, a, b, tilt=0.0, robot=True, lidar=True):
    """Two seconds or so of both streams, in the order of their times."""
    ev = [(k * 50.4 + 5, "l", k) for k in range(a, b)] * lidar + [(t + 3, "r", t) for t in range(int(a * 50.4) // 100 * 100, int(b * 50.4), 100)] * robot
    for t, kind, v in sorted(ev):
        if kind == "l":
            link.packet(packet(v, v * 21), t + 50.4)
        else:
            link.message(said(v, tilt=tilt), t)
    return b * 50.4


def test_a_turn_waits_for_the_wheels_and_is_dropped_without_them():
    g = Got()
    link = K.Link(g)
    now = both(link, 0, 60)
    last = max(m[1] for m in g.of("pose"))
    assert link.used > 15 and all(m[1][-1] <= last for m in g.of("turn"))
    used = link.used
    now = both(link, 60, 80, robot=False)
    link.tick(now + 5000)
    assert link.used <= used + 1 and link.dropped > 5 and not link._wait
    assert "SILENT" in g.of("link")[-1][2]
    both(link, 200, 230)                                          # both back
    assert link.used > used + 5 and g.of("link")[-1][1:] == ("ok", "ok")


def test_nothing_is_drawn_without_the_tilt():
    g = Got()
    both(K.Link(g), 0, 60, tilt=None)
    assert g.of("turn") and all(math.isnan(m[4]) for m in g.of("turn")) and "tilt is unknown" in g.of("link")[-1][2]
    V = pytest.importorskip("mapview")
    live = V.LiveMap()
    for m in g.all:
        live.put(m)
    assert live.fix is not None and not live.mapper.free.any()


def test_the_screen_says_what_is_missing():
    g = Got()
    link = K.Link(g)
    link.tick(0)
    assert "NOT FOUND" in g.all[-1][1] and "NOT FOUND" in g.all[-1][2]
    link.packet(packet(0, frames=0, sent=10, speed=0), 10)        # the module's sign of life
    assert "sends nothing" in g.all[-1][1]


# ---------------------------------------------------------------- the robot's own arms
def test_the_robots_own_arms_are_left_out_and_the_mask_is_the_cads():
    cad = json.loads((ROOT / "cad/rover/out/map_module_checks.json").read_text(encoding="utf-8"))["view"]["arms_reach_mm"]
    assert [1000 * v for v in K.OWN_X] == pytest.approx(cad["x"], abs=0.11) and 1000 * K.OWN_Y == pytest.approx(cad["y"], abs=0.11)
    a = np.radians(np.arange(-180, 180, 1.0))
    for r, own in ((0.16, 60), (0.27, 30), (0.45, 0)):            # CP-L7: arms 16 to 27 cm away
        n = K.own_parts(a, np.full(360, r)).sum()
        assert n >= own and (own or n == 0), (r, n)
    assert not K.own_parts(np.array([0.0]), np.array([0.25]))[0]  # straight ahead: only as far as the arms reach
    assert not K.own_parts(np.array([math.pi]), np.array([0.21]))[0]               # and nothing behind the lidar


# ---------------------------------------------------------------- the real program logic, and the whole way
@pytest.fixture(scope="module")
def chain():
    pytest.importorskip("mujoco")
    pytest.importorskip("ziglang")
    if sys.platform != "win32":
        pytest.skip("the module's logic is built for Windows here")
    import demo
    import e6_map_link_checks as C
    d = demo.Demo("rooms")
    rec = C.Record()
    demo.mapview.Feed(d.r, rec)
    d.mapping = True
    d.map = rec
    d.feed = demo.mapview.Feed(d.r, rec)
    rec.pose, rec.true, rec.turn = [], [], []
    for s, v, w in ((1.5, 0, 0), (2.0, 1, 0), (1.2, 0, 1), (1.5, 1, 0), (0.6, 0, 0)):
        d.step(s, v, w)
    return C, rec


def test_the_whole_way_is_as_good_as_the_direct_one(chain):
    C, rec = chain
    s = C.summary(*C.replay(rec, net="good"))
    assert s["end_m"] < C.END_M and s["max_m"] < C.WAY_M and s["turns_used"] > 40 and set(s["states"]) <= {"first", "ok"}, s


@pytest.mark.parametrize("how", [dict(net="busy"), dict(net="good", broken=0.05), dict(net="good", restart_ms=3000), dict(net="good", robot_restart_ms=3000)],
                         ids=["busy Wi-Fi", "broken bytes", "module restart", "robot restart"])
def test_trouble_does_not_spoil_the_map(chain, how):
    C, rec = chain
    s = C.summary(*C.replay(rec, **how))
    assert s["max_while_sure_m"] < C.WAY_M and s["end_m"] < C.END_M and s["turns_used"] > 20, s


def test_arms_in_view_do_not_become_walls(chain, monkeypatch):
    C, rec = chain
    clean = C.replay(rec)[0].live.mapper
    always = lambda t, a, r: C.arms(np.zeros_like(t), a, r)
    masked = C.replay(rec, change=always)[0].live.mapper
    monkeypatch.setattr(K, "own_parts", lambda a, r: np.zeros(len(a), bool))
    drawn = C.replay(rec, change=always)[0].live.mapper
    far = clean.dist > 0.15                                       # squares away from every true wall
    assert (masked.walls() & far).sum() <= 3 < 20 < (drawn.walls() & far).sum()


def test_the_saved_check_passes():
    r = json.loads((ROOT / "sim/out/e6_map_link.json").read_text(encoding="utf-8"))
    lim = r["limits"]
    assert r["all_ok"] and len(r["cases"]) == 12 and (lim["end_m"], lim["end_deg"], lim["way_m"]) == (0.05, 3.0, 0.15)
    assert all(c["max_while_sure_m"] <= lim["way_m"] for c in r["cases"].values())


# ---------------------------------------------------------------- real sockets on this computer
class FakeRobot(threading.Thread):
    """A dashboard as the robot's: a WebSocket that sends 20 messages a second and keeps all it is told."""

    def __init__(self, drop_first=True):
        super().__init__(daemon=True)
        self.s = socket.create_server(("127.0.0.1", 0))
        self.told, self.joined, self.drop, self.stop = b"", 0, drop_first, False

    def run(self):
        t0 = time.perf_counter()
        while not self.stop:
            try:
                c, _ = self.s.accept()
            except OSError:
                return
            self.joined += 1
            head = b""
            while b"\r\n\r\n" not in head:
                head += c.recv(1024)
            key = [ln.split(b": ")[1] for ln in head.split(b"\r\n") if ln.lower().startswith(b"sec-websocket-key")][0]
            ok = base64.b64encode(hashlib.sha1(key + b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11").digest())
            c.sendall(b"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: " + ok + b"\r\n\r\n")
            c.settimeout(0.001)
            for k in range(10**6):
                if self.stop or (self.drop and self.joined == 1 and k == 5):
                    break                                        # the Wi-Fi hiccups: it must join again
                t = int(1000 * (time.perf_counter() - t0))
                text = (said(t) + " " * 200).encode()
                c.sendall(b"\x81\x7e" + struct.pack(">H", len(text)) + text + (b"\x89\x02hi" if k % 10 == 0 else b""))
                try:
                    self.told += c.recv(100)
                except OSError:
                    pass
                time.sleep(0.05)
            c.close()


def test_over_real_sockets_it_finds_both_and_tells_the_robot_nothing():
    robot = FakeRobot()
    robot.start()
    mod = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    mod.bind(("127.0.0.1", 0))
    mod.settimeout(5)
    nobody = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)     # an address where nobody listens comes first
    nobody.bind(("127.0.0.1", 0))
    dead = nobody.getsockname()
    nobody.close()
    asks = []

    def module():
        ask, who = mod.recvfrom(100)
        asks.append(ask)
        t0 = time.perf_counter()
        for k in range(100):
            time.sleep(max(0, (k + 1) * 0.0504 - (time.perf_counter() - t0)))
            try:
                mod.sendto(packet(k, k * 21), who)
            except OSError:
                return                                           # the test is over
    threading.Thread(target=module, daemon=True).start()
    g, end = Got(), time.perf_counter() + 4.5
    link = K.Link(g)
    try:
        K.run(link, K.Module([dead, mod.getsockname()]), robot.s.getsockname(), lambda: time.perf_counter() < end)
    finally:
        robot.stop = True
        robot.s.close()
        mod.close()
    assert asks == [K.ASK] and link.used >= 10 and g.of("link")[-1][1:] == ("ok", "ok")
    assert robot.joined == 2
    told = robot.told
    while told:                                                   # answers to its pings, and not one other byte
        assert told[:2] == b"\x8a\x82" and told[6:8] == b"hi"
        told = told[8:]
    assert robot.told


def test_the_robots_side_only_drives_when_told():
    """The robot gives control to a phone that sends text (rover_web.h, DriverLock). This program has no way to send any."""
    src = (ROOT / "sim/e6_map_link.py").read_text(encoding="utf-8")
    assert src.count("sendall(") == 2 and "0x81" in src and "sendall(b\"\\x81" not in src


def test_the_module_program_keeps_no_password():
    main = (ROOT / "firmware/map_module/main.cpp").read_text(encoding="utf-8")
    assert "g_pass[33] = \"\"" in main and "Serial.printf(\"Saved: hotspot %s. Joining.\\n\", g_name)" in main
    assert "sim/sil/maps/" in (ROOT / ".gitignore").read_text(encoding="utf-8")      # a map of a home stays private


def test_the_ports_and_sizes_agree_with_the_program():
    h = (ROOT / "firmware/lib/rover_core/src/map_module.h").read_text(encoding="utf-8")
    assert f"kPort = {K.PORT}" in h and f'kAsk[] = "{K.ASK.decode()}"' in h and "kPoints = 12" in h
    wifi = json.loads((ROOT / "product/rover/e6_map_module.json").read_text(encoding="utf-8"))["wifi"]
    assert wifi["bytes_per_packet"][0] == len(packet(0)) and wifi["readings_per_packet"][0] == 21 * 12
    assert f"kHeadBytes = {K.HEAD.size}" in h and K.FRAME.itemsize == 6 + 3 * 12


def test_it_starts_and_says_how():
    pytest.importorskip("mujoco")
    r = subprocess.run([sys.executable, str(ROOT / "sim/e6_map_link.py"), "--help"], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0 and "--name" in r.stdout
