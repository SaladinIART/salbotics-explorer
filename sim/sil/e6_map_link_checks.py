"""CP-L9 (D-049): the way from the lidar to the map, with everything but the hardware.

    .venv/Scripts/python sim/sil/e6_map_link_checks.py        -> sim/out/e6_map_link.json

A drive of the simulated robot is recorded: lidar readings, position by the wheels, tilt. The readings become the lidar's serial bytes, go
through the module's real program logic (map_module.h), over a made-up Wi-Fi that loses, delays, doubles and swaps packets, and into
the real receiver (sim/e6_map_link.py). The robot's messages are written by its real code (rover_web.h). Three clocks, all different.
Everything is Simulated: a real Wi-Fi and a real lidar may do things that nobody thought of here.
"""
from __future__ import annotations

import ctypes
import json
import math
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

SIL = Path(__file__).resolve().parent
ROOT = SIL.parents[1]
sys.path[:0] = [str(SIL), str(SIL.parent)]
import e6_map as M  # noqa: E402
import e6_map_link as K  # noqa: E402
import mapview as V  # noqa: E402

INC = ROOT / "firmware/lib/rover_core/src"
SRC = [SIL / "map_module_api.cpp", INC / "map_module.h", INC / "rover_web.h"]
DLL = SIL / "build" / "e6_map_module.dll"
OUT = SIL.parent / "out" / "e6_map_link.json"
END_M, END_DEG, WAY_M = 0.05, 3.0, 0.15             # as product/rover/PLAN.md for the map itself
LAPTOP, MODULE, ROBOT = 500_000, 777, 123_456       # ms on each clock when the recording's is 0
_LIB = []

# Wi-Fi: base delay ms, mean extra delay ms, share lost, share doubled. Assumptions; nothing of a real hotspot was measured.
NETS = {"good": (2, 3, 0.0, 0.0), "busy": (3, 25, 0.05, 0.02), "bad": (5, 60, 0.30, 0.05)}


def lib():
    if not _LIB:
        if not DLL.exists() or any(s.stat().st_mtime > DLL.stat().st_mtime for s in SRC):
            DLL.parent.mkdir(parents=True, exist_ok=True)
            r = subprocess.run([sys.executable, "-m", "ziglang", "c++", "-target", "x86_64-windows-gnu", "-std=gnu++17", "-O2", "-shared",
                                "-Wall", "-Werror", f"-I{INC}", "-o", str(DLL), str(SRC[0])], capture_output=True, text=True)
            if r.returncode:
                raise RuntimeError(r.stderr[-4000:])
        L = ctypes.CDLL(str(DLL))
        L.mm_new.restype, L.mm_new.argtypes = ctypes.c_void_p, [ctypes.c_uint32]
        L.mm_free.argtypes = [ctypes.c_void_p]
        L.mm_bytes.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int, ctypes.c_uint32, ctypes.c_char_p]
        L.mm_crc.restype, L.mm_crc.argtypes = ctypes.c_uint8, [ctypes.c_char_p, ctypes.c_int]
        L.robot_json.argtypes = [ctypes.c_uint32] + [ctypes.c_float] * 4 + [ctypes.c_char_p, ctypes.c_int]
        _LIB.append(L)
    return _LIB[0]


class Record:
    """Takes a Feed's messages and keeps them; passes them on too."""

    def __init__(self, to=None):
        self.to, self.pose, self.true, self.turn = to, [], [], []

    def put(self, msg):
        if msg[0] == "pose":
            self.pose.append(msg[1:5])
            self.true.append(msg[5])
        elif msg[0] == "turn":
            self.turn.append(msg[1:])
        if self.to:
            self.to.put(msg)

    def where(self, t_ms):
        """The true position at t_ms, as seen from the one at the first message."""
        t = np.array([p[0] for p in self.pose], float)
        q = np.array(self.true)
        q[:, 2] = np.unwrap(q[:, 2])
        return M.between(self._first, np.array([np.interp(t_ms, t, q[:, k]) for k in range(3)]))

    def begin(self, t_ms):
        self._first = np.zeros(3)
        self._first = self.where(t_ms)


def frames(rec, change=None):
    """The lidar's serial data: (when its last byte is out, 47 bytes). change(t, raw angle deg, r_m) may alter the readings."""
    t = np.concatenate([np.asarray(s[0], float) for s in rec.turn])
    a = np.concatenate([np.degrees(-s[1]) % 360 for s in rec.turn])
    r = np.concatenate([s[2] for s in rec.turn])
    t = t - 5 + 0.2 * (1 + np.arange(len(t)) % 25)               # the simulator casts 25 readings at once, at the end of 5 ms
    if change:
        r = change(t, a, r)
    raw, mm = np.rint(a * 100).astype(int) % 36000, np.rint(r * 1000).astype(int)
    out = []
    for i in range(0, len(t) - 11, 12):
        b = bytearray(b"\x54\x2c" + (3600).to_bytes(2, "little") + int(raw[i]).to_bytes(2, "little"))
        for d in mm[i:i + 12]:
            b += int(d).to_bytes(2, "little") + b"\xc8"
        b += int(raw[i + 11]).to_bytes(2, "little") + (int(t[i + 11]) % 30000).to_bytes(2, "little")
        b.append(lib().mm_crc(bytes(b), 46))
        out.append((t[i + 11] + K.SERIAL_MS, bytes(b)))
    return out


def sent(rec, net="good", seed=1, change=None, broken=0.0, restart_ms=None, off=(), robot_restart_ms=None, tilt=True):
    """Everything that reaches the laptop, in that order: (laptop ms, "lidar" or "robot", data).
    broken: share of serial frames with a wrong byte. restart_ms: the module starts again. off: [(from, to)] no Wi-Fi at all.
    robot_restart_ms: the robot starts again there, counting from zero. tilt False: the robot does not know its tilt."""
    base, extra, loss, twice = NETS[net]
    rng = np.random.default_rng(seed)
    L, buf, out = lib(), ctypes.create_string_buffer(2048), []
    heard = lambda t: not any(a <= t < b for a, b in off)
    mod, boot, zero = L.mm_new(1000 + seed), 0, 0.0
    for t, b in frames(rec, change):
        if restart_ms and not boot and t >= restart_ms:
            L.mm_free(mod)
            mod, boot, zero = L.mm_new(9000 + seed), 1, t + MODULE - 40
        if rng.random() < broken:
            b = bytearray(b)
            b[rng.integers(47)] ^= 1 << rng.integers(8)
        n = L.mm_bytes(mod, bytes(b), 47, int(t + rng.uniform(0, 2) + MODULE - zero), buf)
        if n and heard(t):
            for _ in range(1 + (rng.random() < twice)):
                if rng.random() >= loss:
                    out.append((t + base + rng.exponential(extra), "lidar", buf.raw[:n]))
    L.mm_free(mod)
    last, zero = 0.0, None
    for (t, x, y, th), (_, _, _, lean) in zip(rec.pose[::2], _tilts(rec)[::2]):      # ten a second
        if robot_restart_ms and t >= robot_restart_ms:
            zero = zero or (t, np.array([x, y, th]))
            x, y, th = M.between(zero[1], np.array([x, y, th]))
        clock = t - zero[0] if zero else t + ROBOT
        n = L.robot_json(int(clock), x, y, (th + math.pi) % (2 * math.pi) - math.pi, math.degrees(lean) if tilt else math.nan, buf, 2048)
        if heard(t):                                             # a lost packet is sent again and holds up the ones behind it
            last = max(last, t + base + rng.exponential(extra) + (200 if rng.random() < loss else 0))
            out.append((last, "robot", buf.raw[:n].decode()))
    return [(t + LAPTOP, k, d) for t, k, d in sorted(out, key=lambda e: e[0])]


def _tilts(rec):
    t = np.array([s[0][-1] for s in rec.turn], float)
    lean = np.array([s[3] for s in rec.turn])
    return [(0, 0, 0, float(np.interp(p[0], t, lean))) for p in rec.pose]


class Judge:
    """A LiveMap that knows the truth: collects (state, m, deg) a turn."""

    def __init__(self, rec, auto=None):
        self.rec, self.live, self.rows, self.links = rec, V.LiveMap(), [], []
        self.auto = auto

    def put(self, msg):
        self.live.put(msg)
        if msg[0] == "link":
            self.links.append(msg[1:])
        if msg[0] == "turn" and self.live.fix is not None:
            f = self.live.fix
            if f.state == "search":
                self.rows.append((f.state, 0.0, 0.0))
                return
            e = M.between(self.rec.where(msg[1][-1] - LAPTOP), np.array(f[:3]))
            self.rows.append((f.state, math.hypot(e[0], e[1]), abs(math.degrees(e[2]))))


def replay(rec, **how):
    """The recording through module, Wi-Fi and receiver. Returns the Judge and the Link."""
    events = sent(rec, **how)
    j = Judge(rec)
    rec.begin(rec.pose[0][0])
    link = K.Link(j)
    for t, kind, data in events:
        (link.packet if kind == "lidar" else link.message)(data, t)
    return j, link


def summary(j, link):
    e = np.array([r[1:] for r in j.rows if r[0] != "search"])
    sure = np.array([r[1] for r in j.rows if r[0] in ("ok", "first")] or [0.0])
    states = [r[0] for r in j.rows]
    return {"turns_used": link.used, "turns_dropped": link.dropped, "packets_lost": link.lidar.lost, "frames_broken": link.lidar.bad,
            "end_m": float(e[-1, 0]), "end_deg": float(e[-1, 1]), "max_m": float(e[:, 0].max()), "max_deg": float(e[:, 1].max()),
            "max_while_sure_m": float(sure.max()), "states": {s: states.count(s) for s in sorted(set(states))}}


def arms(t, a, r):
    """Both front arms in the way for as long as the arms stay up: half of every 6 s. A straight part 0.22 m to each side."""
    side = np.radians(np.where(a < 180, a, 360 - a))
    y = 0.22 / np.maximum(np.sin(side), 1e-6)
    x = 0.150 + y * np.cos(side)
    return np.where((x > 0.10) & (x < 0.34) & (t % 6000 < 3000), y, r)


def house_drive():
    import e6_map_proof as P
    run = P.Run(P.house(), (1.0, 2.0, 0), seed=300)
    rec = Record(run.live)
    run.feed.to = rec
    done = all([run.to(*q) for q in P.HOUSE_WAY])
    run.go(0.5)
    today = {"end_m": run.live.error_m, "end_deg": math.degrees(run.live.error_rad), "finished": done}
    return rec, today


# case: how, with which random numbers, and whether the limits for the end and the way count (else only: never sure of a wrong place)
CASES = {
    "good Wi-Fi": (dict(net="good"), (1,), True),
    "busy Wi-Fi: 5 % lost, 25 ms late": (dict(net="busy"), (1, 2, 3), True),
    "broken serial bytes: 2 % of frames": (dict(net="good", broken=0.02), (1,), True),
    "module starts again": (dict(net="good", restart_ms=30_000), (1,), True),
    "arms in the way half of the time": (dict(net="good", change=arms), (1,), True),
    "no Wi-Fi for 4 s": (dict(net="good", off=[(25_000, 29_000)]), (1,), True),
    "robot starts again": (dict(net="good", robot_restart_ms=30_000), (1,), True),
    "bad Wi-Fi: 30 % lost, 60 ms late": (dict(net="bad"), (1, 2, 3), False),
}


def _case(a):
    rec, how = a
    return summary(*replay(rec, **how))


def main():
    rec, today = house_drive()
    rec.to = None                                                # the other processes need only the recording
    lib()
    out = {"note": "Simulated. Limits as for the map itself (PLAN.md), set before the runs.",
           "limits": {"end_m": END_M, "end_deg": END_DEG, "way_m": WAY_M}, "today_without_the_link": today, "cases": {}}
    jobs = [(f"{name}, try {k}", strict, {**how, "seed": k}) for name, (how, seeds, strict) in CASES.items() for k in seeds]
    with ProcessPoolExecutor(6) as pool:
        done = list(pool.map(_case, [(rec, j[2]) for j in jobs]))
    for (name, strict, _), s in zip(jobs, done):
        s["ok"] = bool(s["max_while_sure_m"] <= WAY_M and (not strict or (s["end_m"] <= END_M and s["end_deg"] <= END_DEG and s["max_m"] <= WAY_M)))
        out["cases"][name] = s
        print(f"{'PASS' if s['ok'] else 'FAIL'}  {name}: end {100 * s['end_m']:.1f} cm {s['end_deg']:.1f} deg, max {100 * s['max_m']:.1f} cm, "
              f"used {s['turns_used']}, dropped {s['turns_dropped']}, lost {s['packets_lost']}, {s['states']}", flush=True)
    out["all_ok"] = all(s["ok"] for s in out["cases"].values())
    OUT.write_text(json.dumps(out, indent=1, default=float) + "\n", encoding="utf-8")
    print("today:", today)


if __name__ == "__main__":
    main()
