"""Explorer 6 v1.1 (CP-N3, D-048): the floor logic (firmware/lib/rover_core/src/rover_floor.h) on recorded drives.

    .venv/Scripts/python.exe sim/e6_floor.py           # about a minute; writes sim/out/e6_floor_check.json

1. drives(): the MuJoCo robot really drives (its own wheels and arms, no firmware) over level floor, blocks, edges, ramps,
   stones and a kerb, forwards and in reverse, and the four grid sensors of sim/e6_grid.py are recorded.
2. The real header, built with zig, reads the frames with sensor noise and says what it sees.
The robot does not act on it here: that is CP-N4.
"""
from __future__ import annotations

import ctypes
import json
import math
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import e6_grid as E  # noqa: E402  (first: it sets one thread a worker)
import e6_checks as C  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

ROOT = HERE.parent
OUT = HERE / "out" / "e6_floor_check.json"
DT = 0.002
FRAME = E.A["frame_s"][0][8]
RAMP_LEN = 1.2                                                 # Design (E6_BENCH_KIT): the 1200 mm ramp deck
TOP_LEN = 1.0                                                  # Assumption: a level top the robot fits on
T = 0.05                                                       # box half thickness


def hill(deg):
    """Ramp up, level top, ramp down, symmetric about x = 0. Returns boxes and the four corner x positions."""
    a = math.radians(deg)
    h, run = RAMP_LEN * math.sin(a), RAMP_LEN * math.cos(a)
    x = [-TOP_LEN / 2 - run, -TOP_LEN / 2, TOP_LEN / 2, TOP_LEN / 2 + run]
    g = [("top", (0, 0, h - T), (TOP_LEN / 2, 1.0, T))]
    for n, s in (("up", 1), ("down", -1)):
        mx, mz = -s * (TOP_LEN / 2 + run / 2), h / 2
        g.append((n, (mx + s * T * math.sin(a), 0, mz - T * math.cos(a)), (RAMP_LEN / 2, 1.0, T), s * deg))
    return g, x


def scenes():
    """name: (boxes, start x, start z, speed, seconds, (kind, x of the hazard's near face or None))"""
    out = {"level": ([], 0.0, 0.0, 0.50, 5.0, None)}
    for h in (50, 100):
        for y in (225, 50):
            out[f"block {h} y {y}"] = ([("b", (1.2 + 0.125, y / 1000, h / 2000), (0.125, 0.05, h / 2000))], 0.0, 0.0, 0.25, None,
                                       ("low", 1.2))
    out["wall"] = ([("w", (1.25, 0, 0.5), (0.05, 1.0, 0.5))], 0.0, 0.0, 0.25, None, ("low", 1.2))
    for drop in (150, 1000):
        out[f"edge {drop}"] = ([("p", (-0.8, 0, drop / 2000), (2.0, 1.0, drop / 2000))], 0.0, drop / 1000, 0.25, None, ("edge", 1.2))
    for deg in (10, 15, 20):
        g, x = hill(deg)
        out[f"ramp {deg}"] = (g, x[0] - 0.55, 0.0, 0.25, None, ("ramp", x))
    out["stones 30"] = ([(f"s{i}", (0.6 + 0.6 * i, 0, 0.015), (0.04, 1.0, 0.015)) for i in range(4)], 0.0, 0.0, 0.35, 7.0, None)
    out["kerb 150"] = ([("k", (0.9 + 0.75, 0, 0.075), (0.75, 1.0, 0.075))], 0.0, 0.0, 0.15, 16.0, ("kerb", (0.9, 2.4)))
    return out


def drive(name, sign):
    """Drive one scene (sign -1: the same scene met in reverse). Per frame: time, body x, tyre x, pitch (deg, + nose
    down, true), knee, what each of the two sensors at that end reads in a room and in daylight (m, inf = no target)."""
    boxes, x0, z0, v, secs, hz = scenes()[name]
    if sign < 0:                                                  # mirror the world, turn nothing: the robot backs into it
        boxes = [(n, (-c[0], c[1], c[2]), h, *([-e[0]] if e else [])) for n, c, h, *e in boxes]
        x0 = -x0
    m = C.build(boxes, DT, C.A["mu"][0])
    r = C.Robot(m, z0=z0, x0=x0)
    d = r.d
    S = {li: E.mount(m, E.FRONT if sign > 0 else E.REAR, sign, 2, light=li) for li in E.LIGHTS}
    end = None
    if hz and hz[0] in ("low", "edge"):
        end = hz[1] - (0.03 if hz[0] == "edge" else 0.02)
        secs = (hz[1] + 1.0) / v
    elif hz and hz[0] == "ramp":
        secs = (hz[1][3] - hz[1][0] + 1.4) / v
    every, n = int(round(FRAME / DT)), int(secs / DT)
    rows, w = [], np.zeros(6)
    for i in range(int(0.6 / DT) + n):
        go = i * DT > 0.6
        tgt = 0.0 if not go or (name == "level" and i * DT > 0.6 + secs - 1.0) else sign * v   # level ends with a hard stop
        step = C.A["accel_mps2"][0] * DT / C.R_W
        w = w + np.clip(tgt / C.R_W - w, -step, step) if tgt else np.zeros(6)
        r.wheels(w, DT)
        r.steer([0, 0, 0, 0])
        r.step()
        if i % every == 0 and i * DT > 0.4:
            Rb = d.xmat[r.body].reshape(3, 3)
            tyre = E.tyre_x(m, d, sign)
            rows.append([i * DT, sign * r.pos()[0], tyre, math.degrees(math.asin(-Rb[2, 0])), sign * d.qvel[0]]
                        + [q for li in E.LIGHTS for k in (0, 1) for q in S[li][k].read(*S["sun"][k].cast(d))[0]])
            if end is not None and tyre >= end:
                break
    return np.array(rows, dtype=np.float32)


def _drive(a):
    return a, drive(*a)


JOBS = [(n, s) for n in scenes() for s in ((1, -1) if n not in ("kerb 150", "stones 30") else (1,))]


def drives(pool, jobs=JOBS):
    return dict(pool.map(_drive, jobs))


# ------------------------------------------------------------------ the real header
FLAT, SLOPED, KERB = 0, 1, 2
FIELDS = ("kind", "edge", "edge_mm", "thing", "thing_mm", "top_mm", "unsure", "unsure_mm", "flags")
SRC = [HERE / "sil" / "floor_api.cpp", ROOT / "firmware/lib/rover_core/src/rover_floor.h"]
DLL = HERE / "sil" / "build" / "e6_floor.dll"
_LIB = []


def build():
    if not DLL.exists() or any(s.stat().st_mtime > DLL.stat().st_mtime for s in SRC):
        DLL.parent.mkdir(parents=True, exist_ok=True)
        r = subprocess.run([sys.executable, "-m", "ziglang", "c++", "-target", "x86_64-windows-gnu", "-std=gnu++17", "-O2", "-shared",
                            "-Wall", "-Werror", f"-I{SRC[1].parent}", "-o", str(DLL), str(SRC[0])], capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError(r.stderr[-4000:])
    return DLL


def logic(which, mm, ok, knee, nose_up, travel, sun, ground):
    """rover_floor.h over a whole recording. which: 0 front left, 1 front right, 2 rear left, 3 rear right."""
    if not _LIB:
        _LIB.append(ctypes.CDLL(str(build())))
    n = len(mm)
    f = lambda x: np.ascontiguousarray(np.broadcast_to(x, n), np.float32)
    a = [np.ascontiguousarray(mm, np.uint16), np.ascontiguousarray(ok, np.uint8), f(knee), f(nose_up), f(travel)]
    out = np.zeros((n, len(FIELDS)), np.float32)
    ptr = [x.ctypes.data_as(ctypes.c_void_p) for x in a]
    _LIB[0].floor_run(which, n, *ptr, int(sun), ground, out.ctypes.data_as(ctypes.c_void_p))
    return out


def noisy(q, li, rng):
    """What the sensor would send: the same noise as e6_grid.Grid.frame (half fixed for each zone, half new each frame)."""
    ok = np.isfinite(q)
    q = np.where(ok, q, 0.0)
    sd = np.where(q <= 0.2, E.A["err_near_m"][0], E.A["err"][0][8][li] * q) / 2.7
    fix, live = math.sqrt(E.A["err_fixed_share"][0]), math.sqrt(1 - E.A["err_fixed_share"][0])
    q = q + sd * (fix * rng.normal(size=64) + live * rng.normal(size=q.shape)) * ok
    return np.rint(np.maximum(q, 0) * 1000), ok


GROUND = {"level": FLAT, "block": FLAT, "wall": FLAT, "edge": FLAT, "ramp": SLOPED, "stones": SLOPED, "kerb": KERB}
WARM = 60                                                      # 4 s of level floor first: the drives here are short


def replay(rec, name, sign, li, seed):
    """Both sensors of one end over one drive: (recording, answers [sensor, frame, field])."""
    v = np.concatenate([np.repeat(rec[:1], WARM, 0), rec])
    rng = np.random.default_rng(seed)
    travel = np.diff(v[:, 1], prepend=v[0, 1]) * 1000
    out = []
    for k in (0, 1):
        q = v[:, 5 + 128 * E.LIGHTS.index(li) + 64 * k:][:, :64]
        out.append(logic((0 if sign > 0 else 2) + k, *noisy(q, li, rng), 500, -v[:, 3], travel, li == "sun", GROUND[name.split()[0]]))
    return v[WARM:], np.array(out)[:, WARM:]


def judge(a):
    """One scene, many noise seeds: how often and from how far each answer comes."""
    (name, sign), rec, seeds = a
    hz = scenes()[name][5]
    res = {}
    for li in E.LIGHTS:
        first, frames = {"edge": [], "thing": [], "unsure": []}, {"edge": 0, "thing": 0, "unsure": 0}
        far, false_climb = [], 0
        for s in range(seeds):
            v, o = replay(rec, name, sign, li, s)
            for f in first:
                hit = (o[:, :, FIELDS.index(f)] > 0).any(0)
                frames[f] += int(hit.sum())
                if hz and hz[0] in ("low", "edge"):
                    gap = 1000 * (hz[1] - v[:, 2])
                    first[f].append(int(round(gap[np.argmax(hit)])) if hit.any() else 0)
                elif hit.any():
                    first[f].append(1)
                if name == "kerb 150" and f == "edge":
                    false_climb += int((hit & (v[:, 2] < hz[1][1] - 0.5)).sum())
                    ok = hit & (v[:, 2] >= hz[1][1] - 0.5)
                    far.append(int(round(1000 * (hz[1][1] - v[np.argmax(ok), 2]))) if ok.any() else 0)
        r = {}
        for f in first:
            r[f] = {"runs": sum(1 for x in first[f] if x), "frames_a_run": round(frames[f] / seeds, 1)}
            if hz and hz[0] in ("low", "edge"):
                r[f]["gap_mm"] = {"worst": min(first[f]), "typical": int(np.median(first[f]))}
        if name == "kerb 150":
            r["edge_while_climbing"], r["far_edge_gap_mm"] = false_climb, {"worst": min(far), "typical": int(np.median(far))}
        res[li] = r
    return f"{name} {'forward' if sign > 0 else 'reverse'}", {"seeds": seeds, **res}


KNEES = (0, 250, 500, 750, 1000)
OFFS = (-E.MOUNT_DEG, 0.0, E.MOUNT_DEG)
MINUTES = 10
DRAWS = 8                                                      # other fixed zone errors each time; 2 with a crooked bracket


def level(knee_pm):
    """Standing on a level floor at one knee height, brackets true and crooked: false answers, and the header's stance table."""
    lo, hi = (math.radians(x) for x in C.LINKS["links"]["front_L"]["joint"]["range_deg"])
    ang = hi * (500 - knee_pm) / 500 if knee_pm <= 500 else lo * (knee_pm - 500) / 500
    m, rate = E.world(), (hi - lo) / 6.25
    r = C.Robot(m, z0=E.PLAT)
    for i in range(int(5.5 / DT)):
        r.wheels(np.zeros(6), DT)
        r.steer([0, 0, 0, 0])
        for k in r.kact:
            r.d.ctrl[k] = math.copysign(rate, ang) if i * DT < abs(ang) / rate else 0.0
        r.step()
    d = mujoco.MjData(m)
    d.qpos[:] = r.d.qpos
    E.place(m, d)
    R, x = d.xmat[r.body].reshape(3, 3), d.xpos[r.body]
    out = {"stance": [float(x) for x in (round(math.degrees(math.asin(-R[2, 0])), 2), round((x[2] - E.PLAT - E.BODY_Z0) * 1000, 1),
                      round((E.tyre_x(m, d, 1) - x[0]) * 1000, 1), round((E.tyre_x(m, d, -1) + x[0]) * 1000, 1))]}
    n = int(MINUTES * 60 / FRAME)
    for off in OFFS:
        for li in E.LIGHTS:
            c, near = np.zeros(3, int), 0
            for sign, p in ((1, E.FRONT), (-1, E.REAR)):
                for k, s in enumerate(E.mount(m, {**p, "pitch": p["pitch"] + off}, sign, 2, light=li)):
                    q = s.look(d)[0]
                    for g in (FLAT, SLOPED):
                        for draw in range(DRAWS if off == 0 else 2):
                            rng = np.random.default_rng(100 * draw + 10 * g + k + (5 if sign < 0 else 0))
                            o = logic((0 if sign > 0 else 2) + k, *noisy(np.repeat(q[None], n, 0), li, rng), knee_pm, 0.0, 16.0,
                                      li == "sun", g)
                            for j, f in enumerate(("edge", "thing", "unsure")):
                                on = o[:, FIELDS.index(f)] > 0
                                c[j] += int((on[1:] & ~on[:-1]).sum() + on[0])
                                if f == "thing" and g == FLAT:             # near enough to stop the robot at this knee height?
                                    on &= o[:, FIELDS.index("thing_mm")] < 80 + 330 * (0.15 if knee_pm < 400 else 0.50)
                                    near += int((on[1:] & ~on[:-1]).sum() + on[0])
            out[f"bracket {off:+.1f} {li}"] = {"edge": int(c[0]), "thing": int(c[1]), "unsure": int(c[2]), "stops_in_flat": near}
    return str(knee_pm), out


def main():
    build()
    with ProcessPoolExecutor(6) as pool:
        lv = pool.map(level, KNEES)
        rec = drives(pool)
        sc = dict(pool.map(judge, [(k, v, 60) for k, v in rec.items()]))
        lv = dict(lv)
    res = {"note": "Simulated (CP-N3). Dark grey floor (17 %), guaranteed sensor ranges; 'dark' = a room, 'sun' = 5 klux of daylight. "
                   "gap_mm: from the leading tyre when the answer first comes, 0 = never. The robot does not act on it yet.",
           "scenes": sc, "level_draws": {"minutes": MINUTES, "straight": DRAWS, "crooked": 2}, "level": lv}
    OUT.write_text(json.dumps(res, indent=1) + "\n", encoding="utf-8", newline="\n")
    for k, r in sc.items():
        for li in E.LIGHTS:
            x = r[li]
            print(f"{k:24s}{li:5s}", "  ".join(f"{f} {x[f]['runs']}/{r['seeds']}" + (f" at {x[f]['gap_mm']['worst']}..{x[f]['gap_mm']['typical']}"
                  if "gap_mm" in x[f] else f" ({x[f]['frames_a_run']} frames)") for f in ("edge", "thing", "unsure")),
                  {a: b for a, b in x.items() if a not in ("edge", "thing", "unsure")} or "")
    for k, r in lv.items():
        print("knees", k, r["stance"], {a: tuple(b.values()) for a, b in r.items() if a != "stance"})


if __name__ == "__main__":
    main()
