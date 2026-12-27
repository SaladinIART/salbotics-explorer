"""CP-N5 (D-048): the pass limits of v1.1, run with the real firmware in MuJoCo, the grid sensors and their noise.

    .venv/Scripts/python.exe sim/sil/e6_lookout_checks.py        # writes sim/out/e6_lookout_checks.json

Every run is one SilRobot: the brain reads the sensors, decides, and the drive board turns the wheels. Simulated only.
"""
from __future__ import annotations

import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import e6_floor as F  # noqa: E402  (first: one thread a worker)
import e6_grid as E  # noqa: E402
import e6_checks as C  # noqa: E402
import mujoco  # noqa: E402
from sil import SilRobot  # noqa: E402

OUT = HERE.parent / "out" / "e6_lookout_checks.json"
KEEP_MM = 50.0                                                 # Owner (D-048)
LEAD = 1.5                                                     # m from the leading tyre to the hazard at the start
TYRE = {1: 0.316, -1: 0.305}


def world(what, sign, y=0.225, h=0.05, drop=1.0):
    """The hazard's near face at x = sign * LEAD in front of the leading tyre. Returns geoms, start z, start x, face x."""
    x = sign * (LEAD + TYRE[sign])
    if what == "block":
        return [("b", (x + sign * 0.125, y, h / 2), (0.125, 0.05, h / 2))], 0.0, 0.0, x
    if what == "wall":
        return [("w", (x + sign * 0.05, 0, 0.5), (0.05, 1.5, 0.5))], 0.0, 0.0, x
    if what == "edge":
        return [("p", (x - sign * 2.0, 0, drop / 2), (2.0, 1.5, drop / 2))], drop, 0.0, x
    if what == "ramp":
        g, c = F.hill(h)
        return g, 0.0, sign * (c[0] - 0.9), None
    if what == "kerb":
        return [("k", (0.9 + 0.75, 0, h / 2), (0.75, 1.0, h / 2))], 0.0, 0.0, 2.4
    if what == "stones":                                       # flat stones under one track at a time: the arms tilt up to 20 deg
        return [(f"s{i}", (sign * (0.8 + 0.7 * i), 0.25 * (1 if i % 2 else -1), h / 2), (0.15, 0.12, h / 2)) for i in range(4)], 0.0, 0.0, None
    if what == "ledge":                                        # one wheel stands on a long ledge: that side's arm stays tilted
        x = {"R": -0.24, "M": 0.0, "F": 0.25}[y[0]] if isinstance(y, str) else 0.0
        return [("l", (x + sign * 1.4, 0.25 * (1 if y[1] == "L" else -1), h / 2), (1.5, 0.1, h / 2))], h + 0.01, 0.0, None
    return [], 0.0, 0.0, None


def run(case):
    """One drive. case: what, sign, setup, v (asked), and options. Returns what happened."""
    c = dict(light="dark", seed=1, y=0.225, h=0.05, drop=1.0, turn=0.0, tail=2.0, way="vel")
    c.update(case)
    sign = c["sign"]
    g, z, x0, face = world(c["what"], sign, c["y"], c["h"], c["drop"])
    r = SilRobot(g, grids=c["light"], seed=c["seed"], start_z=z, start_x=x0, grid_missing=c.get("missing", ()), crooked=c.get("crooked", (0.0, 0.0)))
    if c.get("yaw"):                                           # it meets the edge at an angle
        a = math.radians(c["yaw"]) / 2
        r.d.qpos[3:7] = [math.cos(a), 0, 0, math.sin(a)]
    r.console("reset", 0.3)
    r.console("setup " + c["setup"], 0.3)
    if c.get("knee"):
        r.console("knee " + c["knee"], 3.0)
    r.run(1.5)
    r.log = ""
    v = sign * c["v"]
    w = math.radians(c["turn"])                                # deg/s here, rad/s on the console
    cmd = {"vel": f"vel {v:.3f} {w:.3f}", "spin": f"vel 0 {w:.3f}", "rc": f"rc {int(math.copysign(60, v))} 0", "drive": f"drive {int(math.copysign(60, v))} 0 300"}.get(c["way"])
    if c["way"] == "go":
        r.console(f"go {int(sign * 250)} {c.get('pct', 60)}", 0.05)
    secs = c.get("secs") or (LEAD + 0.6) / c["v"] + c["tail"]
    out = {"min_gap_mm": 9999.0, "vmax": 0.0, "stops": 0, "slow_s": 0.0, "way_m": 0.0, "turned_deg": 0.0, "arm_deg": 0.0}
    at = r.d.qpos[:7].copy()
    t, last = 0.0, 0.0
    fell, still = False, 0.0
    while t < secs and still < 2.0:                            # 2 s of a held stick after its STOP, then the drive is over
        if cmd and not (c.get("once") and "STOP" in r.log):
            swing = c.get("swing") and int(t / c["swing"]) % 2          # there and back again
            r.L.sil_console((cmd.replace("vel ", "vel -") if swing else cmd).encode())
        if c.get("fault") and t >= c["fault_at"]:
            r.grid_fault = dict(c["fault"])
        r.run(0.1)
        t += 0.1
        if c.get("fault") and "stop_s" not in out and "STOP: " in r.log:
            out["stop_s"] = round(t - c["fault_at"], 2)        # rounded up to the next 0.1 s
        x = r.pos()[0]
        s = abs(r.speed())
        out["arm_deg"] = max(out["arm_deg"], abs(math.degrees(r.d.joint("rocker_L").qpos[0])))
        out["vmax"] = max(out["vmax"], s)
        q, p0 = r.d.qpos[:7], at[3:7]
        out["way_m"] += math.hypot(q[0] - at[0], q[1] - at[1])
        out["turned_deg"] += math.degrees(2 * abs(p0[0] * q[6] - p0[3] * q[3]))
        at = q.copy()
        if c.get("fault") and t > c["fault_at"] and "still_s" not in out and s < 0.01:
            out["still_s"] = round(t - c["fault_at"], 2)
        out["slow_s"] += 0.1 * (s < 0.12)
        if face is not None:
            out["min_gap_mm"] = min(out["min_gap_mm"], 1000 * (sign * face - lead_x(r, sign)))
        fell = fell or r.pos()[2] < z - 0.08
        last = s
        still = still + 0.1 if s < 0.01 and "STOP: " in r.log and not c.get("fault") else 0.0
        if "still_s" in out and "after_reset" not in out and t > c["fault_at"] + 2:
            r.console("reset", 0.2)                            # rule 5: then it may crawl that way, at 0.15 m/s at most
            out["after_reset"] = 0.0
        elif "after_reset" in out:
            out["after_reset"] = round(max(out["after_reset"], s), 3)
    log = r.log + r.read()
    assert "out of range" not in log and "Type help" not in log, (cmd, "the firmware refused the command")
    out.update(end_x=round(float(sign * r.pos()[0]), 3), end_v=round(float(last), 3), fell=bool(fell),
               stops=[ln[6:].strip() for ln in log.splitlines() if ln.startswith("STOP: ")],
               slowed=log.count("Slowed to"), warned=log.count("Low thing or step"))
    out["min_gap_mm"] = round(out["min_gap_mm"]) if face is not None else None
    out["way_m"], out["turned_deg"] = round(out["way_m"], 1), round(out["turned_deg"])
    out["arm_deg"] = round(float(out["arm_deg"]), 1)
    out["vmax"], out["slow_s"] = round(float(out["vmax"]), 2), round(out["slow_s"], 1)
    return {**case, **out}


def lead_x(r, sign):
    """How far the leading tyres' outermost corner reaches along x, whatever the heading and steering."""
    best = -9.0
    for w in C.WHEELS:
        g = mujoco.mj_name2id(r.m, mujoco.mjtObj.mjOBJ_GEOM, w)
        axle = abs(r.d.geom_xmat[g].reshape(3, 3)[0, 2])         # the wheel's axle along x
        best = max(best, sign * r.d.geom_xpos[g][0] + C.R_W * math.sqrt(max(0.0, 1 - axle * axle)) + axle * r.m.geom_size[g][1])
    return best


TOP = {"flat": 0.50, "rough": 0.35, "slope": 0.25, "kerb": 0.15}
SENSORS = ("front_L", "front_R", "rear_1", "rear_2")
ROOM_SEEDS = (1, 2, 3)


def cases():
    """group: (cases, does this one pass?). The pass limits are D-048's, written before any run."""
    def gap(r):
        return r["min_gap_mm"] >= KEEP_MM and not r["fell"]

    def arrives(r):
        moved = r["turned_deg"] > 60 if r.get("way") == "spin" else r["way_m"] > 1.0
        return not r["stops"] and not r["fell"] and moved      # a robot that stands still proves nothing

    c = {}
    c["1 low block ahead, Flat, 0.50 m/s"] = ([dict(what="block", sign=1, setup="flat", v=0.5, h=h, y=y, seed=s) for h in (0.05, 0.1)
                                              for y in (-0.28, -0.225, -0.1, 0.0, 0.1, 0.225, 0.28) for s in ROOM_SEEDS], gap)
    c["2 floor edge ahead, every setup at top speed"] = ([dict(what="edge", sign=1, setup=u, v=v, drop=d, seed=s)
                                                        for u, v in TOP.items() for d in (0.15, 1.0) for s in ROOM_SEEDS], gap)
    c["3 reverse, 0.25 m/s"] = (
        [dict(what=w, sign=-1, setup="flat", v=0.25, seed=s, h=h, drop=d, y=y) for w, h, d, y in
         (("wall", 0, 0, 0), ("block", 0.05, 0, 0.0), ("block", 0.05, 0, 0.225), ("block", 0.05, 0, -0.28), ("block", 0.05, 0, 0.28), ("edge", 0, 0.15, 0),
          ("edge", 0, 1.0, 0)) for s in ROOM_SEEDS]
        + [dict(what=w, sign=-1, setup=u, v=min(0.25, TOP[u]), seed=s) for w, u in
           (("wall", "rough"), ("wall", "slope"), ("edge", "rough"), ("edge", "slope"), ("edge", "kerb")) for s in ROOM_SEEDS], gap)
    c["4 level floor, 10 minutes: no false stop"] = ([dict(what="none", sign=1, setup=u, v=TOP[u], turn=w, swing=10.0, secs=50.0, seed=s)
                                                     for s, (u, w) in enumerate([("flat", 0.0), ("flat", 15.0), ("flat", -30.0),
                                                                                 ("rough", 0.0), ("rough", 20.0), ("slope", 10.0)] * 2)], arrives)
    c["5 ramps in Slope, over the top: no false stop"] = ([dict(what="ramp", sign=g, setup="slope", v=0.25, h=h, secs=45.0, seed=s)
                                                          for h in (10, 15, 20) for g in (1, -1) for s in ROOM_SEEDS],
                                                         lambda r: arrives(r) and r["end_x"] > 2.4)
    c["6 150 mm kerb: climbs, stops before the far edge"] = ([dict(what="kerb", sign=1, setup="kerb", v=0.15, h=0.15, secs=40.0, seed=s)
                                                             for s in ROOM_SEEDS], lambda r: gap(r) and r["end_x"] > 1.2)
    c["7 a sensor fails: STOP in 0.5 s, then 0.15 m/s at most"] = (
        [dict(what="none", sign=1 if k < 2 else -1, setup="flat", v=0.5, fault={n: f}, fault_at=2.0, secs=8.0, seed=k + 1)
         for k, n in enumerate(SENSORS) for f in ("silent", "frozen", "covered")],
        lambda r: r.get("stop_s", 9) <= 0.5 and 0.10 < r["end_v"] <= 0.155)
    c["8 a sensor missing at power-up: 0.15 m/s at most"] = (
        [dict(what="none", sign=1 if k < 2 else -1, setup="flat", v=0.5, missing=(n,), secs=5.0) for k, n in enumerate(SENSORS)],
        lambda r: not r["stops"] and 0.10 < r["end_v"] <= 0.155)
    c["9 the other ways of driving: rc, drive, go"] = (
        [dict(what=w, sign=g, setup="flat", v=0.5, way=y) for y in ("rc", "drive", "go") for w, g in
         (("block", 1), ("edge", 1), ("block", -1), ("edge", -1))], gap)
    # not pass limits: what was not asked for, told all the same
    c["x1 edge met at an angle"] = ([dict(what="edge", sign=1, setup=u, v=TOP[u], yaw=y) for u in ("flat", "rough", "slope")
                                    for y in (-45, -20, 20, 45)], gap)
    c["x2 daylight on a dark floor, forward"] = ([dict(what=w, sign=1, setup="flat", v=v, light="sun", seed=s, y=(-0.28, 0.0, 0.28)[s - 1]) for w in ("block", "edge")
                                                 for v in (0.1, 0.15, 0.25, 0.35, 0.5) for s in ROOM_SEEDS], gap)
    c["x3 daylight, reverse"] = ([dict(what=w, sign=-1, setup="flat", v=v, light="sun", seed=s) for w in ("block", "edge", "wall")
                                 for v in (0.1, 0.15, 0.25) for s in ROOM_SEEDS], gap)
    c["x4 daylight: level floor 2 minutes, kerb and ramps"] = (
        [dict(what="none", sign=1, setup="flat", v=0.5, light="sun", turn=w, swing=10.0, secs=40.0, seed=s) for s, w in enumerate((0, 15, -30))]
        + [dict(what="ramp", sign=1, setup="slope", v=0.25, h=h, light="sun", secs=45.0) for h in (10, 20)]
        + [dict(what="kerb", sign=1, setup="kerb", v=0.15, h=0.15, light="sun", secs=40.0)], arrives)
    c["x5 level floor, tightest turns, knees up and down: no false stop"] = (
        [dict(what="none", sign=g, setup="flat", v=0.25, turn=w, knee=k, secs=20.0, seed=s) for s, (g, w, k) in enumerate(
            (g, w, k) for g in (1, -1) for w in (60.0, -60.0) for k in ("900", "drive", "100"))]
        + [dict(what="none", sign=1, setup="flat", v=0.25, turn=w, way="spin", secs=15.0) for w in (45.0, -45.0)], arrives)
    off = ((1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0))
    c["x6 brackets 1 deg crooked, both ends"] = (
        [dict(what="block", sign=g, setup="flat", v=v, h=0.05, y=y, crooked=o) for g, v in ((1, 0.5), (-1, 0.25)) for o in off for y in (-0.28, 0.0, 0.28)]
        + [dict(what="edge", sign=g, setup="flat", v=v, crooked=o) for g, v in ((1, 0.5), (-1, 0.25)) for o in off]
        + [dict(what="none", sign=1, setup="flat", v=0.5, turn=15.0, swing=10.0, secs=40.0, crooked=o) for o in off],
        lambda r: arrives(r) if r["what"] == "none" else gap(r))
    c["x7 over 50 and 75 mm stones in Rough, both ways: no false stop"] = (
        [dict(what="stones", sign=g, setup="rough", v=0.2, h=h, secs=22.0, seed=s) for h in (0.05, 0.075) for g in (1, -1) for s in ROOM_SEEDS],
        lambda r: arrives(r) and r["end_x"] > 3.0)
    return c


def main(names):
    """names: the first word of the groups to run (1 2 x3 ...); none = all. Each group is saved as soon as it is done."""
    OUT.parent.mkdir(exist_ok=True)
    out = json.loads(OUT.read_text(encoding="utf-8")) if OUT.exists() and names else {}
    with ProcessPoolExecutor(7) as pool:
        for n, (qs, ok) in cases().items():
            if names and n.split()[0] not in names:
                continue
            rs = list(pool.map(run, qs))
            for r in rs:
                r["pass"] = bool(ok(r))
            gaps = [r["min_gap_mm"] for r in rs if r["min_gap_mm"] is not None]
            out[n] = {"runs": len(rs), "passed": sum(r["pass"] for r in rs), "worst_gap_mm": min(gaps) if gaps else None, "all": rs}
            print(f"{n}: {out[n]['passed']} of {len(rs)}" + (f", worst gap {min(gaps)} mm" if gaps else ""), flush=True)
            for r in rs:
                if not r["pass"]:
                    print("   ", {k: v for k, v in r.items() if k not in ("what", "slowed", "warned", "vmax", "pass")}, flush=True)
            OUT.write_text(json.dumps(dict(sorted(out.items())), indent=1), encoding="utf-8")


if __name__ == "__main__":
    main(sys.argv[1:])
