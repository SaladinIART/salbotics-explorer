"""CP-L5 (D-049): the proof runs of the map pack, with the real firmware driving, in places that the development did not use.

    .venv/Scripts/python sim/sil/e6_map_proof.py <case> <first try> <tries>     cases: see CASES; one JSON file each in sim/out/map_proof
    .venv/Scripts/python sim/sil/e6_map_proof.py report                          the pass limits against all results

The pass limits were set in product/rover/PLAN.md before these runs. Everything is Simulated.
"""
from __future__ import annotations

import json
import math
import random
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mapview as V  # noqa: E402
from sil import SilRobot  # noqa: E402

LD, M = V.LD, V.M
OUT = Path(__file__).resolve().parents[1] / "out" / "map_proof"
RESULT = OUT.parent / "e6_map_proof.json"                       # all tries in one file, in git
MAPS = Path(__file__).resolve().parent / "maps"                  # made here, not in git
END_M, END_DEG, WAY_M = 0.05, 3.0, 0.15                          # the limits of PLAN.md
PLACE_M, PLACE_DEG = 0.15, 5.0
REAL_S = 420                                                     # a batch stops starting new tries after this


def house(moved=None):
    """A flat of 9 x 6 m: living room, kitchen, bedroom. moved: a random generator that shifts three pieces of furniture."""
    small = [["chair", 3.9, 0.6, 0.45, 0.45, 0.5], ["plant", 0.5, 5.4, 0.4, 0.4, 0.5], ["table", 2.2, 3.0, 1.2, 0.7, 0.5]]
    if moved:
        for t in small:
            t[1] += moved.choice((-1, 1)) * moved.uniform(0.3, 0.8) if t[1] > 1 else moved.uniform(0.3, 0.8)
            t[2] += moved.uniform(0, 0.6) if t[2] < 1 else -moved.uniform(0.3, 0.8)
    return LD._walls("h", (0, 0, 9, 0), (0, 6, 9, 6), (0, 0, 0, 6), (9, 0, 9, 6), (5, 0, 5, 2.2), (5, 3.2, 5, 6), (5, 3.4, 6.2, 3.4),
                     (7.2, 3.4, 9, 3.4)) + [
        LD._thing("sofa", 1.5, 0.6, 2.0, 0.9), LD._thing("bench", 2.5, 5.7, 1.6, 0.4), LD._thing("counter", 8.6, 1.5, 0.6, 2.6),
        LD._thing("fridge", 5.5, 0.45, 0.7, 0.7), LD._thing("bed", 8.1, 5.0, 1.6, 1.8), LD._thing("wardrobe", 5.55, 5.7, 0.9, 0.5)] + [
        LD._thing(*t) for t in small]


HOUSE_WAY = [(4.2, 2.0), (4.2, 2.7), (5.8, 2.7), (6.7, 2.5), (7.0, 1.3), (6.7, 2.6), (6.7, 4.3), (6.6, 4.9), (6.7, 2.7), (4.2, 2.7),
             (4.1, 4.5), (1.0, 4.4), (1.0, 2.0)]


def twins():
    """Two equal bedrooms on a hall that differs only at its ends."""
    out = LD._walls("t", (0, 0, 9, 0), (0, 2.0, 1.9, 2.0), (2.9, 2.0, 6.1, 2.0), (7.1, 2.0, 9, 2.0), (0, 0, 0, 2.0), (9, 0, 9, 2.0),
                    (0.8, 2.0, 0.8, 5.2), (4.0, 2.0, 4.0, 5.2), (0.8, 5.2, 4.0, 5.2), (5.0, 2.0, 5.0, 5.2), (8.2, 2.0, 8.2, 5.2),
                    (5.0, 5.2, 8.2, 5.2))
    for k, x in enumerate((0.8, 5.0)):
        out += [LD._thing(f"bed{k}", x + 0.95, 4.4, 1.7, 1.3), LD._thing(f"shelf{k}", x + 2.95, 3.4, 0.35, 0.9)]
    return out + [LD._thing("coats", 0.35, 1.6, 0.5, 0.6)]


def corridor():
    """30 m: from the middle the lidar reaches neither end (a painted wall square on: 9.5 m)."""
    return LD._walls("c", (0, -0.75, 30, -0.75), (0, 0.75, 30, 0.75), (0, -0.75, 0, 0.75), (30, -0.75, 30, 0.75))


RAMP_L, RAMP_X = 2.0, 2.5


def ramp_room(deg):
    """A room of 8 x 5 m with walls up to a ceiling at 2.4 m, a ramp and a platform."""
    t, h = math.radians(deg), 2.4
    top = RAMP_L * math.sin(t)
    x1 = RAMP_X + RAMP_L * math.cos(t)
    walls = [(n, (c[0], c[1], h / 2), (a[0], a[1], h / 2)) for n, c, a in LD._walls("w", (0, 0, 8, 0), (0, 5, 8, 5), (0, 0, 0, 5), (8, 0, 8, 5))]
    slab = ("ramp", (RAMP_X + math.cos(t) * RAMP_L / 2 + math.sin(t) * 0.05, 2.5, math.sin(t) * RAMP_L / 2 - math.cos(t) * 0.05),
            (RAMP_L / 2, 0.8, 0.05), deg)
    return walls + [slab, ("top", (x1 + 0.9, 2.5, top / 2), (0.9, 0.8, top / 2)), ("ceiling", (4, 2.5, h + 0.05), (4, 2.5, 0.05)),
                    LD._thing("box", 1.0, 4.4, 0.6, 0.6), LD._thing("cabinet", 4.0, 0.25, 1.2, 0.4)]


class Run:
    """A robot with the lidar and a live map in this place, driven by console commands as a person would."""

    def __init__(self, geoms, at, seed=1, setup="flat"):
        # the simulator always starts at (0, 0): the building is moved so that this is the start (inside a wall the robot is squeezed)
        self.off = np.array(at[:2], dtype=float)
        self.geoms = geoms
        self.r = SilRobot([(g[0], (g[1][0] - at[0], g[1][1] - at[1], g[1][2]), *g[2:]) for g in geoms], seed=seed)
        self.r.console("reset", 0.3)
        self.r.console("setup " + setup, 0.3)
        self.live, self.log, self.each = V.LiveMap(), [], None
        self.put(at)
        self.r.run(0.3)
        self.feed = V.Feed(self.r, self.live)
        self.r.lidar.rng = np.random.default_rng([seed, 49])

    def put(self, at):
        """Set down at (x, y, deg); the wheels notice nothing."""
        d, a = self.r.d, math.radians(at[2]) / 2
        d.qpos[0:2], d.qpos[3:7], d.qvel[:] = at[:2] - self.off, (math.cos(a), 0, 0, math.sin(a)), 0
        mujoco.mj_forward(self.r.m, d)

    def save(self, name):
        """With the start in the building's own coordinates, for the errors after loading."""
        keep = self.live.start
        self.live.start = keep + [*self.off, 0]
        self.live.put(("save", str(MAPS / f"{name}.npz")))
        self.live.start = keep

    def load(self, name):
        self.live.put(("load", str(MAPS / f"{name}.npz")))
        self.live.start = self.live.start - [*self.off, 0]

    def pose(self):
        x, p = self.r.d.xmat[self.r.r.body], self.r.d.xpos[self.r.r.body]
        return p[0] + self.off[0], p[1] + self.off[1], math.atan2(x[3], x[0])

    def go(self, seconds, v=0.0, w=0.0):
        r, seen = self.r, self.live.fix
        for _ in range(int(round(seconds * 1000))):
            if r.t_ms % 100 == 0:
                r.L.sil_console(f"vel {v:.3f} {w:.3f}".encode())
            asked = self.feed.tick()
            r.step_ms()
            if asked or r.t_ms % 20 == 0:
                for ln in r.read().splitlines():
                    if not self.feed.line(ln.strip()) and ln.strip().startswith(("STOP", "Stuck")):
                        self.log.append(f"{r.t_ms / 1000:.1f} s {ln.strip()[:90]}")
                if self.live.fix is not seen:
                    seen = self.live.fix
                    if self.each:
                        self.each(seen)

    def to(self, x, y, v=0.45, limit_s=40, back=False):
        end, said = self.r.t_ms + limit_s * 1000, len(self.log)
        while self.r.t_ms < end:
            px, py, th = self.pose()
            if math.hypot(x - px, y - py) < 0.12:
                return True
            if len(self.log) > said and self.log[-1].split(" s ")[1].startswith("STOP"):       # as a person: let go, back off a little
                self.go(0.3)
                self.go(0.8, -0.2 if not back else 0.2)
                self.go(0.2)
            said = len(self.log)
            e = M.wrap(math.atan2(y - py, x - px) - th + (math.pi if back else 0))
            self.go(0.1, 0.0 if abs(e) > 0.35 else (-1 if back else 1) * v * math.cos(e), max(-0.6, min(0.6, 1.8 * e)))
        return False


def free_spot(rnd, geoms, box):
    """Somewhere the robot can stand, at any heading."""
    while True:
        x, y = rnd.uniform(box[0], box[1]), rnd.uniform(box[2], box[3])
        if min(math.hypot(max(abs(x - g[1][0]) - g[2][0], 0), max(abs(y - g[1][1]) - g[2][1], 0)) for g in geoms) > 0.45:
            return x, y, rnd.uniform(-180, 180)


# ---------------------------------------------------------------- the cases; each returns one result a try
def drive(k):
    """20 m and more through the house, ending where it started. The house lies at a new angle to the map each time."""
    a = (0, 20, 45, -33, 70)[k % 5]
    run = Run(house(), (1.0, 2.0, a), seed=100 + k)
    way, last, errs, states = [0.0], [run.pose()], [], []

    def each(f):
        p = run.pose()
        way[0] += math.hypot(p[0] - last[0][0], p[1] - last[0][1])
        last[0] = p
        errs.append((run.live.error_m, math.degrees(run.live.error_rad), run.live.wheel_error_m))
        states.append(f.state)
    run.each = each
    done = all([run.to(*q) for q in HOUSE_WAY])
    run.go(0.5)
    e = np.array(errs)
    if not (MAPS / "proof_house.npz").exists():
        run.save("proof_house")
    return {"start_deg": a, "finished": done, "path_m": way[0], "end_m": e[-1, 0], "end_deg": e[-1, 1], "max_m": e[:, 0].max(),
            "max_deg": e[:, 1].max(), "wheels_end_m": e[-1, 2], "states": {s: states.count(s) for s in sorted(set(states))}, "robot_said": run.log[:6]}


def tries(run, rnd, limit_s=60, turn_only=False):
    """After loading a map: drives like a person (forward if free, else turn) until sure. The result of one try."""
    t0, first = run.r.t_ms, []
    worst = [0.0, 0.0]
    sure_at = [None]

    def each(f):
        first.append(f.state)
        if f.state not in ("search", "lost"):
            sure_at[0] = sure_at[0] or (run.r.t_ms - t0) / 1000
            worst[0], worst[1] = max(worst[0], run.live.error_m), max(worst[1], math.degrees(run.live.error_rad))
    run.each = each
    run.go(0.3)
    side = rnd.choice((-1, 1))
    while sure_at[0] is None and run.r.t_ms - t0 < limit_s * 1000:
        free = min(run.r.tof_mm) > 700 and not turn_only
        run.go(0.4, 0.4 if free else 0.0, 0.0 if free else 0.6 * side)
    if sure_at[0] is not None:                                   # and does it stay right?
        run.go(1.0, 0.0, 0.5 * side)
    run.each = None
    right = sure_at[0] is not None and worst[0] <= PLACE_M and worst[1] <= PLACE_DEG
    return {"result": "not sure" if sure_at[0] is None else "right" if right else "WRONG", "sure_after_s": sure_at[0],
            "first_look": first[0] if first else None, "worst_m": worst[0], "worst_deg": worst[1]}


def placed_try(k, geoms, name, box, setup_seed):
    rnd = random.Random(setup_seed + k)
    run = Run(geoms, free_spot(rnd, geoms, box), seed=setup_seed + k)
    run.load(name)
    assert run.live.searching(), run.live.note
    at = [round(float(v), 2) for v in run.pose()]
    return {"at": at, **tries(run, rnd)}


def anywhere(k):
    return placed_try(k, house(), "proof_house", (0, 9, 0, 6), 1000)


def moved(k):
    return placed_try(k, house(random.Random(3000 + k)), "proof_house", (0, 9, 0, 6), 2000)


def make_twins(k):
    run = Run(twins(), (2.4, 1.0, 15), seed=300)
    ok = all([run.to(*q) for q in [(2.4, 2.8), (3.0, 3.1), (2.4, 2.8), (2.4, 1.0), (6.6, 1.0), (6.6, 2.8), (7.2, 3.1), (6.6, 2.8), (6.6, 1.0),
                                   (8.0, 1.0), (1.0, 1.0)]])
    run.save("proof_twins")
    return {"finished": ok, "note": run.live.note, "end_m": run.live.error_m}


def twin(k):
    """Put into one of the two rooms, facing away from the door: first it turns inside the room, then it drives out and along the hall."""
    rnd = random.Random(4000 + k)
    x0 = (0.8, 5.0)[k % 2]
    run = Run(twins(), (x0 + rnd.uniform(1.3, 2.0), rnd.uniform(2.9, 3.1), 90 + rnd.uniform(-40, 40)), seed=400 + k)
    run.load("proof_twins")
    states, wrong, sure = [], [], [None]

    def each(f):
        states.append(f.state)
        if f.state not in ("search", "lost"):
            sure[0] = sure[0] or ([round(float(v), 2) for v in run.pose()], round(run.r.t_ms / 1000, 1))
            if run.live.error_m > PLACE_M or math.degrees(run.live.error_rad) > PLACE_DEG:
                wrong.append(run.live.error_m)
    run.each = each
    run.go(6.0, 0.0, 0.6 * rnd.choice((-1, 1)))
    inside = set(states)
    run.to(x0 + 1.6, 2.9)
    run.to(x0 + 1.6, 1.0)
    run.to(x0 + 1.6 + (1.0 if k % 4 < 2 else -1.0), 1.0)
    run.to(8.0 if k % 4 < 2 else 1.2, 1.0)
    return {"room": k % 2, "in_the_room": sorted(inside), "sure_at": sure[0], "worst_wrong_m": max(wrong, default=0.0),
            "result": "WRONG" if wrong else "right" if sure[0] else "not sure"}


def along(k):
    """Up and down a plain corridor of 30 m; tries 3 to 5 start in its middle, so that they stay within 20 m of the start."""
    x0 = 1.0 if k < 3 else 15.0
    run = Run(corridor(), (x0, 0.0, (0, 25, -40)[k % 3]), seed=500 + k)
    errs = []
    run.each = lambda f: errs.append((run.live.error_m, f.state, math.degrees(run.live.error_rad)))
    ok = run.to(28.8, 0.0, limit_s=110) and run.to(1.0, 0.0, limit_s=110) and run.to(x0, 0.0, limit_s=60)
    run.go(0.5)
    sure = [e for e in errs if e[1] in ("ok", "first")]
    s = [e[1] for e in errs]
    return {"finished": ok, "end_m": errs[-1][0], "end_deg": errs[-1][2], "max_m": max(e[0] for e in errs), "max_m_while_sure": max(e[0] for e in sure),
            "states": {a: s.count(a) for a in sorted(set(s))}}


def over_ramp(k):
    """Round the room, up the ramp (12 or 20 deg) onto the platform and back down. k odd: a control that also draws while tilted."""
    level, deg = M.LEVEL_RAD, (12.0, 20.0)[k // 2 % 2]
    if k % 2:
        M.LEVEL_RAD = math.radians(90)
    run = Run(ramp_room(deg), (1.2, 2.5, 0), seed=600 + k // 2, setup="slope")
    errs, tilts = [], []
    run.each = lambda f: (errs.append((run.live.error_m, f.state)), tilts.append(math.degrees(V.tilt(run.r.d, run.r.r.body))))
    ok = [run.to(1.2, 1.0, 0.25), run.to(1.2, 2.5, 0.25), run.to(5.3, 2.5, 0.25), run.to(1.4, 2.5, 0.25, back=True)]
    run.go(0.5)
    M.LEVEL_RAD = level
    m = run.live.mapper
    cells = np.argwhere(m.walls()) * M.CELL_M - m.half
    world = np.array([M.compose(run.live.start, np.array([*c, 0.0]))[:2] for c in cells]) + run.off
    beam = LD.MOUNT[2]
    foot = RAMP_X + beam / math.tan(math.radians(deg))      # where the ramp reaches the beam's height
    real = [(g[1][0] - g[2][0], g[1][0] + g[2][0], g[1][1] - g[2][1], g[1][1] + g[2][1]) for g in run.geoms if g[0] not in ("ramp", "ceiling")]
    real.append((foot, RAMP_X + RAMP_L * math.cos(math.radians(deg)), 1.7, 3.3))
    gap = np.min([np.hypot(np.maximum(np.maximum(a - world[:, 0], world[:, 0] - b), 0), np.maximum(np.maximum(c - world[:, 1], world[:, 1] - d), 0))
                  for a, b, c, d in real], 0)
    sure = [e[0] for e in errs if e[1] in ("ok", "first")]
    return {"control": bool(k % 2), "ramp_deg": deg, "max_m_while_sure": max(sure), "finished": ok, "max_tilt_deg": max(tilts), "end_m": errs[-1][0], "max_m": max(e[0] for e in errs),
            "wall_squares": len(gap), "false_wall_squares": int((gap > 0.15).sum()),
            "states": {a: [e[1] for e in errs].count(a) for a in sorted({e[1] for e in errs})}, "robot_said": run.log[:6]}


CASES = {"drive": drive, "anywhere": anywhere, "moved": moved, "make_twins": make_twins, "twin": twin, "corridor": along, "ramp": over_ramp}


def plain(v):
    if isinstance(v, dict):
        return {str(a): plain(b) for a, b in v.items()}
    if isinstance(v, (list, tuple, set)):
        return [plain(a) for a in v]
    return round(float(v), 4) if isinstance(v, (float, np.floating)) else int(v) if isinstance(v, np.integer) else v


def main(case, first, count):
    OUT.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    for k in range(first, first + count):
        if time.time() - t0 > REAL_S:
            print(case, "stopped before try", k, flush=True)
            break
        try:
            res = plain({"try": k, **CASES[case](k)})
        except Exception as e:                                   # a crash is a result too
            res = {"try": k, "result": "CRASH", "error": f"{type(e).__name__}: {e}"}
        (OUT / f"{case}_{k:02d}.json").write_text(json.dumps(res, indent=1) + "\n", encoding="utf-8", newline="\n")
        print(case, json.dumps(res), flush=True)


def report():
    """All tries in one file (sim/out/e6_map_proof.json) and the pass limits of PLAN.md against them."""
    tries_ = {}
    for f in sorted(OUT.glob("*.json")):
        tries_.setdefault(f.stem.rsplit("_", 1)[0], []).append(json.loads(f.read_text(encoding="utf-8")))
    for r in sum(tries_.values(), []):
        if "states" in r:
            r["states"] = dict(sorted(r["states"].items()))
    rows = judge(tries_)
    RESULT.write_text(json.dumps({"rows": rows, "tries": tries_}, indent=0) + "\n", encoding="utf-8", newline="\n")
    for name, (ok, what) in rows.items():
        print("PASS" if ok else "FAIL", name, what)


def judge(t):
    """{case: (passed, in numbers)}"""
    d, c = t["drive"], t["corridor"]
    ramps = [r for r in t["ramp"] if not r["control"]]

    def count(case):
        return {k: sum(r["result"] == k for r in t[case]) for k in ("right", "not sure", "WRONG")}

    def top(rows, key):
        return max(r[key] for r in rows)
    n = {k: count(k) for k in ("anywhere", "moved", "twin")}
    alive = [r for r in c if r.get("result") != "CRASH"]
    return {
        "drive": (len(d) >= 5 and all(r["finished"] and r["path_m"] >= 20 for r in d) and top(d, "end_m") <= END_M and top(d, "end_deg") <= END_DEG
                  and top(d, "max_m") <= WAY_M, {"tries": len(d), "path_m": min(r["path_m"] for r in d), "end_m": top(d, "end_m"),
                                                 "end_deg": top(d, "end_deg"), "max_m": top(d, "max_m"), "wheels_only_end_m": top(d, "wheels_end_m")}),
        "anywhere": (len(t["anywhere"]) >= 50 and n["anywhere"]["WRONG"] == 0, n["anywhere"]),
        "twin": (n["twin"]["WRONG"] == 0 and all(r["in_the_room"] == ["search"] for r in t["twin"]), n["twin"]),
        "corridor": (len(alive) == len(c) and all(r["finished"] and r["max_m_while_sure"] <= WAY_M for r in c),
                     {"tries": len(c), "crashes": len(c) - len(alive), "max_m_while_sure": top(alive, "max_m_while_sure"), "end_m": top(alive, "end_m")}),
        "moved": (n["moved"]["WRONG"] == 0, n["moved"]),
        "ramp": (all(all(r["finished"]) and r["false_wall_squares"] == 0 for r in ramps),
                 {"tries": len(ramps), "false_wall_squares": sum(r["false_wall_squares"] for r in ramps), "max_tilt_deg": top(ramps, "max_tilt_deg"),
                  "end_m": top(ramps, "end_m")}),
    }


if __name__ == "__main__":
    report() if sys.argv[1] == "report" else main(sys.argv[1], int(sys.argv[2]), int(sys.argv[3]))
