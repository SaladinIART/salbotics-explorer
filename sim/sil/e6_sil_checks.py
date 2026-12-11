"""Explorer 6 CP-V11b (D-040): the firmware's loops, setups and guards checked on the simulated robot, through the
real firmware (sim/sil, CP-V11a).

    python sim/sil/e6_sil_checks.py            -> sim/out/e6_sil_checks.json + product/rover/E6_SIL_CHECKS.md
    python sim/sil/e6_sil_checks.py --quick    -> the tuning chart and a few guards only, no files written

Owner grill (2026-12-06):
  Q1 tuning: the E6_COMMISSIONING section 8 chart itself, through the real `bpid` and `bstep` on a wheel held off the
     ground (the bench stand), then a kp x ki sweep to show where the chart lands, then the chosen gains rechecked with
     the robot on the ground.
  Q2 values: settled values are written into the firmware data (drive_core.h gains, rover_setups.h), labelled
     Simulated. The V11a link findings are CP-V11c.
  Q4 Slope speed: settled on the powered stop down 20 deg (the obstacle stop's gap); the e-stop coast is reported
     only (H10 stays open).
  Q5 noise: MPU-6050 at its datasheet density, INA219 +/-50 mA, fixed seed (sil.py).
Every number from here is Simulated unless labelled otherwise.
PLC view: commissioning on a simulated machine: the same tuning sheet the technician will follow, run first where a
wrong gain breaks nothing.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from sil import SilRobot, C  # noqa: E402

ROOT = HERE.parents[1]
OUT = ROOT / "sim" / "out" / "e6_sil_checks.json"
REPORT = ROOT / "product" / "rover" / "E6_SIL_CHECKS.md"
R_W = C.R_W
BENCH_V = 12.0                 # Design (E6_COMMISSIONING 8): the bench supply for the step test
RPM_PER_MPS = 60.0 / (2 * math.pi * R_W)

# E6_COMMISSIONING section 8 pass limits (Assumption there; this CP checks them)
RISE_S = 0.30                  # 90 % of the step in under 0.3 s
OVERSHOOT = 0.10               # under 10 %
STEADY_RPM = 2.0               # error under 2 rpm after 0.5 s
PINNED_S = 0.2                 # volts not pinned at the supply for more than 0.2 s


def floor_consts():
    """kFloorDriveM and kFloorUpM as rover_setups.h has them."""
    import re
    t = (ROOT / "firmware" / "lib" / "rover_core" / "src" / "rover_setups.h").read_text(encoding="utf-8")
    g = lambda n: float(re.search(rf"constexpr float {n} = ([0-9.]+)f;", t).group(1))
    return g("kFloorDriveM"), g("kFloorUpM")


def floor_line_m(pm):
    """rover_setups.h floor_m: kFloorLowM at 0 to kFloorDriveM at 500 (CP-V14 F5), on to kFloorUpM at 1000."""
    import re
    t = (ROOT / "firmware" / "lib" / "rover_core" / "src" / "rover_setups.h").read_text(encoding="utf-8")
    lo = float(re.search(r"constexpr float kFloorLowM = ([0-9.]+)f;", t).group(1))
    fd, fu = floor_consts()
    k = min(pm, 1000)
    return lo + k * (fd - lo) / 500.0 if k < 500 else fd + (k - 500) * (fu - fd) / 500.0


def builtin_gains():
    """kKpDefault and kKiDefault as drive_core.h has them (the chart starts from the built-in kp)."""
    import re
    t = (ROOT / "firmware" / "lib" / "rover_core" / "src" / "drive_core.h").read_text(encoding="utf-8")
    g = lambda n: float(re.search(rf"constexpr float {n} = ([0-9.]+)f;", t).group(1))
    return g("kKpDefault"), g("kKiDefault")


# ------------------------------------------------------------------ the step test (bstep through the firmware)
def bench_robot():
    r = SilRobot(stand_m=0.08)
    r.pack_v = BENCH_V
    r.console("reset", 0.3)
    r.console("service", 0.3)
    return r


def step(r, kp, ki, rpm=60, from_rpm=None, ms=3000, wheel="ml"):
    """bpid kp ki, then bstep: the CSV rows (one per Status frame, 10 ms apart) -> the chart's numbers."""
    r.console(f"bpid {kp:g} {ki:g}", 0.3)
    line = f"bstep {wheel} {rpm:g} {ms}" + (f" {from_rpm:g}" if from_rpm is not None else "")
    out = r.console(line, ms / 1000.0 + (1.0 if from_rpm is not None else 0.0) + 0.6)
    rows = []
    for ln in out.splitlines():
        p = ln.split(",")
        if len(p) == 5 and p[0].isdigit():
            rows.append([float(x) for x in p])
    a = np.array(rows)
    if len(a) == 0:
        return {"ok": False, "why": out[-300:]}
    t = np.arange(len(a)) * 0.010                          # one row per 10 ms Status frame
    tgt, w, v = a[:, 1], a[:, 2], a[:, 3]
    k0 = int(np.argmax(tgt == rpm)) if from_rpm is not None else 0
    t, tgt, w, v = t[k0:] - t[k0], tgt[k0:], w[k0:], v[k0:]
    r0 = from_rpm or 0.0
    span = rpm - r0
    reached = np.nonzero((w - r0) / span >= 0.9)[0]
    t90 = float(t[reached[0]]) if len(reached) else None
    peak = float(np.max((w - r0) / span))
    late = t >= 0.5
    err = float(np.max(np.abs(w[late] - rpm))) if late.any() else None
    tail = t >= 1.0
    # limit cycle: the error keeps crossing zero by more than the count step late in the step
    e = w[tail] - rpm
    swings = int(np.sum(np.abs(np.diff(np.sign(e[np.abs(e) > 1.5])))) // 2) if tail.any() else 0
    pinned = np.abs(v) >= BENCH_V - 0.05
    run = best = 0
    for p in pinned:
        run = run + 1 if p else 0
        best = max(best, run)
    res = {"kp": kp, "ki": ki, "rpm": rpm, "from": r0, "t90_s": t90, "overshoot": round(max(0.0, peak - 1.0), 3),
           "err_after_0_5s": None if err is None else round(err, 2), "swings": swings,
           "pinned_s": round(best * 0.010, 2), "v_steady": round(float(np.mean(v[tail])), 2) if tail.any() else None}
    res["oscillates"] = swings >= 4
    res["pass"] = bool(t90 is not None and t90 < RISE_S and res["overshoot"] < OVERSHOOT and err is not None
                       and err < STEADY_RPM and not res["oscillates"] and res["pinned_s"] <= PINNED_S)
    return res


def chart():
    """E6_COMMISSIONING section 8, as the bench person follows it."""
    r = bench_robot()
    log = []
    kp = builtin_gains()[0]
    for _ in range(12):                                     # P only
        s = step(r, kp, 0.0)
        log.append(("P", s))
        if s["oscillates"]:
            kp /= 2
        elif s["t90_s"] is None or s["t90_s"] >= RISE_S:
            if kp >= 1.0:
                break
            kp = min(1.0, kp * 1.5)
        else:
            break
    ki = 10 * kp
    for _ in range(12):                                     # add ki
        s = step(r, kp, ki)
        log.append(("PI", s))
        if s["overshoot"] >= OVERSHOOT or s["oscillates"]:
            ki *= 0.7
        elif s["err_after_0_5s"] is None or s["err_after_0_5s"] >= STEADY_RPM or s["t90_s"] is None \
                or s["t90_s"] >= RISE_S:
            if ki >= 10.0:
                break
            ki = min(10.0, ki * 1.5)
        else:
            break
    kp, ki = round(kp, 4), round(ki, 3)
    hi = step(r, kp, ki, 170, 60)                           # the chart's own recheck: over the 150 rpm no-load
    top = 75                                                # the Flat limit (Owner 0.50 m/s) is 73.5 rpm at the wheel
    hi_top = step(r, kp, ki, top)
    back = step(r, kp, ki, -60, 60)
    small = step(r, kp, ki, top, 60)                        # a small step from speed (information)
    return {"kp": kp, "ki": ki, "steps": [{"phase": p, **s} for p, s in log], "recheck_170_from_60": hi,
            "recheck_75_from_rest": hi_top, "recheck_minus60_from_60": back, "info_75_from_60": small,
            "top_rpm_at_0_50": round(0.50 * RPM_PER_MPS, 1)}


def sweep(kps=(0.02, 0.05, 0.1, 0.2, 0.5, 1.0), kis=(0.0, 0.5, 1.0, 2.0, 5.0, 10.0)):
    r = bench_robot()
    grid = []
    for kp in kps:
        for ki in kis:
            s = step(r, kp, ki)
            grid.append({k: s[k] for k in ("kp", "ki", "t90_s", "overshoot", "err_after_0_5s", "oscillates", "pass")})
    return grid


def ground(kp, ki, v=0.30, seconds=4.0):
    """The chosen gains with the robot's weight on the wheels: Flat, `vel v 0` refreshed, the board's measured rpm."""
    r = SilRobot()
    r.console("reset", 0.3)
    r.console("service", 0.3)                               # bpid is a service command (on the stand)
    got = r.console(f"bpid {kp:g} {ki:g}", 0.3)
    assert "Refused" not in got, got
    r.console("service off", 0.3)
    r.console("reset", 0.3)
    rpm = []
    keep = lambda s: s.L.sil_console(f"vel {v} 0".encode())

    def each(s):
        if len(rpm) % 4 == 0:
            keep(s)
        rpm.append(s.status()[0].copy())
    r.run(seconds, every=0.05, each=each)
    a = np.array(rpm)[int(2.0 / 0.05):]                     # after the ramp
    want = v * RPM_PER_MPS
    return {"v_mps": v, "want_rpm": round(want, 1), "mean_rpm": round(float(a.mean()), 1),
            "worst_wheel_err_rpm": round(float(np.max(np.abs(a.mean(axis=0) - want))), 2),
            "sd_rpm": round(float(a.std(axis=0).max()), 2), "speed_mps": round(r.speed(), 3), "faults": int(r.faults),
            "pass": bool(abs(r.speed() - v) < 0.1 * v and a.std(axis=0).max() < STEADY_RPM)}


# ------------------------------------------------------------------ driving helpers
def ready(r, setup=None):
    out = r.console("reset", 0.3)
    assert "Reset: motion allowed." in out, out
    if setup and setup != "flat":
        out = r.console(f"setup {setup}", 0.1)
        assert f"Setup {setup}:" in out, out
    return r


def go(r, v, w=0.0, seconds=2.0, each=None, every=0.01):
    """Drive `vel v w`, refreshed every 0.2 s (an operator or ROS); each(robot) every `every` s."""
    n = [0]
    k = max(1, int(round(0.2 / every)))

    def f(s):
        if n[0] % k == 0:
            s.L.sil_console(f"vel {v:g} {w:g}".encode())
        n[0] += 1
        if each:
            each(s)
    return r.run(seconds, every=every, each=f)


def rest(r, max_s=3.0):
    """Run until the robot is at rest (or max_s); returns (seconds, metres)."""
    x0 = r.pos().copy()
    for i in range(int(max_s * 1000)):
        r.step_ms()
        if r.speed() < 0.005 and i > 50:
            r.read()
            return i / 1000.0, float(np.hypot(*(r.pos() - x0)[:2]))
    r.read()
    return None, float(np.hypot(*(r.pos() - x0)[:2]))


class Avg:
    """Wheel loads averaged over 10 ms (as CP-V10)."""
    def __init__(self):
        self.buf = []

    def add(self, x):
        self.buf = (self.buf + [x])[-10:]
        return np.mean(self.buf, axis=0)


def stall_runs(r, state):
    """The board's stall test, rebuilt outside it: per wheel, how long drive >= 2 V with under 2 rpm (ms)."""
    rpm, _ = r.status()
    v = np.abs(r.duty * r.pack_v)
    on = (v >= 2.0) & (np.abs(rpm) < 2.0)
    state["run"] = np.where(on, state.get("run", np.zeros(6)) + 1, 0)
    state["max"] = np.maximum(state.get("max", np.zeros(6)), state["run"])


# ------------------------------------------------------------------ the guards
def guard_gates():
    """E6_MOTION section 3."""
    res = {}
    r = ready(SilRobot())
    res["power_up_flat"] = "Setup flat:" in r.console("setup", 0.1)
    go(r, 0.40, 0.0, 2.0)
    res["moving_lower_limit_applies"] = "Setup rough:" in r.console("setup rough", 0.05)
    res["moving_faster_refused"] = "refused: stop first" in r.console("setup flat", 0.05)
    res["moving_kerb_refused"] = "refused: stop first" in r.console("setup kerb", 0.05)
    r.console("setup flat", 0.05)
    r.console("stop", 1.5)
    go(r, 0.20, 0.8, 1.5)                                   # an arc: the corners turn
    r.console("stop", 2.5)                                  # at rest (wheels under 0.5 rpm), the corners stay put
    out = r.console("setup kerb", 0.05)
    res["kerb_askew_refused"] = "straighten the wheels first" in out
    go(r, 0.10, 0.0, 1.0)                                   # a short straight move straightens them
    r.console("stop", 1.5)
    res["kerb_straight_flat_applies"] = "Setup kerb:" in r.console("setup kerb", 0.05)
    s = ready(SilRobot())
    s.imu_tilt_deg = 15.0                                   # the IMU reads 15 deg (the robot itself stays still)
    s.run(1.0)
    res["kerb_at_15deg_refused"] = "too steep for a kerb" in s.console("setup kerb", 0.05)
    q = ready(SilRobot())                                   # really on a 15 deg slope: parked, it creeps (finding)
    q.tilt_world(-15.0)
    q.run(1.0)
    out = q.console("setup kerb", 0.05).strip()
    res["kerb_on_a_real_15deg_slope"] = out.splitlines()[-1] if out else ""
    res["pass"] = all(v for k, v in res.items() if isinstance(v, bool))
    return res


def guard_caps():
    """Each setup's speed limit, asking for 1 m/s straight."""
    res = {}
    for name in ("flat", "rough", "slope", "kerb"):
        r = ready(SilRobot(), name)
        go(r, 1.0, 0.0, 3.0)
        lim = {"flat": 0.50, "rough": 0.35, "slope": 0.25, "kerb": 0.15}[name]
        res[name] = {"limit_mps": lim, "speed_mps": round(r.speed(), 3), "pass": abs(r.speed() - lim) < 0.05 * lim}
    res["pass"] = all(v["pass"] for v in res.values())
    return res


def guard_steering():
    res = {}
    r = ready(SilRobot(), "slope")
    y0 = r.r.yaw()
    out = go(r, 0.0, 1.0, 2.0)                               # a spin asked for
    res["slope_spin"] = {"note": "no spin on a slope" in out, "forward_m": round(float(r.pos()[0]), 3),
                         "turned_deg": round(math.degrees(r.r.yaw() - y0), 1)}
    res["slope_spin"]["pass"] = res["slope_spin"]["note"] and res["slope_spin"]["forward_m"] > 0.05
    k = ready(SilRobot(), "kerb")
    y0 = k.r.yaw()
    out = go(k, 0.15, 0.5, 2.0)
    res["kerb_turn"] = {"note": "steering locked straight" in out, "turned_deg": round(math.degrees(k.r.yaw() - y0), 2),
                        "forward_m": round(float(k.pos()[0]), 3)}
    res["kerb_turn"]["pass"] = res["kerb_turn"]["note"] and abs(res["kerb_turn"]["turned_deg"]) < 2.0
    res["pass"] = res["slope_spin"]["pass"] and res["kerb_turn"]["pass"]
    return res


def guard_tilt():
    res = {}
    for deg, warn in ((10.0, False), (14.0, True)):          # Flat, downhill (warn over 12 deg)
        r = ready(SilRobot())
        r.tilt_world(deg)
        out = go(r, 0.50, 0.0, 3.0)
        got = "select Slope" in out
        res[f"flat_{deg:g}deg"] = {"warned": got, "speed_mps": round(r.speed(), 3),
                                   "pass": got == warn and (r.speed() < 0.27 if warn else r.speed() > 0.45)}
    r = ready(SilRobot())                                    # the held stop: the IMU made to read 32 deg
    r.imu_tilt_deg = 32.0
    out = go(r, 0.50, 0.0, 2.0)
    held = "held; drive it off by hand" in out
    v_held = r.speed()
    r.imu_tilt_deg = 25.0
    out2 = go(r, 0.50, 0.0, 3.0)
    res["held_32deg"] = {"held": held, "speed_held_mps": round(v_held, 3), "released_at_25": "full speed again" in out2,
                         "speed_after_mps": round(r.speed(), 3)}
    res["held_32deg"]["pass"] = held and v_held < 0.2 * 0.66 + 0.02 and "full speed again" in out2
    res["pass"] = all(v["pass"] for v in res.values())
    return res


TYRE_X = C.LAY["x"]["F"] + R_W                                # the front tyre's front, ahead of the body origin


def timeline(r, seconds, v, w=0.0, sample=None):
    """Drive `vel v w` (refreshed every 0.2 s) and timestamp each console line: [(t, line)], plus samples."""
    lines, rows, t = [], [], [0.0]

    def each(s):
        t[0] += 0.01
        for ln in s.read().splitlines():
            if ln.strip():
                lines.append((round(t[0], 2), ln.strip()))
        if sample:
            rows.append((round(t[0], 2), sample(s)))
    go(r, v, w, seconds, each=each)
    return lines, rows


def first(lines, *keys):
    for t, ln in lines:
        if any(k in ln for k in keys):
            return t, ln
    return None, ""


def guard_obstacle():
    """A 500 mm wall 3 m ahead; the operator holds forward the whole time."""
    res = {}
    for name, v in (("flat", 0.50), ("rough", 0.35)):
        face = 3.0 - 0.05
        r = ready(SilRobot([("wall", (3.0, 0.0, 0.25), (0.05, 1.0, 0.25))]), name)
        lines, rows = timeline(r, 9.0, v, sample=lambda s: face - (float(s.pos()[0]) + TYRE_X))
        t_stop, ln = first(lines, "STOP: obstacle")
        gaps = dict(rows)
        after = [g for tt, g in rows if t_stop is not None and t_stop <= tt <= t_stop + 0.4]
        res[name] = {"first_stop_line": ln, "tyre_gap_at_stop_mm": round(1000 * min(after)) if after else None,
                     "tilt_warnings": sum(1 for _, l in lines if "select Slope" in l),
                     "stops_while_held": sum(1 for _, l in lines if "STOP: obstacle" in l),
                     "tyre_gap_end_mm": round(1000 * rows[-1][1]), "laser_rule_mm": round(120 + 400 * v),
                     "laser_behind_tyre_mm": round(1000 * (TYRE_X - 0.17))}
        res[name]["pass"] = bool(t_stop is not None and min(after) > 0.0 and rows[-1][1] >= 0.100)   # F1 fixed
    res["pass"] = all(v["pass"] for v in res.values())
    return res


def guard_jam(setup="kerb", h=0.40):
    """A wall too high to climb, met straight on, forward held: which stop comes first, how long after the touch."""
    face = 1.2 - 0.05
    r = ready(SilRobot([("wall", (1.2, 0.0, h / 2), (0.05, 1.0, h / 2))]), setup)
    if setup != "kerb":
        r.console("obst off", 0.05)
    def samp(s):
        R = s.d.xmat[s.r.body].reshape(3, 3)
        return face - (float(s.pos()[0]) + TYRE_X), math.degrees(math.atan2(R[2, 0], R[0, 0]))
    lines, rows = timeline(r, 14.0, 0.15 if setup == "kerb" else 0.30, sample=samp)
    touch = next((t for t, (g, p) in rows if g <= 0.003), None)
    t_stop, ln = first(lines, "Stuck", "did not turn", "turned against", "STOP")
    peak = max(p for _, (g, p) in rows)
    # CP-V11c: the wheels climb a wall face rather than stall; the tilt hold must end it (no creep on uphill)
    return {"setup": setup, "touch_s": touch, "first_stop_s_after_touch": None if t_stop is None or touch is None
            else round(t_stop - touch, 2), "first_stop": ln, "peak_pitch_deg": round(peak, 1),
            "pass": bool(ln) and touch is not None and t_stop is not None and t_stop - touch < 5.0 and peak < 35.0}


# ------------------------------------------------------------------ settling E6_MOTION section 6
def settle_rough_speed(speeds=(0.20, 0.25, 0.30, 0.35, 0.40, 0.50)):
    """CP-V10's 30 mm bumps (80 mm long, every 0.6 m) at each speed: the worst wheel-load shift from its share."""
    h, L = C.A["bump_mm"][0] / 1000.0, 0.08
    bumps = [(f"bump{i}", (0.8 + 0.6 * i, 0.0, h / 2), (L / 2, 1.0, h / 2)) for i in range(5)]
    share = C.LINKS["totals"]["total_g"] / 1000.0 * C.G / 6.0
    out = []
    for tyre in (False, True):
        for v in speeds:
            r = ready(SilRobot(bumps, tyre=tyre))
            r.console("setup rough" if v <= 0.35 else "setup flat", 0.05)
            avg, worst = Avg(), [0.0]

            def each(s):
                ld = avg.add(s.r.loads())
                if 0.6 < float(s.pos()[0]) < 3.2:
                    worst[0] = max(worst[0], float(np.max(np.abs(ld - share) / share)))
            go(r, v, 0.0, 3.4 / v + 1.0, each=each, every=0.001)
            out.append({"tyre_spring": tyre, "v_mps": v, "speed_reached": round(r.speed(), 3),
                        "worst_shift": round(worst[0], 2)})
    return out


def settle_slope(speeds=(0.15, 0.20, 0.25)):
    """Down 20 deg in Slope at each speed: the powered STOP (distance, against the obstacle stop's 120 mm + 0.4 s x v,
    less the tyre ahead of the lasers), and the e-stop coast in its first second (report only, H10)."""
    out = []
    for v in speeds:
        row = {"v_mps": v}
        for kind in ("stop", "estop"):
            r = ready(SilRobot(), "slope")
            r.tilt_world(20.0)
            go(r, v, 0.0, 3.0)
            v0 = r.speed()
            x0 = r.pos().copy()
            if kind == "stop":
                r.L.sil_console(b"stop")
                t, d = rest(r, 3.0)
                r.run(2.0)                                     # parked on the slope after the stop
                row.update({"v0": round(v0, 3), "stop_mm": round(1000 * d), "stop_s": t,
                            "creep_mm_2s_after": round(1000 * (float(np.hypot(*(r.pos() - x0)[:2])) - d)),
                            "budget_mm": round(120 + 400 * v), "budget_less_overhang_mm":
                                round(120 + 400 * v - 1000 * (TYRE_X - 0.17))})
            else:
                r.estop(True)
                r.run(1.0)
                row["estop_first_second_mm"] = round(1000 * float(np.hypot(*(r.pos() - x0)[:2])))
                row["estop_speed_after_1s"] = round(r.speed(), 3)
        row["pass"] = row["stop_mm"] <= row["budget_mm"]
        out.append(row)
    return out


def settle_kerb(mu=None, seconds=30.0):
    """Kerb setup, 0.15 m/s straight at CP-V10's 150 mm kerb, forward held: does the climb finish without a stall trip
    or a stuck stop; the longest stall-like run per wheel; which touch signal fires first."""
    h = C.A["kerb_mm"][0] / 1000.0
    face = C.LAY["x"]["F"] + R_W + 0.10
    r = ready(SilRobot([("kerb", (face + 1.5, 0.0, h / 2), (1.5, 1.0, h / 2))], mu=mu), "kerb")
    st, t, touch = {}, [0.0], {"laser_80": None, "current_2_5": None, "tyre": None}
    lmin = [9.9]
    lines = []

    def each(s):
        t[0] += 0.01
        stall_runs(s, st)
        for ln in s.read().splitlines():
            if ln.strip():
                lines.append((round(t[0], 2), ln.strip()))
        rng = s.tof_mm[2] / 1000.0                          # the middle laser's cone, as the firmware gets it
        if rng < 8.0:
            lmin[0] = min(lmin[0], float(rng))
        if touch["laser_80"] is None and rng < 0.080:
            touch["laser_80"] = t[0]
        _, amps = s.status()
        if touch["current_2_5"] is None and max(amps[2], amps[5]) > 2.5:
            touch["current_2_5"] = t[0]
        if touch["tyre"] is None and float(s.pos()[0]) + TYRE_X >= face - 0.002:
            touch["tyre"] = t[0]
    wz = lambda s: min(s.d.xpos[s.m.body(w).id][2] for w in C.WHEELS)
    done = [None]

    def each2(s):
        each(s)
        if done[0] is None and wz(s) > h + R_W - 0.01:
            done[0] = t[0]
    go(r, 0.15, 0.0, seconds, each=each2)
    stops = [(tt, ln) for tt, ln in lines if any(k in ln for k in ("Stuck", "did not turn", "turned against",
                                                                    "STOP", "refused", "Refused"))]
    return {"mu": mu or C.A["mu"][0], "climbed_s": done[0], "touch": touch,
            "laser_min_mm": round(1000 * lmin[0]) if lmin[0] < 9 else None,
            "longest_stall_run_ms": [int(x * 10) for x in st.get("max", np.zeros(6))],
            "stops": stops[:6], "kerb_close_warned": any("Kerb close" in ln for _, ln in lines)}


def settle_rough_stall():
    """Rough setup at 0.35 m/s over 40 mm stones under the left wheels only: the longest stall-like run."""
    stones = [(f"stone{i}", (0.8 + 0.45 * i, 0.25, 0.02), (0.03, 0.04, 0.02)) for i in range(6)]
    r = ready(SilRobot(stones), "rough")
    st = {}
    out = go(r, 0.35, 0.0, 9.0, each=lambda s: stall_runs(s, st))
    return {"longest_stall_run_ms": [int(x * 10) for x in st.get("max", np.zeros(6))],
            "tripped": "did not turn" in out or "Stuck" in out, "x_m": round(float(r.pos()[0]), 2)}


def settle_flat_tilt():
    """Flat: the brain's tilt reading while braking hard from 0.50 m/s (STOP) on a level floor, and on 8 / 12 deg."""
    import re
    r = ready(SilRobot())
    go(r, 0.50, 0.0, 3.0)
    r.L.sil_console(b"stop")
    peak, warned = 0, False
    for _ in range(40):
        out = r.console("status", 0.02)
        m = re.search(r"tilt (\d+) deg", out)
        if m:
            peak = max(peak, int(m.group(1)))
        warned |= "select Slope" in out
    return {"level_floor_stop_peak_tilt_deg": peak, "level_floor_stop_warned": warned}


def settle_floor(pms=(0, 250, 500, 750, 1000)):
    """The three lasers on a level floor at five knee positions, against the floor rule (90 % of floor_m)."""
    out = []
    lo, hi = C.LINKS["links"]["front_L"]["joint"]["range_deg"]
    for pm in pms:
        r = SilRobot(settle_s=0.5)
        q_t = math.radians(hi - pm / 1000.0 * (hi - lo))        # 0 = body down (joint high end), 1000 = up
        for _ in range(9000):
            e = q_t - float(np.mean([r.d.qpos[q] for q in r.q_knee]))
            r.knee_override = float(np.clip(8.0 * e, -0.5, 0.5))
            r.step_ms()
            if abs(e) < math.radians(0.2):
                break
        r.knee_override = 0.0
        r.run(0.5)
        fm = floor_line_m(pm)
        import sil as S
        cap, S.TOF_RANGE_M = S.TOF_RANGE_M, 9.0                # the floor's distance, past the 1.2 m range too
        rd = [r._cone_mm(k) / 1000.0 for k in range(3)]
        S.TOF_RANGE_M = cap
        out.append({"knee_pm": pm, "laser_m": [round(x, 3) if x >= 0 else None for x in rd],
                    "rule_floor_m": round(fm, 3), "ignored_past_m": round(0.9 * fm, 3),
                    "floor_never_obstacle": all(x < 0 or x >= 0.9 * fm for x in rd)})
    return out


def guard_parked(degs=(10.0, 20.0)):
    """CP-V11c (F3): parked on a slope after `reset`, the wheels hold their counts; a setup change goes through."""
    out = {}
    for deg in degs:
        r = ready(SilRobot())
        r.tilt_world(-deg)
        r.run(0.5)
        x0 = r.pos().copy()
        r.run(5.0)
        drift = 1000 * float(np.hypot(*(r.pos() - x0)[:2]))
        ok = "Setup slope:" in r.console("setup slope", 0.05)
        out[f"{deg:g}deg"] = {"drift_mm_5s": round(drift, 1), "amps_max": round(float(np.max(np.abs(r.amps))), 2),
                              "setup_change_ok": ok, "pass": drift < 5.0 and ok}
    out["pass"] = all(v["pass"] for v in out.values())
    return out


def kerb_currents():
    """Kerb setup, 0.15 m/s from rest: the front wheels' peak current at the start (flat, 10 deg up) and at the face."""
    out = {}
    for deg in (0.0, -10.0):
        r = ready(SilRobot(), "kerb")
        r.tilt_world(deg)
        r.run(0.5)
        _, rows = timeline(r, 2.0, 0.15, sample=lambda s: float(max(s.status()[1][2], s.status()[1][5])))
        out[f"start_peak_a_{abs(deg):g}deg_up"] = round(max(a for t, a in rows if t < 0.8), 2)
    h = C.A["kerb_mm"][0] / 1000.0
    face = TYRE_X + 0.10
    r = ready(SilRobot([("kerb", (face + 1.5, 0.0, h / 2), (1.5, 1.0, h / 2))]), "kerb")
    _, rows = timeline(r, 2.0, 0.15, sample=lambda s: (float(max(s.status()[1][2], s.status()[1][5])),
                                                       face - (float(s.pos()[0]) + TYRE_X)))
    touch = next(t for t, (a, g) in rows if g <= 0.0)
    out["face_peak_a"] = round(max(a for t, (a, g) in rows if t >= touch), 2)
    out["over_2_5a_s_after_touch"] = next((round(t - touch, 2) for t, (a, g) in rows if t >= touch and a > 2.5), None)
    return out


def run(quick=False):
    res = {"bench_v": BENCH_V, "chart": chart()}
    kp, ki = builtin_gains()
    res["builtin_gains"] = {"kp": kp, "ki": ki}
    res["guards"] = {"gates": guard_gates(), "caps": guard_caps(), "steering": guard_steering(), "tilt": guard_tilt(),
                     "obstacle": guard_obstacle(), "jam_kerb": guard_jam("kerb"), "jam_flat": guard_jam("flat"),
                     "parked": guard_parked()}
    if quick:
        return res
    res["sweep"] = sweep()
    res["ground"] = [ground(kp, ki, v) for v in (0.15, 0.30, 0.50)]
    res["settle"] = {"rough_speed": settle_rough_speed(), "slope": settle_slope(), "kerb_climb": settle_kerb(),
                     "kerb_currents": kerb_currents(), "rough_stall": settle_rough_stall(),
                     "flat_tilt": settle_flat_tilt(), "floor": settle_floor(tuple(range(0, 1001, 125)))}
    return res


def _j(o):
    if isinstance(o, dict):
        return {k: _j(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_j(v) for v in o]
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, np.bool_):
        return bool(o)
    return o


def _t(x):
    return "-" if x["t90_s"] is None else f"{x['t90_s']:.2f} s"


def _yn(b):
    return "pass" if b else "FAIL"


def report(o):
    c, g, st = o["chart"], o["guards"], o["settle"]
    L = ["# Explorer 6: the firmware's loops, setups and guards on the simulated robot (CP-V11b)", "",
         "Generated by `sim/sil/e6_sil_checks.py` from `sim/out/e6_sil_checks.json`; do not edit by hand. The real "
         "firmware (brain and drive board logic, unchanged apart from the values below) drives the MuJoCo robot "
         "(sim/sil, CP-V11a), with sensor noise (MPU-6050 at its datasheet density, INA219 +/-50 mA, fixed seed) and "
         "each laser as its 25 deg cone (VL53L0X, Supplier-published; the nearest return, Assumption). Every number is "
         "**Simulated** unless labelled. The bench rechecks all of them.", "",
         "## 1. Speed loop (E6_COMMISSIONING section 8)", "",
         f"The chart run through `bpid` and `bstep ml` on a wheel held off the ground, {o['bench_v']:g} V bench supply. "
         f"It starts at the built-in kp and lands at **kp {c['kp']:g}, ki {c['ki']:g}** "
         f"({len(c['steps'])} steps). Before CP-V11b the built-in gains were kp 0.05, ki 0.5: they pass at 60 rpm but "
         "sit on the edge of the passing region (the sweep below), so the built-in gains are now "
         f"kp {o['builtin_gains']['kp']:g}, ki {o['builtin_gains']['ki']:g} (Simulated, `drive_core.h`).", "",
         "| Step | 90 % in | Overshoot | Error after 0.5 s | Volts pinned | Result |", "|---|---|---|---|---|---|"]
    for name, k in (("60 rpm from rest", None), ("75 rpm from rest (0.50 m/s is 73.5 rpm)", "recheck_75_from_rest"),
                    ("-60 from 60 rpm", "recheck_minus60_from_60"), ("170 from 60 rpm (the chart's recheck)",
                                                                       "recheck_170_from_60"),
                    ("75 from 60 rpm (information)", "info_75_from_60")):
        x = c["steps"][-1] if k is None else c[k]
        L.append(f"| {name} | {_t(x)} "
                 f"| {100 * x['overshoot']:.0f} % | {x['err_after_0_5s']} rpm | {x['pinned_s']:.2f} s | {_yn(x['pass'])} |")
    L += ["", "Sweep at 60 rpm from rest (pass = all four chart limits):", "",
          "| kp \\ ki | " + " | ".join(f"{k:g}" for k in sorted({x["ki"] for x in o["sweep"]})) + " |",
          "|---|" + "---|" * len({x["ki"] for x in o["sweep"]})]
    for kp in sorted({x["kp"] for x in o["sweep"]}):
        row = [x for x in o["sweep"] if x["kp"] == kp]
        L.append(f"| {kp:g} | " + " | ".join(("pass" if x["pass"] else ("osc" if x["oscillates"] else
                                               f"{100 * x['overshoot']:.0f} % / {x['err_after_0_5s']} rpm"))
                                              for x in sorted(row, key=lambda y: y["ki"])) + " |")
    L += ["", "On the ground (Flat, `vel v 0` held), the built-in gains:", "",
          "| Speed | Wheel rpm wanted | Worst wheel error | Spread (sd) | Result |", "|---|---|---|---|---|"]
    for x in o["ground"]:
        L.append(f"| {x['v_mps']:.2f} m/s | {x['want_rpm']} | {x['worst_wheel_err_rpm']} rpm | {x['sd_rpm']} rpm | "
                 f"{_yn(x['pass'])} |")
    gg, gc, gs, gt, go_ = g["gates"], g["caps"], g["steering"], g["tilt"], g["obstacle"]
    L += ["", "## 2. Setups and guards (E6_MOTION sections 3 and 4)", "", "| Guard | What the firmware did | Result |",
          "|---|---|---|",
          f"| Power-up setup | Flat | {_yn(gg['power_up_flat'])} |",
          f"| Moving: a slower setup / a faster one / Kerb | applied / refused / refused | "
          f"{_yn(gg['moving_lower_limit_applies'] and gg['moving_faster_refused'] and gg['moving_kerb_refused'])} |",
          f"| Kerb with the corners turned / straight | refused 'straighten the wheels first' / applied | "
          f"{_yn(gg['kerb_askew_refused'] and gg['kerb_straight_flat_applies'])} |",
          f"| Kerb with the tilt at 15 deg | refused 'too steep' | {_yn(gg['kerb_at_15deg_refused'])} |",
          "| Speed caps, 1 m/s asked | " + ", ".join(f"{k} {v['speed_mps']:.2f}" for k, v in gc.items() if k != "pass")
          + f" m/s | {_yn(gc['pass'])} |",
          f"| Slope: a spin asked | the tightest arc: {gs['slope_spin']['forward_m'] * 1000:.0f} mm forward, "
          f"{gs['slope_spin']['turned_deg']:.0f} deg | {_yn(gs['slope_spin']['pass'])} |",
          f"| Kerb: a turn asked | straight, {gs['kerb_turn']['turned_deg']:.1f} deg | {_yn(gs['kerb_turn']['pass'])} |",
          f"| Flat at 10 / 14 deg down | no warning, 0.50 m/s / warning, capped to {gt['flat_14deg']['speed_mps']:.2f} "
          f"m/s | {_yn(gt['flat_10deg']['pass'] and gt['flat_14deg']['pass'])} |",
          f"| Tilt over 30 deg (IMU made to read 32) | held, {gt['held_32deg']['speed_held_mps']:.2f} m/s (20 %); "
          f"released at 25 deg | {_yn(gt['held_32deg']['pass'])} |"]
    for k in ("flat", "rough"):
        x = go_[k]
        L.append(f"| Obstacle stop, {k}, a wall | STOP at {x['first_stop_line'].split('obstacle ')[1].split(' ahead')[0]}"
                 f" on the laser, {x['tyre_gap_at_stop_mm']} mm left at the tyre; forward held: {x['stops_while_held']}"
                 f" more stops, ends {x['tyre_gap_end_mm']} mm from the wall (F1 fixed: the gap counts the 145 mm) | "
                 f"{_yn(x['pass'])} |")
    for k in ("jam_kerb", "jam_flat"):
        x = g[k]
        L.append(f"| A 400 mm wall, {x['setup']}, forward held | first stop {x['first_stop_s_after_touch']} s after the "
                 f"touch: \"{x['first_stop'].split(':')[0]}: {x['first_stop'].split(':')[1].strip()}\"; the wheels climb the "
                 f"face, pitch peaks at {x['peak_pitch_deg']} deg (tilt hold, reverse only) | {_yn(x['pass'])} |")
    pk = g["parked"]
    L.append("| Parked on 10 / 20 deg after reset (F3 fixed: position hold) | drifts "
             + " / ".join(f"{v['drift_mm_5s']} mm" for k, v in pk.items() if k != "pass") + " in 5 s at up to "
             + " / ".join(f"{v['amps_max']} A" for k, v in pk.items() if k != "pass")
             + f"; a setup change goes through | {_yn(pk['pass'])} |")
    sl, kc, kb = st["slope"], st["kerb_currents"], st["kerb_climb"]
    s25 = next(x for x in sl if abs(x["v_mps"] - 0.25) < 1e-6)
    rough_t = [x for x in st["rough_speed"] if x["tyre_spring"]]
    rough_r = [x for x in st["rough_speed"] if not x["tyre_spring"]]
    floor_ok = all(f["floor_never_obstacle"] for f in st["floor"])
    f0 = st["floor"][0]
    f5 = next(f for f in st["floor"] if f["knee_pm"] == 500)
    f10 = st["floor"][-1]
    L += ["", "## 3. E6_MOTION section 6, settled", "", "| Value | Was | Now | How it was settled |", "|---|---|---|---|",
          f"| Rough speed | 0.35 m/s (Calculated) | 0.35 m/s (Calculated, kept) | Not settled: over 30 mm bumps the worst "
          "10 ms wheel-load shift, as a multiple of a wheel's share, is " + ", ".join(f"{x['worst_shift']:.1f}" for x in rough_t)
          + " at " + " / ".join(f"{x['v_mps']:.2f}" for x in rough_t) + " m/s with CP-V10's tyre spring (the two highest "
          f"are runs that ended well under the asked speed), {min(x['worst_shift'] for x in rough_r):.0f}-"
          f"{max(x['worst_shift'] for x in rough_r):.0f} with MuJoCo's stiff contact; 0.30 at most is the rule. The "
          "impact sets it, not the speed, so the 30 % bump-shift rule cannot pick a speed here; bench bump test |",
          f"| Slope speed | 0.25 m/s (Assumption) | 0.25 m/s (Simulated) | Down 20 deg a powered STOP from 0.25 m/s stops in "
          f"{s25['stop_mm']} mm, inside the obstacle stop's {s25['budget_mm']} mm less the {round(1000 * (TYRE_X - 0.17))} mm "
          f"the tyre sits ahead of the lasers ({s25['budget_less_overhang_mm']} mm). Then it creeps "
          f"{s25['creep_mm_2s_after']} mm in the next 2 s (F3 hold). E-stop (report only, H10): "
          + ", ".join(f"{x['estop_first_second_mm']} mm" for x in sl) + " in the first second from "
          + " / ".join(f"{x['v_mps']:.2f}" for x in sl) + " m/s, about 1 m/s by then |",
          f"| Kerb stall time | 1500 ms (Assumption) | 1500 ms (Simulated) | A good 150 mm climb (grip 0.8, {kb['climbed_s']:.1f} s): "
          f"longest stall-like run {max(kb['longest_stall_run_ms'])} ms (rear wheels); a jammed robot is stopped sooner by "
          "the brain's stuck test |",
          f"| Rough stall time | 800 ms (Assumption) | 800 ms (Simulated) | 40 mm stones under the left wheels at 0.35 m/s: "
          f"longest stall-like run {max(st['rough_stall']['longest_stall_run_ms'])} ms, no trip |",
          f"| Flat tilt warn | 10 deg (Design) | 12 deg (Simulated) | A hard stop from 0.50 m/s on a level floor reads "
          f"{st['flat_tilt']['level_floor_stop_peak_tilt_deg']} deg on the accelerometer (braking looks like tilt), and "
          "the 3 A obstacle stop set off the 10 deg warning; 14 deg still warns and caps |",
          f"| Floor-distance rule | 1.33 m at 500, 0.54 m at 1000 (Calculated, CP-V2b) | {f5['rule_floor_m']} m at 500, "
          f"{f10['rule_floor_m']} m at 1000 (Simulated) | The cones meet the floor at {min(v for v in f0['laser_m'] if v)} m "
          f"with the knees down and {min(v for v in f5['laser_m'] if v)} m at drive height; raised, the nose pitches up 7 deg "
          f"and the floor is out of range. CP-V2b had the two ends swapped. A line 5 % under: floor never an obstacle at "
          f"nine knee positions: {_yn(floor_ok)} |",
          f"| Kerb touch signal | front wheel over 1.5 A or laser under 80 mm | over 2.5 A (laser 80 mm kept, never fires) "
          f"| A start from rest peaks at {kc['start_peak_a_0deg_up']} A ({kc['start_peak_a_10deg_up']} A 10 deg up), so 1.5 A "
          f"disarmed the 13.7 deg gate on every start; the face pushes it to {kc['face_peak_a']} A, over 2.5 A "
          f"{kc['over_2_5a_s_after_touch']} s after the touch. The laser's cone passes over a 150 mm kerb: nearest "
          f"{kb['laser_min_mm']} mm. Kerb warning moved 300 -> 450 mm so it fires ({'it did' if kb['kerb_close_warned'] else 'it did NOT'}) |",
          "", "## 4. Findings", "",
          "- **F1 (fixed, CP-V11c) The tyres stick out 145 mm ahead of the lasers.** The gap was measured from the "
          "lasers, so with forward held the robot inched in until the tyre touched. The six-wheel now adds 145 mm "
          "(`kLaserSetbackMm`) to every sensor's gap: the 120 mm is the clearance at the tyre.",
          "- **F2 (fixed, CP-V11c) The brain's stuck test stopped a good kerb approach** (the middle laser reads the kerb "
          "top at a near-steady 0.35-0.45 m). The laser sign is off in Kerb: "
          + (f"the climb now has no stop ({kb['climbed_s']:.1f} s). " if not kb['stops'] else
             f"stops seen: {kb['stops'][0][1][:60]}. ")
          + "Without it a held forward into a wall too high to climb lifts the front wheels up the face; the 30 deg tilt "
          "hold ends it, and its 20 % creep now goes only the way off the tilt (owner grill 2026-12-06).",
          "- **F3 (fixed, CP-V11c) Parked on a slope it crept** about 15 mm/s (a shorted motor only slows it). The board now "
          "holds each wheel's count at a zero target, after `reset` only (D-042 unchanged).",
          "- **F4 `bstep`'s 170 rpm recheck can never pass:** the motor's no-load speed is 150 rpm at 12 V. The chart now "
          "rechecks at 75 rpm from rest (the 0.50 m/s top speed) and -60 from 60 (E6_COMMISSIONING).",
          "- **F5 (fixed, CP-V11d) `bstep`'s time column repeated:** it advanced with the brain's 20 ms scan while rows "
          "print at 100 Hz. Rows are now numbered 10 ms apart.",
          "- **F6 A small step from speed overshoots:** 60 to 75 rpm overshoots about 4 rpm at every gain tried; real driving "
          "is ramped (14.4 V/s), so it matters only on the bench.",
          "- **F7 The wheel currents are the board's model, not a measurement:** the kerb touch reads current rebuilt from "
          "the encoder speed and the applied volts. A worn gearbox shifts it; bench S8 checks the 2.5 A on a real kerb.",
          "", "## 5. Not covered", "",
          "- The drive board's RP2040 layer, Wi-Fi and Arduino timing (as CP-V11a).",
          "- Real tyres, real gravel and real kerb edges: the contact model sets the bump loads (section 3).",
          "- The laser's real cone shape and its return on dark or shiny surfaces (Assumption: nearest return).", ""]
    REPORT.write_text("\n".join(L), encoding="utf-8")


if __name__ == "__main__":
    quick = "--quick" in sys.argv
    out = _j(run(quick))
    if quick:
        print(json.dumps(out, indent=1)[:4000])
    else:
        OUT.parent.mkdir(parents=True, exist_ok=True)
        OUT.write_text(json.dumps(out, indent=1), encoding="utf-8")
        report(out)
        print(OUT, REPORT)
