"""D-026 off-road pack, CP-O1 of product/rover/PLAN.md: a pivoting front axle and 100 mm tyres for campus ground.

    python sim/offroad_check.py   -> sim/out/offroad_check.json and a printed summary

What it answers:
1. Mass and centre of mass with the pack (100 mm tyres, the pivot beam, the deck cover).
2. Can it climb a 40 mm kerb with all four wheels driving, front and rear wheels in turn (a static 2D model)?
3. The torque each wheel needs for the kerb, a 20 deg grass slope and a point turn; which JGA25-370 gearbox does it.
4. How far it can lean before it rolls over: with the pivoting axle it stands on a triangle (the two rear wheels
   and the front pivot, like a farm tractor), not on a rectangle; the tilt warning and stop angles.
5. Ground clearance and how far each front wheel moves up and down when the axle swings.

PLC view: sizing a drive for a new load case, then setting the trip points of a tilt switch from the stability
margin, the way a mobile crane's load-moment limiter is set from its tipping line.

Every input is labelled in ASSUMPTIONS (Assumption / Supplier-published / Design / Owner); every output is Calculated.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sim"))
import rover_sizing as RS  # noqa: E402

SPEC = RS.SPEC
OUT = ROOT / "sim" / "out"
CAD = ROOT / "cad" / "rover" / "out" / "offroad_checks.json"   # CP-O2: once the CAD exists, its numbers win
CADC = __import__("json").loads(CAD.read_text(encoding="utf-8")) if CAD.exists() else None
G = 9.81
KGCM = 1 / 0.0980665          # kg.cm per N.m

ASSUMPTIONS = {
    # --- owner (grill, 2026-11-14) ---
    "wheel_diameter_mm": (100.0, "Owner: 100 mm off-road tyres"),
    "step_mm": (40.0, "Owner: kerbs up to about 40 mm"),
    "slope_deg": (20.0, "Owner: slopes to 20 deg"),
    # --- Claude's defaults, checked here ---
    "swing_deg": (15.0, "Design default: axle swing +/-15 deg on stops"),
    "tilt_warn_deg": (20.0, "Design default: tilt warning"),
    "tilt_stop_deg": (30.0, "Design default: tilt stop"),
    "pivot_height_mm": (40.0, "Assumption: pivot bolt about 10 mm below the axle line (CP-O2 CAD sets it)"),
    # --- parts ---
    "tyre_mass_g": (75.0, "Assumption: 100 mm rubber off-road tyre with hub (hobby listings 60-90 g)"),
    "beam_mass_g": (180.0, "Assumption until CP-O2: 2 mm steel pivot beam, 2 brackets, bolt and bushing"),
    "cover_mass_g": (300.0, "Assumption until CP-O2: 1 mm steel deck cover"),
    "cover_z_mm": (95.0, "Assumption: the cover's centre of mass above the ground (body raised 17.5 mm)"),
    # --- ground ---
    "mu_kerb": (0.8, "Assumption: rubber on concrete (the kit's tyre_mu)"),
    "mu_grass": (0.6, "Assumption: rubber tread on dry short grass"),
    "mu_soft_tread": (1.0, "Assumption: soft off-road tread on a dry concrete edge (best case)"),
    "crr_grass": (0.10, "Assumption: small tyres on short grass (paving 0.03, rover.json)"),
    # --- motors: one seller's JGA25-370 6 V table (no-load rpm, ratio, stall torque at 6 V) ---
    "gearboxes": ([{"rpm_6v": 176, "ratio": 35, "stall_kgcm_6v": 5.0},
                   {"rpm_6v": 77, "ratio": 78, "stall_kgcm_6v": 10.0}],
                  "Supplier-published: one seller's 6 V performance table (search result, 14 Nov 2026; columns read as "
                  "no-load rpm, ..., stall torque kg.cm, stall current, ratio); the kit's 170 rpm motor is the 1:35 "
                  "row. Confirm with the seller before ordering"),
    "floor_speed_factor": (0.85, "Assumption: the kit's kFloorSpeedFactor"),
}


if CADC:                                                # CP-O2 replaces the CP-O1 guesses with the CAD's own numbers
    ASSUMPTIONS["swing_deg"] = (float(CADC["swing"]["stop_deg"]),
                                "Calculated (CAD, cad/rover/out/offroad_checks.json): stop bolts 1 deg inside the "
                                "largest clash-free swing")
    ASSUMPTIONS["pivot_height_mm"] = (CADC["pivot_z_mm"], "Calculated (CAD): pivot bolt above the ground")


def a(key: str):
    return ASSUMPTIONS[key][0]


# ---------------------------------------------------------------- mass and centre of mass
def mass_and_com() -> dict:
    """The base robot from the CAD (rover_checks.json), raised by the bigger wheels, plus the pack's parts. Once the
    off-road CAD exists (CP-O2) its mass and centre of mass are used instead."""
    if CADC and a("wheel_diameter_mm") == 100.0:
        checks = json.loads((ROOT / "cad" / "rover" / "out" / "rover_checks.json").read_text(encoding="utf-8"))
        return {"total_g": CADC["mass_g"]["total"], "com_x_mm": CADC["com_mm"][0], "com_z_mm": CADC["com_mm"][2],
                "body_raised_mm": CADC["lift_mm"], "base_robot_g": checks["mass_g"]["robot_cad"],
                "source": "CAD (cad/rover/out/offroad_checks.json)"}
    checks = json.loads((ROOT / "cad" / "rover" / "out" / "rover_checks.json").read_text(encoding="utf-8"))
    base_g = checks["mass_g"]["robot_cad"]
    x0, _, z0 = checks["com_mm"]                           # body centre frame, z from the ground (65 mm wheels)
    r_old = SPEC["drive"]["wheel_diameter_mm"] / 2
    r = a("wheel_diameter_mm") / 2
    lift = r - r_old                                       # the whole body rises with the wheels
    old_wheels = 4 * SPEC["drive"]["wheel_mass_g"]
    parts = [(base_g, x0, z0 + lift), (-old_wheels, 0.0, r), (4 * a("tyre_mass_g"), 0.0, r),
             (a("beam_mass_g"), SPEC["frame"]["wheelbase_mm"] / 2, a("pivot_height_mm")),
             (a("cover_mass_g"), 0.0, a("cover_z_mm"))]
    m = sum(p[0] for p in parts)
    x = sum(p[0] * p[1] for p in parts) / m
    z = sum(p[0] * p[2] for p in parts) / m
    return {"total_g": round(m, 1), "com_x_mm": round(x, 1), "com_z_mm": round(z, 1), "body_raised_mm": lift,
            "base_robot_g": base_g, "source": "CP-O1 estimate (labelled Assumptions)"}


# ---------------------------------------------------------------- climbing a step (2D statics, 4WD)
def _solve3(m, v):
    """Gaussian elimination for a 3 x 3 system."""
    m = [row[:] + [v[i]] for i, row in enumerate(m)]
    for c in range(3):
        p = max(range(c, 3), key=lambda r_: abs(m[r_][c]))
        m[c], m[p] = m[p], m[c]
        if abs(m[c][c]) < 1e-12:
            return None
        for r_ in range(3):
            if r_ != c:
                f = m[r_][c] / m[c][c]
                m[r_] = [m[r_][k] - f * m[c][k] for k in range(4)]
    return [m[i][3] / m[i][i] for i in range(3)]


def step_case(h_mm: float, mu: float, front_climbs: bool, mc: dict) -> dict:
    """One axle against a step edge of height h, the other axle on flat ground driving. Quasi-static, the climbing
    wheels just lifting off. Returns whether any traction split within mu works, and the forces for the easiest one.
    Coordinates in the side view: x forward from the rear axle, z up from the lower ground."""
    r = a("wheel_diameter_mm") / 2000
    L = SPEC["frame"]["wheelbase_mm"] / 1000
    h = h_mm / 1000
    W = mc["total_g"] / 1000 * G
    xc = L / 2 + mc["com_x_mm"] / 1000                     # from the rear axle
    zc = mc["com_z_mm"] / 1000
    if h >= r:
        return {"ok": False}
    phi = math.acos((r - h) / r)                           # edge contact angle from straight down
    if front_climbs:
        centre, support = (L, r), (0.0, 0.0)
        com = (xc, zc)
    else:                                                  # front axle already up on the step: the body pitches
        th = math.atan2(h, L)
        centre, support = (0.0, r), (L, h)
        bx, bz = xc, zc - r
        com = (bx * math.cos(th) - bz * math.sin(th), r + bx * math.sin(th) + bz * math.cos(th))
    p = (centre[0] + r * math.sin(phi), centre[1] - r * math.cos(phi))
    n = (-math.sin(phi), math.cos(phi))                    # edge pushes the wheel back and up
    t = (math.cos(phi), math.sin(phi))                     # the wheel's traction along the edge
    rel = (p[0] - support[0], p[1] - support[1])
    cx = (com[0] - support[0])

    def cross(u, f):
        return u[0] * f[1] - u[1] * f[0]

    best = None
    for split in ("edge_full", "ground_full"):
        if split == "edge_full":                           # unknowns Ne, Ns, Fs with Fe = mu Ne
            e = (n[0] + mu * t[0], n[1] + mu * t[1])
            sol = _solve3([[e[0], 0, 1], [e[1], 1, 0], [cross(rel, e), 0, 0]], [0, W, cx * W])
            if sol is None:
                continue
            ne, ns, fs = sol
            fe = mu * ne
        else:                                              # unknowns Ne, Fe, Ns with Fs = mu Ns
            sol = _solve3([[n[0], t[0], mu], [n[1], t[1], 1], [cross(rel, n), cross(rel, t), 0]], [0, W, cx * W])
            if sol is None:
                continue
            ne, fe, ns = sol
            fs = mu * ns
        ok = ne > 0 and ns >= 0 and 0 <= fe <= mu * ne + 1e-9 and abs(fs) <= mu * ns + 1e-9
        if ok:
            torque = max(fe, abs(fs)) / 2 * r              # two wheels on each axle share it
            if best is None or torque < best["torque_per_wheel_nm"]:
                best = {"ok": True, "edge_normal_n": round(ne, 2), "edge_traction_n": round(fe, 2),
                        "ground_normal_n": round(ns, 2), "ground_traction_n": round(fs, 2),
                        "torque_per_wheel_nm": round(torque, 4)}
    return best or {"ok": False}


def max_step_mm(mu: float, mc: dict) -> dict:
    """Highest step each axle climbs driving straight at it; the robot is limited by the lower one."""
    out = {}
    for name, front in (("front", True), ("rear", False)):
        lo, hi = 0.0, a("wheel_diameter_mm") / 2 - 0.1
        for _ in range(40):
            mid = (lo + hi) / 2
            if step_case(mid, mu, front, mc)["ok"]:
                lo = mid
            else:
                hi = mid
        out[name] = round(lo, 1)
    out["robot"] = min(out["front"], out["rear"])
    return out


# ---------------------------------------------------------------- torque per load case and the gearbox
def load_cases(mc: dict) -> dict:
    m = mc["total_g"] / 1000
    r = a("wheel_diameter_mm") / 2000
    hl = SPEC["frame"]["wheelbase_mm"] / 2000
    hb = SPEC["frame"]["track_mm"] / 2000
    th = math.radians(a("slope_deg"))
    slope_f = m * G * (math.sin(th) + a("crr_grass") * math.cos(th)) / 4
    turn_paving_f = SPEC["targets"]["tyre_mu"] * m * G * hl / (4 * hb)
    turn_grass_f = a("mu_grass") * m * G * hl / (4 * hb) + a("crr_grass") * m * G / 4
    front = step_case(a("step_mm"), a("mu_kerb"), True, mc)
    rear = step_case(a("step_mm"), a("mu_kerb"), False, mc)
    cases = {"slope_grass": slope_f * r, "point_turn_paving": turn_paving_f * r, "point_turn_grass": turn_grass_f * r}
    if front["ok"]:
        cases["kerb_front"] = front["torque_per_wheel_nm"]
    if rear["ok"]:
        cases["kerb_rear"] = rear["torque_per_wheel_nm"]
    f = SPEC["factors"]
    worst = max(cases, key=cases.get)
    stall_nm = cases[worst] * f["mass_stress"] * f["dynamic"] * f["gate_margin"]
    return {"torque_per_wheel_nm": {k: round(v, 4) for k, v in cases.items()}, "worst_case": worst,
            "kerb_front": front, "kerb_rear": rear, "required_stall_nm": round(stall_nm, 4),
            "required_stall_kgcm": round(stall_nm * KGCM, 2)}


def gearbox_choice(req_kgcm: float) -> dict:
    """Stall torque and no-load speed scale with the voltage (linear motor): the firmware caps the average at 7.2 V."""
    v_cap = SPEC["battery"]["series"] * SPEC["battery"]["cell_nominal_v"]
    scale = v_cap / 6.0
    d = a("wheel_diameter_mm") / 1000
    rows = []
    for gb in a("gearboxes"):
        stall = gb["stall_kgcm_6v"] * scale
        rpm = gb["rpm_6v"] * scale * a("floor_speed_factor")
        rows.append({**gb, "stall_kgcm_at_cap": round(stall, 2), "top_speed_mps": round(rpm / 60 * math.pi * d, 2),
                     "margin": round(stall / req_kgcm, 2), "ok": stall >= req_kgcm,
                     "counts_per_wheel_turn": 11 * 4 * gb["ratio"]})
    ok = [g for g in rows if g["ok"]]
    pick = max(ok, key=lambda g: g["rpm_6v"]) if ok else None   # the fastest gearbox that has the torque
    return {"voltage_cap_v": v_cap, "options": rows, "choice": pick,
            "kit_motor_enough": any(g["ok"] and g["ratio"] == 35 for g in rows)}


# ---------------------------------------------------------------- tipping: triangle (pivot) against rectangle
def tip_angles(mc: dict) -> dict:
    L = SPEC["frame"]["wheelbase_mm"]
    b = SPEC["frame"]["track_mm"] / 2
    xc = L / 2 + mc["com_x_mm"]
    zc = mc["com_z_mm"]
    zp = a("pivot_height_mm")
    # side slope: the robot rolls about the line from a rear wheel's contact to the front pivot
    A = (0.0, b, 0.0)
    B = (L, 0.0, zp)
    u = [B[i] - A[i] for i in range(3)]
    un = math.sqrt(sum(c * c for c in u))
    u = [c / un for c in u]

    def moment(beta):                                    # gravity tilted towards +y by beta
        g = (0.0, math.sin(beta), -math.cos(beta))
        rv = (xc - A[0], 0.0 - A[1], zc - A[2])
        c = (rv[1] * g[2] - rv[2] * g[1], rv[2] * g[0] - rv[0] * g[2], rv[0] * g[1] - rv[1] * g[0])
        return sum(c[i] * u[i] for i in range(3))

    lo, hi = 0.0, math.radians(89)
    s0 = math.copysign(1, moment(lo))
    for _ in range(60):
        mid = (lo + hi) / 2
        if math.copysign(1, moment(mid)) == s0:
            lo = mid
        else:
            hi = mid
    side_pivot = math.degrees(lo)
    side_rigid = math.degrees(math.atan(b / zc))
    down = math.degrees(math.atan(xc / zc))              # facing downhill: about the rear axle? no: front axle
    front_tip = math.degrees(math.atan((L - xc) / zc))   # facing downhill, tipping over the front wheels
    rear_tip = math.degrees(math.atan(xc / zc))          # facing uphill, tipping over the rear wheels
    del down
    lowest = min(side_pivot, side_rigid, front_tip, rear_tip)   # past the swing stop the body is rigid again
    return {"side_pivoting_axle_deg": round(side_pivot, 1), "side_rigid_axle_deg": round(side_rigid, 1),
            "nose_down_deg": round(front_tip, 1), "nose_up_deg": round(rear_tip, 1), "lowest_deg": round(lowest, 1),
            "warn_deg": a("tilt_warn_deg"), "stop_deg": a("tilt_stop_deg"),
            "stop_margin_deg": round(lowest - a("tilt_stop_deg"), 1),
            "ok": a("slope_deg") <= a("tilt_warn_deg") < a("tilt_stop_deg") <= lowest - 10.0,
            "_note": "Static tipping on a smooth slope. The stop keeps at least 10 deg to the lowest tipping angle for "
                     "bumps; the warning sits at the owner's slope target."}


def geometry(mc: dict) -> dict:
    r = a("wheel_diameter_mm") / 2
    r_old = SPEC["drive"]["wheel_diameter_mm"] / 2
    plate_below_axle = r_old - SPEC["sheet"]["ground_clearance_mm"]
    b = SPEC["frame"]["track_mm"] / 2
    travel = b * math.sin(math.radians(a("swing_deg")))
    return {"plate_clearance_mm": round(r - plate_below_axle, 1),
            "bolt_head_clearance_mm": round(r - plate_below_axle - 4.0, 1),
            "front_wheel_travel_mm": round(travel, 1),
            "diagonal_articulation_mm": round(2 * travel, 1),
            "_note": "Axle height in the body unchanged: the axle cradle holds the front motors where the brackets did "
                     "(CP-O2). Bolt heads 4 mm below the plate, as today."}


def wheel_size_sweep(mc: dict) -> dict:
    """The robot's straight-on step limit for other wheel sizes (mass and centre of mass as for 100 mm)."""
    keep = ASSUMPTIONS["wheel_diameter_mm"]
    out = {}
    try:
        for d in (85.0, 100.0, 120.0, 130.0):
            ASSUMPTIONS["wheel_diameter_mm"] = (d, keep[1])
            out[f"{d:.0f}"] = max_step_mm(a("mu_kerb"), mass_and_com())["robot"]
    finally:
        ASSUMPTIONS["wheel_diameter_mm"] = keep
    return out


def run() -> dict:
    mc = mass_and_com()
    loads = load_cases(mc)
    gb = gearbox_choice(loads["required_stall_kgcm"])
    return {
        "evidence": "Calculated from cad/rover/rover.json, cad/rover/out/rover_checks.json and the labelled ASSUMPTIONS",
        "assumptions": {k: {"value": v, "label": lab} for k, (v, lab) in ASSUMPTIONS.items()},
        "mass": mc,
        "max_step_mm": {"kerb_mu_0.8": max_step_mm(a("mu_kerb"), mc), "soft_tread_mu_1.0": max_step_mm(a("mu_soft_tread"), mc),
                        "grass_mu_0.6": max_step_mm(a("mu_grass"), mc),
                        "wheel_sizes_mu_0.8": wheel_size_sweep(mc),
                        "target_straight_ok": max_step_mm(a("mu_kerb"), mc)["robot"] >= a("step_mm"),
                        "_note": "Driving straight at the step, all four wheels driving, quasi-static. The rear axle "
                                 "limits: once the front wheels are up, only their grip pulls the rear wheels over the "
                                 "edge. Bigger wheels hardly help it. Approaching at an angle (one wheel at a time, "
                                 "three pushing, the pivoting axle keeping them down) is not modelled: CP-9 measures it."},
        "loads": loads,
        "gearbox": gb,
        "tipping": tip_angles(mc),
        "geometry": geometry(mc),
    }


def main() -> None:
    res = run()
    OUT.mkdir(exist_ok=True)
    (OUT / "offroad_check.json").write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    m, ld, gb, tp, ge = res["mass"], res["loads"], res["gearbox"], res["tipping"], res["geometry"]
    print(f"mass {m['total_g']:.0f} g, centre of mass {m['com_z_mm']:.0f} mm up, {m['com_x_mm']:+.1f} mm from the middle")
    ms = res["max_step_mm"]
    print(f"max step straight on: mu 0.8 {ms['kerb_mu_0.8']}, mu 1.0 {ms['soft_tread_mu_1.0']}, grass "
          f"{ms['grass_mu_0.6']}; by wheel size {ms['wheel_sizes_mu_0.8']} (owner wants {a('step_mm'):.0f} mm)")
    print(f"torque per wheel {ld['torque_per_wheel_nm']}  worst {ld['worst_case']}"
          f" -> stall >= {ld['required_stall_kgcm']} kg.cm")
    for o in gb["options"]:
        print(f"  {o['rpm_6v']} rpm 1:{o['ratio']}: {o['stall_kgcm_at_cap']} kg.cm (x{o['margin']}), "
              f"{o['top_speed_mps']} m/s, {'ok' if o['ok'] else 'too weak'}")
    print(f"choice: {gb['choice']['rpm_6v'] if gb['choice'] else None} rpm")
    print(f"tipping: side {tp['side_pivoting_axle_deg']} deg (rigid {tp['side_rigid_axle_deg']}), nose down "
          f"{tp['nose_down_deg']}, nose up {tp['nose_up_deg']}; stop {tp['stop_deg']} margin {tp['stop_margin_deg']} "
          f"-> {'ok' if tp['ok'] else 'CHECK'}")
    print(f"clearance {ge['plate_clearance_mm']} mm (bolts {ge['bolt_head_clearance_mm']}), wheel travel "
          f"+/-{ge['front_wheel_travel_mm']} mm")


if __name__ == "__main__":
    main()
