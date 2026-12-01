"""CP-R2 of product/rover/PLAN.md (D-027): do all six wheels of rover 2A keep the ground?

    python sim/rover2_contact.py   -> sim/out/rover2_contact.json and a printed summary

The rocker-bogie of CP-R1 (sim/rover2_check.py) standing still on terrain made of flat patches at different heights
(a block under one wheel, a ditch, a twisted path) and on slopes. Each side: a rocker (rear wheel, rocker pivot on the
body, bogie pivot) and a bogie (middle and front wheels). The differential bar lets the rockers turn opposite ways
relative to the body and makes their torques on it equal. Six wheel heights fix the pose (body height, pitch and roll,
the differential and both bogies); six wheel loads follow from six equations: the force, pitch and roll balance, each
bogie's moment about its pivot, and equal torques on the two rockers. So the loads are found exactly, with no springs.

Checked for every case: each wheel keeps at least 10 % of its fair share of the load (Assumption: a margin for
bumps), and the bogies and the differential stay inside their stops. Then the largest single-corner lift before a
wheel unloads or a stop is hit, and the bogie dampers' rate and stroke.

On slopes every wheel's drive (or brake) force is taken in proportion to its load (equal grip use, which equal-speed
wheel loops give on a fair share), so the uphill pull also moves load about the pivots. Link masses, tyre squash and
dynamics are left out; the dampers carry no load when still.

PLC view: like checking that a six-point load cell frame never lifts off one cell, whatever the floor does.
"""
from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "sim" / "out"
_spec = importlib.util.spec_from_file_location("rover2_check", ROOT / "sim" / "rover2_check.py")
R1 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(R1)
SIZE = json.loads((OUT / "rover2_check.json").read_text(encoding="utf-8"))
G = 9.81

ASSUMPTIONS = {
    "mass_kg": (SIZE["mass"]["total_g"] / 1000, "Calculated (CP-R1, sim/rover2_check.py)"),
    "com_z_mm": (SIZE["mass"]["com_z_mm"], "Calculated (CP-R1)"),
    "pivot_above_floor_mm": (30.0, "Design: the rocker pivots 30 mm above the tray floor (CP-R1 mass budget)"),
    "load_margin": (0.10, "Assumption: every wheel keeps at least 10 % of its fair share (W/6) for bumps"),
    "bogie_stop_deg": (R1.A["bogie_stop_deg"], "Design (CP-R1): bogie stops at +/-55 deg"),
    "diff_stop_deg": (20.0, "Design: the differential lets each rocker turn 20 deg each way relative to the body"),
    "step_mm": (R1.A["step_mm"], "Owner: 150 mm kerb"),
    "ditch_mm": (100.0, "Owner (plan CP-R2): a 100 mm ditch"),
    "cross_mm": (100.0, "Owner (plan CP-R2): one corner up 100 mm"),
    "slope_deg": (R1.A["slope_deg"], "Owner: 20 deg slopes"),
    # dampers
    "drop_mm": (50.0, "Assumption: the worst edge a wheel drops off at speed (one bogie wheel)"),
    "impact_mps": (0.3, "Assumption: the dropping wheel should land at no more than 0.3 m/s"),
    "bump_speed_mps": (SIZE["drive"]["choice"]["top_speed_mps"], "Calculated (CP-R1): top speed on 3S"),
    "bump_ramp_deg": (30.0, "Assumption: a 30 mm root or stone met at speed rises at about 30 deg"),
    "bump_shift_max": (0.3, "Design: a bump at top speed may shift at most 30 % of a wheel's share through the damper"),
    "damper_arm_mm": (30.0, "Design: the damper acts 30 mm from the bogie pivot"),
}
A = {k: v[0] for k, v in ASSUMPTIONS.items()}
GEO = SIZE["geometry"]
GM = R1.geometry(GEO["wheel_d_mm"], GEO["rear_to_middle_mm"], GEO["middle_to_front_mm"],
                 GEO["bogie_pivot_above_axle_mm"], GEO["tray_floor_z_mm"])
TRACK = GEO["track_mm"] / 1000
NAMES = ["rear-left", "middle-left", "front-left", "rear-right", "middle-right", "front-right"]


def side_pose(hR, hM, hF):
    """One side's linkage on flat patches at heights hR, hM, hF (m). Returns the contacts (x, h), the bogie pivot,
    the rocker pivot, the rocker and bogie angles, or None if the linkage cannot reach."""
    r, a, b, zb, xb = GM["r"], GM["a"], GM["b"], GM["zb"], GM["xb"]
    s = (hF - hM) / b
    if abs(s) >= 1:
        return None
    phi = math.asin(s)
    target = (hM - hR) + (b / 2) * math.sin(phi) + (zb - r) * math.cos(phi)
    psi = R1._pitch(xb, zb - r, target)
    if psi is None:
        return None
    Bx = xb * math.cos(psi) - (zb - r) * math.sin(psi)
    B = (Bx, hR + r + xb * math.sin(psi) + (zb - r) * math.cos(psi))
    xM = Bx - ((b / 2) * math.cos(phi) - (zb - r) * math.sin(phi))
    xF = xM + b * math.cos(phi)
    xP, zP = GM["xc"], GM["zu"] + A["pivot_above_floor_mm"] / 1000
    pv = R1.rot((xP, zP - r), psi)
    P = (pv[0], hR + r + pv[1])
    return {"contacts": [(0.0, hR), (xM, hM), (xF, hF)], "B": B, "P": P, "psi": psi, "phi": phi}


def loads(h, slope_x_deg=0.0, slope_y_deg=0.0):
    """Wheel loads (N) for terrain heights h (6, m, order as NAMES) on a ground plane tilted slope_x (nose up) and
    slope_y (left side up). Returns a dict with loads, angles and checks, or None if the pose is impossible."""
    L = side_pose(*h[:3])
    Rt = side_pose(*h[3:])
    if L is None or Rt is None:
        return None
    W = A["mass_kg"] * G
    al, be = math.radians(slope_x_deg), math.radians(slope_y_deg)
    Wn = W * math.cos(al) * math.cos(be)
    kx, ky = math.tan(al), math.tan(be)                # each wheel's drive (x) and side (y) force per newton of load
    theta = (L["psi"] + Rt["psi"]) / 2                 # body pitch
    delta = (L["psi"] - Rt["psi"]) / 2                 # each rocker relative to the body (differential)
    Pm = ((L["P"][0] + Rt["P"][0]) / 2, (L["P"][1] + Rt["P"][1]) / 2)
    roll = math.atan2(L["P"][1] - Rt["P"][1], TRACK)
    zc, zP = A["com_z_mm"] / 1000, GM["zu"] + A["pivot_above_floor_mm"] / 1000
    off = R1.rot((GM["xc"] - GM["xc"], zc - zP), theta)     # the CoM straight above the rocker pivots at rest
    xcg, zcg = Pm[0] + off[0], Pm[1] + off[1]
    ycg = -(zc - zP) * math.sin(roll)
    pts = [(x, TRACK / 2, z) for x, z in L["contacts"]] + [(x, -TRACK / 2, z) for x, z in Rt["contacts"]]
    rows, rhs = [], []
    rows.append([1.0] * 6)
    rhs.append(Wn)
    rows.append([z * kx - x for x, _, z in pts])                         # pitch about the origin's y axis
    rhs.append(-(Wn * xcg - W * math.sin(al) * math.cos(be) * zcg))
    rows.append([y - z * ky for x, y, z in pts])                          # roll about the x axis
    rhs.append(Wn * ycg - W * math.sin(be) * zcg)
    for side, sp in ((0, L), (3, Rt)):                                    # each bogie about its pivot
        row = [0.0] * 6
        for k in (1, 2):
            x, _, z = pts[side + k]
            row[side + k] = (z - sp["B"][1]) * kx - (x - sp["B"][0])
        rows.append(row)
        rhs.append(0.0)
    row = [0.0] * 6                                                        # equal torques on both rockers
    for side, sp, sg in ((0, L, 1.0), (3, Rt, -1.0)):
        for k in range(3):
            x, _, z = pts[side + k]
            row[side + k] = sg * ((z - sp["P"][1]) * kx - (x - sp["P"][0]))
    rows.append(row)
    rhs.append(0.0)
    N = R1.solve(rows, rhs)
    if N is None:
        return None
    share = Wn / 6
    out = {"loads_n": [round(n, 2) for n in N], "min_share": round(min(N) / share, 3),
           "lightest": NAMES[min(range(6), key=lambda i: N[i])],
           "bogie_deg": [round(math.degrees(L["phi"]), 1), round(math.degrees(Rt["phi"]), 1)],
           "diff_deg": round(math.degrees(delta), 1), "body_pitch_deg": round(math.degrees(theta), 1),
           "body_roll_deg": round(math.degrees(roll), 1)}
    out["inside_stops"] = (max(abs(x) for x in out["bogie_deg"]) <= A["bogie_stop_deg"]
                           and abs(out["diff_deg"]) <= A["diff_stop_deg"])
    out["ok"] = out["min_share"] >= A["load_margin"] and out["inside_stops"]
    return out


def cases():
    s, d, c = A["step_mm"] / 1000, A["ditch_mm"] / 1000, A["cross_mm"] / 1000
    z = [0.0] * 6

    def up(**kw):
        h = z[:]
        for k, v in kw.items():
            h[["RL", "ML", "FL", "RR", "MR", "FR"].index(k)] = v
        return h
    return {
        "flat": (z, 0, 0),
        "front-left on a 150 mm block": (up(FL=s), 0, 0),
        "both front wheels on the 150 mm kerb": (up(FL=s, FR=s), 0, 0),
        "front and middle wheels on the kerb, rear below": (up(FL=s, FR=s, ML=s, MR=s), 0, 0),
        "rear-left on a 150 mm block": (up(RL=s), 0, 0),
        "middle-left over a 100 mm ditch": (up(ML=-d), 0, 0),
        "both front wheels in a 100 mm ditch": (up(FL=-d, FR=-d), 0, 0),
        "cross-axle: front-left up 100 mm": (up(FL=c), 0, 0),
        "diagonal: front-left and rear-right up 100 mm": (up(FL=c, RR=c), 0, 0),
        "20 deg uphill": (z, A["slope_deg"], 0),
        "20 deg downhill": (z, -A["slope_deg"], 0),
        "20 deg side slope": (z, 0, A["slope_deg"]),
        "20 deg side slope, front-left up 100 mm": (up(FL=c), 0, A["slope_deg"]),
        "20 deg uphill, both front wheels on the kerb": (up(FL=s, FR=s), A["slope_deg"], 0),
    }


def articulation(corner="FL"):
    """Raise (or drop) one corner wheel until a wheel unloads below the margin or a stop is hit."""
    i = ["RL", "ML", "FL", "RR", "MR", "FR"].index(corner)
    out = {}
    for sign, name in ((1, "up"), (-1, "down")):
        last, why = 0.0, None
        for mm in range(0, 301, 2):
            h = [0.0] * 6
            h[i] = sign * mm / 1000
            res = loads(h)
            if res is None:
                why = "the linkage cannot reach"
                break
            if not res["inside_stops"]:
                why = "a stop is hit"
                break
            if res["min_share"] < A["load_margin"]:
                why = f"the {res['lightest']} wheel unloads"
                break
            last = mm
        out[name] = {"mm": last, "limit": why or "beyond 300 mm"}
    return out


def dampers():
    """Rate the bogie dampers: slow a dropping wheel enough, without a bump at top speed shifting too much load."""
    W = A["mass_kg"] * G
    half_b = GM["b"] / 2
    share = W / 6
    # dropping: the wheel's share, with nothing under it, turns the bogie; the damper holds the drop speed down
    torque_drop = share * half_b                          # N.m
    omega_drop = A["impact_mps"] / half_b                 # rad/s at the bogie
    c_min = torque_drop / omega_drop                      # N.m.s/rad: at least this to land at the set speed
    # a bump at speed: the front wheel rises at v tan(ramp), the bogie turns at that over b
    omega_bump = A["bump_speed_mps"] * math.tan(math.radians(A["bump_ramp_deg"])) / GM["b"]
    c_max = A["bump_shift_max"] * share * half_b / omega_bump
    c = math.sqrt(c_min * c_max) if c_max >= c_min else c_min
    m = R1.OW.measured("damper_rate_nms_rad")                 # CP-H7: the bench's rate instead of the one aimed at
    c = m[0] if m else c
    arm = A["damper_arm_mm"] / 1000
    stroke = 2 * arm * math.sin(math.radians(A["bogie_stop_deg"]))
    return {"c_min_nms_rad": round(c_min, 3), "c_max_nms_rad": round(c_max, 3), "window_ok": c_max >= c_min,
            "chosen_nms_rad": round(c, 3), "linear_ns_m": round(c / arm ** 2, 1),
            **({"measured": m[1]} if m else {}),
            "stroke_mm": round(stroke * 1000, 1), "arm_mm": A["damper_arm_mm"],
            "drop_speed_with_chosen_mps": round(torque_drop / c * half_b, 3),
            "bump_shift_with_chosen": round(c * omega_bump / (share * half_b), 3)}


def climb_phases():
    """The CP-R1 kerb climb (wheels against the step face) with this margin: the least loaded wheel in each phase."""
    W = A["mass_kg"] * G / 2
    zc = A["com_z_mm"] / 1000
    out = {}
    for w, name in ((0, "front at the kerb"), (1, "middle at the kerb"), (2, "rear at the kerb")):
        ok, _, N = R1.climbable(GM, A["step_mm"] / 1000, w, zc, R1.A["mu_kerb"], W)
        out[name] = {"ok": ok, "min_share": round(min(N) / (W / 3), 3) if ok else None}
    return out


def kerb_on_slope_limit():
    """The steepest uphill slope from which both front wheels can stand on the 150 mm kerb with the margin kept
    (the combined case is beyond the owner's separate targets)."""
    s = A["step_mm"] / 1000
    h = [0.0, 0.0, s, 0.0, 0.0, s]
    last = 0.0
    for tenth in range(0, 301):
        res = loads(h, tenth / 10, 0)
        if res is None or not res["ok"]:
            break
        last = tenth / 10
    return last


def run():
    res = {"cases": {}}
    for name, (h, sx, sy) in cases().items():
        res["cases"][name] = loads(h, sx, sy)
    res["all_cases_ok"] = all(v and v["ok"] for v in res["cases"].values())
    res["climb_phases"] = climb_phases()
    res["kerb_on_slope_max_deg"] = kerb_on_slope_limit()
    res["owner_cases_ok"] = all(v and v["ok"] for k, v in res["cases"].items() if "uphill, both front" not in k)
    res["articulation_front_left"] = articulation("FL")
    res["articulation_middle_left"] = articulation("ML")
    res["dampers"] = dampers()
    res["assumptions"] = {k: {"value": v[0], "source": v[1]} for k, v in ASSUMPTIONS.items()}
    res["_note"] = ("Quasi-static, flat patches under each wheel, vertical contact normals (the kerb faces are "
                    "CP-R1's climbing model). Link masses, tyre squash and dynamics left out.")
    return res


def main():
    res = run()
    OUT.mkdir(exist_ok=True)
    (OUT / "rover2_contact.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
    for name, v in res["cases"].items():
        print(f"{name:50s} " + (f"min {v['min_share']:.2f} ({v['lightest']}), bogies {v['bogie_deg']}, diff "
                                f"{v['diff_deg']}, ok {v['ok']}" if v else "IMPOSSIBLE"))
    print("climb", res["climb_phases"], "kerb on a slope up to", res["kerb_on_slope_max_deg"], "deg")
    print("articulation FL", res["articulation_front_left"], "ML", res["articulation_middle_left"])
    print("dampers", res["dampers"])


if __name__ == "__main__":
    main()
