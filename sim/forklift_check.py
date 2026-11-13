"""Forklift pack checks (CP-11, D-021; steering CP-S3, D-024): tipping, axle loads, steering and lift drive, from
the CAD masses and centres of mass.

    python sim/forklift_check.py
Reads cad/rover/out/rover_checks.json (base robot mass and centre of mass), cad/rover/out/forklift_checks.json
(every pack part's mass and centre of mass with the forks low and raised) and cad/rover/out/steering_checks.json
(the rear drive parts that move onto the steered bogie and the steering parts added). Writes
sim/out/forklift_check.json. Frame: x forward from the body centre, y left, z up from the floor; the robot tips
forward about the front wheels' contact line (x = front axle) and sideways about the support polygon's edges.
Every input that is not from the CAD is listed in ASSUMPTIONS with its source.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / "cad" / "rover" / "out"
OUT = ROOT / "sim" / "out" / "forklift_check.json"
G = 9.81

ASSUMPTIONS = {
    "load_g": 300.0,                    # rover.json packs.forklift.max_load_g (owner's CP-1 case)
    "load_box_height_mm": 50.0,         # test load: a 50 mm box centred on the forks
    "grip_mu": 0.7,                     # rubber wheel on a classroom floor (typical 0.6-0.8)
    "screw_mu": 0.15,                   # brass nut on steel screw, light oil (typical 0.1-0.2)
    "screw_mu_low": 0.10,               # best case for back-driving (well oiled)
    "thread_half_angle_deg": 15.0,      # trapezoidal thread, 30 degree included angle
    "screw_mean_d_mm": 7.0,             # T8, 2 mm pitch: 8 - 2/2
    "lead_mm": 2.0,                     # single start
    "bearing_mu": 0.01,                 # ball bushing (LM8UU) on a ground rod
    "bearing_len_mm": 24.0,             # LM8UU length: the couple from the overhanging load acts over this
    "motor_stall_nm": 2.16 * 0.0980665,  # Cytron 6V 320RPM HP micro metal gearmotor: 2.16 kgf.cm (Supplier-published)
    "motor_no_load_rpm": 320.0,         # same listing, at 6 V
    "motor_stall_a": 1.6,               # typical for this motor class at 6 V (Assumption)
    "motor_no_load_a": 0.12,
    "driver_cont_a": 1.5,               # MX1508 / DRV8833 class driver, per channel
    "top_speed_mps": 0.49,              # CP-4: 6 V 170 rpm motor at 7.2 V, 65 mm wheel
    "rolling_resistance": 0.03,         # rover.json targets (rubber on a hard floor)
    "ramp_deg": 15.0,                   # rover.json targets
    "lateral_safety_factor": 2.0,       # turn no harder than half the sideways tipping acceleration
    "servo_stall_nm": 10.2 * 0.0980665,  # Cytron 10 kg.cm metal-gear servo at 6 V (Supplier-published, 13 Nov;
                                         # listing discontinued): the MG996R class bought instead is similar
    "servo_use_fraction": 1 / 3,        # keep a servo's steady load under a third of stall (rule of thumb)
    "tyre_patch_r_mm": 4.0,             # rubber tyre contact patch radius (Assumption): twisting friction lever
}
FRONT_AXLE_X = 75.0                     # rover.json motor_mount.axle_x_mm
WHEEL_Y = 100.0                         # wheel centre line, half the 200 mm track (front wheels and bogie)


def load(name):
    return json.loads((CAD / name).read_text(encoding="utf-8"))


def mass_points(base, fk, position, with_load=True, a=ASSUMPTIONS, steer=None):
    """(mass kg, x m, z m) for the base robot, every pack part and the load. With steer (steering_checks.json), the
    rear drive parts leave the base (negative masses at their old place) and come back on the bogie with the
    steering parts."""
    pts = [(base["mass_g"]["robot_cad"] / 1000, base["com_mm"][0] / 1000, base["com_mm"][2] / 1000)]
    if steer:
        pts += [(-m / 1000, x / 1000, z / 1000) for m, x, _, z in steer["mass_points"]["removed_from_base"]]
        pts += [(m / 1000, x / 1000, z / 1000) for m, x, _, z in steer["mass_points"]["added"]]
    p = fk["positions"][position]
    for part in p["parts"].values():
        pts.append((part["mass_g"] / 1000, part["com_mm"][0] / 1000, part["com_mm"][2] / 1000))
    pts.append((0.025, fk["geometry"]["car_face"] / 1000, 0.05))   # driver, switches, wires, bolts (25 g)
    if with_load:
        pts.append((a["load_g"] / 1000, p["fork_centre_x_mm"] / 1000,
                    (p["fork_top_z_mm"] + a["load_box_height_mm"] / 2) / 1000))
    return pts


def centre(pts):
    m = sum(p[0] for p in pts)
    return m, sum(p[0] * p[1] for p in pts) / m, sum(p[0] * p[2] for p in pts) / m


def tipping(base, fk, position, a=ASSUMPTIONS, steer=None):
    axle = FRONT_AXLE_X / 1000
    pts = mass_points(base, fk, position, True, a, steer)
    m, x, z = centre(pts)
    restoring = sum(p[0] * (axle - p[1]) for p in pts if p[1] < axle)
    tipping_m = sum(p[0] * (p[1] - axle) for p in pts if p[1] >= axle)
    no_load = mass_points(base, fk, position, False, a, steer)
    lever = fk["positions"][position]["fork_centre_x_mm"] / 1000 - axle
    max_load = sum(p[0] * (axle - p[1]) for p in no_load) / lever      # load that brings the CoM over the axle
    a_tip = G * (axle - x) / z                          # braking deceleration that lifts the rear wheels
    return {"total_kg": round(m, 3), "com_x_mm": round(1000 * x, 1), "com_z_mm": round(1000 * z, 1),
            "com_behind_front_axle_mm": round(1000 * (axle - x), 1),
            "static_margin": round(restoring / tipping_m, 2), "max_static_load_g": round(1000 * max_load),
            "braking_tip_decel_mps2": round(a_tip, 2), "braking_tip_g": round(a_tip / G, 2),
            "grip_limited_decel_mps2": round(a["grip_mu"] * G, 2),
            "can_tip_on_hard_stop": a_tip < a["grip_mu"] * G,
            "stop_ramp_needed_s": round(a["top_speed_mps"] / a_tip, 3)}


def axle_loads(base, fk, steer, position, a=ASSUMPTIONS):
    """Front and rear axle loads (N) on the flat and on the ramp (uphill: weight moves to the rear axle), and the
    grip check per wheel: on the ramp each wheel must push m g (sin + crr cos) / 4 (the 4 motors share it)."""
    m, x, z = centre(mass_points(base, fk, position, True, a, steer))
    xf, xr = FRONT_AXLE_X / 1000, steer["kingpin_x_mm"] / 1000
    span = xf - xr
    out = {}
    th = math.radians(a["ramp_deg"])
    need = m * G * (math.sin(th) + a["rolling_resistance"] * math.cos(th)) / 4
    for case, (c, s) in {"flat": (1.0, 0.0), "ramp_up": (math.cos(th), math.sin(th)),
                         "ramp_down": (math.cos(th), -math.sin(th))}.items():
        front = m * G * (c * (x - xr) - s * z) / span
        rear = m * G * c - front
        out[case] = {"front_n": round(front, 2), "rear_n": round(rear, 2),
                     "rear_share": round(rear / (m * G * c), 3)}
    lo = min(out["ramp_up"]["front_n"], out["ramp_up"]["rear_n"]) / 2
    out["ramp_force_per_wheel_n"] = round(need, 2)
    out["lightest_wheel_grip_on_ramp_n"] = round(a["grip_mu"] * lo, 2)
    out["ramp_grip_ok"] = a["grip_mu"] * lo >= need
    return out


def hull(points):
    pts = sorted(set(points))
    if len(pts) < 3:
        return pts

    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    lower, upper = [], []
    for pt in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], pt) <= 0:
            lower.pop()
        lower.append(pt)
    for pt in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], pt) <= 0:
            upper.pop()
        upper.append(pt)
    return lower[:-1] + upper[:-1]


def edge_distance(poly, p):
    """Shortest distance from p (inside) to the polygon's edges."""
    best = 1e9
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        dx, dy = x2 - x1, y2 - y1
        best = min(best, abs(dy * (p[0] - x1) - dx * (p[1] - y1)) / math.hypot(dx, dy))
    return best


def lateral(base, fk, steer, position, a=ASSUMPTIONS):
    """Sideways tipping while turning, every 15 deg of bogie angle. Contacts: the front wheels and the 2 bogie
    wheels (turned about the kingpin). Tipping acceleration = g x (distance from the centre of mass to the support
    polygon's nearest edge) / centre-of-mass height. The turn centre lies on the front axle line, L / tan(angle)
    to the side (L = wheelbase), so the centre of mass turns on radius sqrt((xf - x)^2 + (L / tan)^2); the speed
    limit keeps the sideways acceleration under (tipping acceleration / safety factor) and under grip."""
    m, x, z = centre(mass_points(base, fk, position, True, a, steer))
    xf, kx = FRONT_AXLE_X, steer["kingpin_x_mm"]
    L = xf - kx
    rows = {}
    for deg in range(0, 91, 15):
        t = math.radians(deg)
        contacts = [(xf, WHEEL_Y), (xf, -WHEEL_Y), (kx - WHEEL_Y * math.sin(t), WHEEL_Y * math.cos(t)),
                    (kx + WHEEL_Y * math.sin(t), -WHEEL_Y * math.cos(t))]
        poly = hull(contacts)
        d = edge_distance(poly, (1000 * x, 0.0)) / 1000
        a_tip = G * d / z
        r_com = math.hypot(xf / 1000 - x, (L / 1000) / math.tan(t)) if deg else float("inf")
        a_allow = min(a_tip / a["lateral_safety_factor"], a["grip_mu"] * G)
        v_max = math.sqrt(a_allow * r_com) if deg else float("inf")
        rows[str(deg)] = {"edge_distance_mm": round(1000 * d, 1), "tip_accel_mps2": round(a_tip, 2),
                          "com_turn_radius_mm": round(1000 * r_com, 0) if deg else None,
                          "speed_limit_mps": round(min(v_max, a["top_speed_mps"]), 2) if deg else a["top_speed_mps"]}
    worst = min(rows.values(), key=lambda r: r["tip_accel_mps2"])
    return {"com_height_mm": round(1000 * z, 1), "by_bogie_angle_deg": rows,
            "worst_tip_accel_mps2": worst["tip_accel_mps2"],
            "full_speed_up_to_deg": max(int(k) for k, r in rows.items() if r["speed_limit_mps"] >= a["top_speed_mps"])}


def servo(base, fk, steer, a=ASSUMPTIONS):
    """Torque to turn the loaded bogie at standstill. Motors locked (servo alone): each rear wheel slides on a
    circle of radius WHEEL_Y. Motors helping (D-024): the wheels roll round, the servo meets rolling resistance and
    the tyres' twisting friction (contact patch radius Assumption)."""
    loads = axle_loads(base, fk, steer, "high", a)["flat"]
    n_w = loads["rear_n"] / 2
    r, rp = WHEEL_Y / 1000, a["tyre_patch_r_mm"] / 1000
    twist = 2 * a["grip_mu"] * n_w * (2 / 3) * rp
    alone = 2 * a["grip_mu"] * n_w * r + twist
    helped = 2 * a["rolling_resistance"] * n_w * r + twist
    usable = a["servo_stall_nm"] * a["servo_use_fraction"]
    return {"rear_wheel_load_n": round(n_w, 2), "servo_alone_nm": round(alone, 3),
            "servo_alone_kgcm": round(alone / 0.0980665, 2), "motors_helping_nm": round(helped, 3),
            "motors_helping_kgcm": round(helped / 0.0980665, 2), "servo_stall_kgcm": round(a["servo_stall_nm"] / 0.0980665, 1),
            "alone_over_usable": round(alone / usable, 2), "helped_over_usable": round(helped / usable, 2),
            "alone_ok": alone <= usable, "helped_ok": helped <= usable}


def screw(force_n, mu, a=ASSUMPTIONS):
    dm, lead = a["screw_mean_d_mm"] / 1000, a["lead_mm"] / 1000
    mu_e = mu / math.cos(math.radians(a["thread_half_angle_deg"]))
    raise_t = force_n * dm / 2 * (lead + math.pi * mu_e * dm) / (math.pi * dm - mu_e * lead)
    lower_t = force_n * dm / 2 * (math.pi * mu_e * dm - lead) / (math.pi * dm + mu_e * lead)
    lead_angle = math.degrees(math.atan(lead / (math.pi * dm)))
    return {"raise_nm": raise_t, "lower_nm": lower_t, "self_locking": lower_t > 0,
            "efficiency": force_n * lead / (2 * math.pi * raise_t), "lead_angle_deg": lead_angle,
            "friction_angle_deg": math.degrees(math.atan(mu_e))}


def lift(fk, a=ASSUMPTIONS):
    p = fk["positions"]["high"]
    m_lift = fk["lifted_mass_g"] / 1000
    rod_x = fk["geometry"]["car_face"] / 1000 - 0.011            # rod axis: 11 mm behind the bearing faces
    carriage_x = sum(p["parts"][n]["mass_g"] * p["parts"][n]["com_mm"][0] for n in ("carriage",)) / \
        p["parts"]["carriage"]["mass_g"] / 1000
    moment = G * (a["load_g"] / 1000 * (p["fork_centre_x_mm"] / 1000 - rod_x) + m_lift * (carriage_x - rod_x))
    normal = moment / (a["bearing_len_mm"] / 1000)                # couple on each bearing's ends
    friction = a["bearing_mu"] * 2 * normal
    force = G * (m_lift + a["load_g"] / 1000) + friction
    s = screw(force, a["screw_mu"])
    s_low = screw(force, a["screw_mu_low"])
    t_ratio = s["raise_nm"] / a["motor_stall_nm"]
    rpm = a["motor_no_load_rpm"] * (1 - t_ratio)
    speed = rpm * a["lead_mm"] / 60
    current = a["motor_no_load_a"] + (a["motor_stall_a"] - a["motor_no_load_a"]) * t_ratio
    return {"lifted_kg": round(m_lift + a["load_g"] / 1000, 3), "bearing_friction_n": round(friction, 3),
            "screw_force_n": round(force, 2), "raise_torque_nmm": round(1000 * s["raise_nm"], 2),
            "motor_torque_margin": round(1 / t_ratio, 1), "screw_efficiency": round(s["efficiency"], 3),
            "lead_angle_deg": round(s["lead_angle_deg"], 2), "friction_angle_deg": round(s["friction_angle_deg"], 2),
            "self_locking": s["self_locking"], "self_locking_well_oiled": s_low["self_locking"],
            "lift_speed_mm_s": round(speed, 1), "lift_time_s": round(fk["lift_mm"] / speed, 1),
            "current_lifting_a": round(current, 2), "stall_over_driver_rating": a["motor_stall_a"] > a["driver_cont_a"]}


def build():
    base, fk, st = load("rover_checks.json"), load("forklift_checks.json"), load("steering_checks.json")
    res = {"evidence": "Calculated from the CAD masses and centres of mass; other inputs in 'assumptions'",
           "assumptions": ASSUMPTIONS, "cad_all_pass": fk["all_pass"] and st["all_pass"], "pack_mass_g": fk["pack_mass_g"],
           "steering_mass_g": st["mass_g"]["net_added_cad"],
           "tipping": {pos: tipping(base, fk, pos, steer=st) for pos in ("low", "high")},
           "tipping_without_steering": {pos: tipping(base, fk, pos) for pos in ("low", "high")},
           "axle_loads": {pos: axle_loads(base, fk, st, pos) for pos in ("low", "high")},
           "lateral": {pos: lateral(base, fk, st, pos) for pos in ("low", "high")},
           "steering_servo": servo(base, fk, st), "lift": lift(fk)}
    hi = res["tipping"]["high"]
    lat = res["lateral"]["high"]["by_bogie_angle_deg"]
    res["requirements_for_firmware"] = [
        f"With the forks raised and loaded, a hard stop over {hi['braking_tip_decel_mps2']} m/s^2 lifts the rear wheels: "
        f"ramp drive stops over at least {hi['stop_ramp_needed_s']} s from top speed while the forks are up "
        f"(an emergency stop may still be immediate)." if hi["can_tip_on_hard_stop"] else
        "Hard stops cannot tip the loaded robot (grip limits the deceleration first).",
        "Cap the lift motor's average voltage at 6 V (it is a 6 V motor on the 8.4 V battery bus).",
        "Stop the lift motor on either limit switch (both in series, normally closed, on one pin) and after a time-out "
        f"of about {round(res['lift']['lift_time_s'] * 1.5, 1)} s: the stall current is above the driver's rating.",
        ("Steering: no speed cap is needed for tipping at any bogie angle (worst case "
         f"{res['lateral']['high']['worst_tip_accel_mps2']} m/s^2 to tip, more than the {hi['grip_limited_decel_mps2']} "
         "m/s^2 the tyres can grip): the robot slides before it tips." if res["lateral"]["high"]["full_speed_up_to_deg"] == 90
         else "Steering: cap the speed by bogie angle with the forks raised and loaded ("
         + ", ".join(f"{k} deg: {v['speed_limit_mps']} m/s" for k, v in lat.items() if k != "0") + ")."),
        "Steering: turn the rear motors in opposite directions whenever the bogie angle changes, so the wheels roll "
        f"round (servo load {res['steering_servo']['motors_helping_kgcm']} kg.cm instead of "
        f"{res['steering_servo']['servo_alone_kgcm']} kg.cm dragging them)."]
    return res


def main():
    res = build()
    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text(json.dumps(res, indent=1), encoding="utf-8")
    for pos, t in res["tipping"].items():
        print(pos, {k: t[k] for k in ("com_behind_front_axle_mm", "static_margin", "max_static_load_g",
                                      "braking_tip_decel_mps2", "can_tip_on_hard_stop")})
    print("axle loads (high)", res["axle_loads"]["high"])
    print("lateral (high)", {k: v["speed_limit_mps"] for k, v in res["lateral"]["high"]["by_bogie_angle_deg"].items()},
          "worst tip", res["lateral"]["high"]["worst_tip_accel_mps2"])
    print("servo", res["steering_servo"])
    print("lift", res["lift"])
    for r in res["requirements_for_firmware"]:
        print("-", r)


if __name__ == "__main__":
    main()
