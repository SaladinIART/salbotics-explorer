"""Forklift pack checks (CP-11, D-021): tipping and lift drive, from the CAD masses and centres of mass.

    python sim/forklift_check.py
Reads cad/rover/out/rover_checks.json (base robot mass and centre of mass) and cad/rover/out/forklift_checks.json
(every pack part's mass and centre of mass with the forks low and raised). Writes sim/out/forklift_check.json.
Frame: x forward from the body centre, z up from the floor; the robot tips forward about the front wheels'
contact line (x = front axle).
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
}


def load(name):
    return json.loads((CAD / name).read_text(encoding="utf-8"))


def mass_points(base, fk, position, with_load=True, a=ASSUMPTIONS):
    """(mass kg, x m, z m) for the base robot, every pack part and the load."""
    pts = [(base["mass_g"]["robot_cad"] / 1000, base["com_mm"][0] / 1000, base["com_mm"][2] / 1000)]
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


def tipping(base, fk, position, a=ASSUMPTIONS):
    axle = 0.075                                       # front axle x (rover.json motor_mount.axle_x_mm)
    pts = mass_points(base, fk, position, True, a)
    m, x, z = centre(pts)
    restoring = sum(p[0] * (axle - p[1]) for p in pts if p[1] < axle)
    tipping_m = sum(p[0] * (p[1] - axle) for p in pts if p[1] >= axle)
    no_load = mass_points(base, fk, position, False, a)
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
    base, fk = load("rover_checks.json"), load("forklift_checks.json")
    res = {"evidence": "Calculated from the CAD masses and centres of mass; other inputs in 'assumptions'",
           "assumptions": ASSUMPTIONS, "cad_all_pass": fk["all_pass"], "pack_mass_g": fk["pack_mass_g"],
           "tipping": {pos: tipping(base, fk, pos) for pos in ("low", "high")}, "lift": lift(fk)}
    hi = res["tipping"]["high"]
    res["requirements_for_firmware"] = [
        f"With the forks raised and loaded, a hard stop over {hi['braking_tip_decel_mps2']} m/s^2 lifts the rear wheels: "
        f"ramp drive stops over at least {hi['stop_ramp_needed_s']} s from top speed while the forks are up "
        f"(an emergency stop may still be immediate)." if hi["can_tip_on_hard_stop"] else
        "Hard stops cannot tip the loaded robot (grip limits the deceleration first).",
        "Cap the lift motor's average voltage at 6 V (it is a 6 V motor on the 8.4 V battery bus).",
        "Stop the lift motor on either limit switch (both in series, normally closed, on one pin) and after a time-out "
        f"of about {round(res['lift']['lift_time_s'] * 1.5, 1)} s: the stall current is above the driver's rating."]
    return res


def main():
    res = build()
    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text(json.dumps(res, indent=1), encoding="utf-8")
    for pos, t in res["tipping"].items():
        print(pos, {k: t[k] for k in ("com_behind_front_axle_mm", "static_margin", "max_static_load_g",
                                      "braking_tip_decel_mps2", "can_tip_on_hard_stop")})
    print("lift", res["lift"])
    for r in res["requirements_for_firmware"]:
        print("-", r)


if __name__ == "__main__":
    main()
