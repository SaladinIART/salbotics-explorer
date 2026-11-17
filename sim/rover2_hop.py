"""CP-R14 of product/rover/PLAN.md (D-030): is a hop module worth fitting to rover 2A?

    python sim/rover2_hop.py   -> sim/out/rover2_hop.json and a printed summary

The owner's case (grill, D-030): an optional module in the tray's centre throws the rover up when its belly is stuck
on something (high-centred): a foot flush with the floor is fired down 60 mm by springs; a snail cam on a worm
gearmotor winds the springs and its drop releases them (reversing the cam lets them down gently). The hop's goal: at
the end of the foot's stroke the rover still rises 50 mm more, so the belly ends up 110 mm above what it stood on.

Sums, all quasi-static or simple energy and impulse (PLC view: size the spring like a pneumatic cylinder's air
charge, then check what the landing does to everything it lands on):
  1. spring energy with losses; the spring rate and preload that still push at 1.5 x weight at the end of stroke;
  2. two compression springs (wire, coils, solid and free lengths, stress) and whether they fit the 78 mm tray;
  3. snail cam torque and the worm motor; winding time;
  4. pitch spin from the foot being off the centre of mass;
  5. landing: speed, peak force through the tyres, the load on each wheel, the knee actuators, the bearings, the arms
     and the electronics;
  6. finger safety;
  7. where the rover lands (a straight-up hop lands where it took off).
"""
from __future__ import annotations

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "sim" / "out"
CAD = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
_hop_cad = ROOT / "cad" / "rover" / "out" / "rover2_hop_checks.json"
HOPCAD = json.loads(_hop_cad.read_text(encoding="utf-8")) if _hop_cad.exists() else None
G = 9.81

A = {
    "rover_g": (CAD["mass"]["total_g"], "Calculated (CP-R7 CAD, cad/rover/out/rover2_checks.json)"),
    "module_g": ((HOPCAD["module_g"], "Calculated (CP-R14 concept CAD)") if HOPCAD else
                 (650.0, "Assumption: springs, rods, bushings, plates, cam, worm motor, foot (CAD replaces it)")),
    "stroke_mm": (60.0, "Owner (D-030): 60 mm foot stroke, flush with the floor when cocked"),
    "flight_mm": (50.0, "Owner (D-030): the rover rises 50 mm more after the stroke"),
    "efficiency": (0.65, "Assumption: spring to rover; losses in the springs' own mass, the cam drop, foot-pad and "
                         "body flex, and the linkage's wheels swinging down (typical small jumpers 0.5-0.8)"),
    "end_force_x_weight": (1.5, "Design: the springs still push 1.5 x the weight at the end of the stroke"),
    "springs": (2, "Design: one on each guide rod"),
    "wire_d_mm": (3.5, "Design: first guess, music wire (the sums then search 2.5-6 mm)"),
    "coil_d_mm": (20.0, "Design: first guess, mean coil diameter (the sums then search 12-45 mm)"),
    "shear_g_mpa": (79000.0, "Supplier-published: spring steel shear modulus"),
    "wire_uts_mpa": (2000.0, "Supplier-published: music wire about 3.5 mm, about 2,000 MPa"),
    "allow_shear_frac": (0.45, "Design: allowed shear 45 % of UTS (static, set springs)"),
    "solid_margin_mm": (5.0, "Design: cocked length at least 5 mm over solid"),
    "tray_inside_mm": (CAD["inputs"]["body_h_mm"]["value"] - 2 * CAD["inputs"]["steel_t_mm"]["value"],
                       "Calculated: tray height less floor and deck"),
    "plates_mm": (16.0, "Design: base plate, carriage and top plate, 4 mm aluminium, plus 4 mm of nuts"),
    "cam_turn_deg": (330.0, "Design: the snail cam lifts over 330 deg, then drops over 30 deg"),
    "cam_eff": (0.8, "Assumption: roller follower on the cam"),
    "motor_rpm": (10.0, "Assumption: 12 V worm gearmotor (JGY-370 class), 10 rpm output"),
    "motor_stall_kgcm": (70.0, "Assumption: JGY-370 class 10 rpm stall torque from typical listings (check at CP-R11)"),
    "radius_of_gyration_m": (0.16, "Assumption: pitch radius of gyration of the rover (about a 620 x 280 mm box)"),
    "tyre_rate_n_mm": (20.0, "Assumption: one 130 mm crawler tyre with foam insert, radial rate"),
    "knee_force_rated_n": (CAD["inputs"]["actuator"]["value"]["force_n"], "Supplier-published (CP-R7): L16 dynamic"),
    "knee_force_static_n": (250.0, "Supplier-published: L16 static load (Zenode listing, check the datasheet)"),
    "bearing_c0_n": (590.0, "Assumption: F688ZZ static load rating (typical catalogues 0.5-0.7 kN)"),
    "alu_yield_mpa": (193.0, "Supplier-published: 5052-H32 yield"),
    "electronics_g_limit": (30.0, "Assumption: boards, connectors and cells on standoffs ride 30 g shocks"),
    "finger_j": (10.0, "Assumption: above about 10 J a released spring mechanism can break a finger (treat as a "
                       "hazard needing a guard and interlocks)"),
    "foot_x_mm": ((HOPCAD["foot_x_mm"], "Calculated (CP-R14 concept CAD)") if HOPCAD else
                  (-8.0, "Design: foot at the front end of the free bay, near the centre of mass")),
    "com_x_mm": ((HOPCAD["com_x_with_module_mm"], "Calculated (CP-R14 concept CAD)") if HOPCAD else
                 (CAD["mass"]["com_x_with_allowances_mm"], "Calculated (CP-R7 CAD, without the module)")),
}
V = {k: v[0] for k, v in A.items()}


def energy():
    m = (V["rover_g"] + V["module_g"]) / 1000
    s, h = V["stroke_mm"] / 1000, V["flight_mm"] / 1000
    v0 = math.sqrt(2 * G * h)
    work = m * G * s + 0.5 * m * v0 * v0                       # lift during the stroke + speed at its end
    e = work / V["efficiency"]
    f_end = V["end_force_x_weight"] * m * G
    # E = F_end * s + k s^2 / 2 (spring force falls linearly from F_end + k s to F_end)
    k = (e - f_end * s) / (s * s / 2)
    return {"mass_kg": round(m, 3), "takeoff_speed_mps": round(v0, 2), "work_j": round(work, 2),
            "stored_j": round(e, 2), "rate_n_mm": round(k / 1000, 2), "end_force_n": round(f_end, 1),
            "peak_force_n": round(f_end + k * s, 1), "preload_mm": round(f_end / k * 1000, 1)}


def spring_design(en, d, D):
    n = V["springs"]
    k1, fpk = en["rate_n_mm"] / n, en["peak_force_n"] / n
    rate_per_coil = V["shear_g_mpa"] * d ** 4 / (8 * D ** 3)
    coils = rate_per_coil / k1
    c = D / d
    wahl = (4 * c - 1) / (4 * c - 4) + 0.615 / c
    tau = wahl * 8 * fpk * D / (math.pi * d ** 3)
    solid = (coils + 2) * d
    cocked = solid + V["solid_margin_mm"]
    free = cocked + en["preload_mm"] + V["stroke_mm"]
    fired = free - en["preload_mm"]
    room = V["tray_inside_mm"] - V["plates_mm"]
    top = max(cocked + V["stroke_mm"], fired)                   # top plate above the base: carriage up + cocked spring
    return {"wire_d_mm": d, "coil_d_mm": D, "per_spring_rate_n_mm": round(k1, 2), "per_spring_peak_n": round(fpk, 1), "active_coils": round(coils, 1),
            "shear_mpa": round(tau, 0), "shear_allowed_mpa": round(V["allow_shear_frac"] * V["wire_uts_mpa"], 0),
            "stress_ok": tau <= V["allow_shear_frac"] * V["wire_uts_mpa"],
            "solid_mm": round(solid, 1), "cocked_mm": round(cocked, 1), "fired_mm": round(fired, 1),
            "free_mm": round(free, 1), "room_in_tray_mm": round(room, 1),
            "top_plate_above_base_mm": round(top, 1),
            "tower_above_deck_mm": round(max(0.0, top - room), 1),
            "note": "Calculated: the carriage rises 60 mm when cocked, so the top plate sits a stroke plus the fired "
                    "spring above the base; what does not fit inside the tray stands on the deck as a tower"}


def springs(en):
    """The shortest pair of springs that keeps the stress allowed: wire 2.5-6 mm, coil 12-45 mm across (spring index
    4-12, the usual making range). The owner's first guess (3.5 / 20 mm) is reported too."""
    best = None
    for d10 in range(25, 61, 5):
        for D in range(12, 46):
            d = d10 / 10
            if not 4 <= D / d <= 12:
                continue
            r = spring_design(en, d, float(D))
            if r["stress_ok"] and r["active_coils"] >= 3 and (best is None or r["free_mm"] < best["free_mm"]):
                best = r
    best["first_guess"] = {k: spring_design(en, V["wire_d_mm"], V["coil_d_mm"])[k] for k in ("active_coils", "free_mm")}
    return best


def cam(en):
    turn = math.radians(V["cam_turn_deg"])
    dr = V["stroke_mm"] / turn                                 # mm per rad
    t = en["peak_force_n"] * dr / 1000 / V["cam_eff"]          # N.m at the cocked end
    t_kgcm = t / G * 100
    return {"lift_mm_per_rad": round(dr, 2), "torque_peak_nm": round(t, 2), "torque_peak_kgcm": round(t_kgcm, 1),
            "motor_stall_kgcm": V["motor_stall_kgcm"], "margin": round(V["motor_stall_kgcm"] / t_kgcm, 2),
            "wind_time_s": round(V["cam_turn_deg"] / 360 * 60 / V["motor_rpm"], 1)}


def pitch(en):
    m = en["mass_kg"]
    e = (V["foot_x_mm"] - V["com_x_mm"]) / 1000
    impulse = m * en["takeoff_speed_mps"]                      # the push's vertical impulse (excluding weight)
    i = m * V["radius_of_gyration_m"] ** 2
    w = impulse * abs(e) / i
    t_flight = 2 * en["takeoff_speed_mps"] / G
    return {"foot_off_com_mm": round(e * 1000, 1), "spin_rad_s": round(w, 2), "flight_s": round(t_flight, 3),
            "pitch_at_landing_deg": round(math.degrees(w * t_flight), 1)}


def landing(en):
    m = en["mass_kg"]
    drop = (V["stroke_mm"] + V["flight_mm"]) / 1000             # the belly falls back from 110 mm (worst: wheels
    v = math.sqrt(2 * G * drop)                                # did not touch first)
    k = 6 * V["tyre_rate_n_mm"] * 1000
    f = v * math.sqrt(k * m) + m * G                           # mass on a spring, plus the weight
    g = f / (m * G)
    per_wheel = f / 6
    static_wheel = m * G / 6
    knee_static = CAD["knee_lift"]["actuator"]["force_max_n"]
    knee = knee_static * per_wheel / static_wheel
    brg = 3 * per_wheel / 2                                    # a rocker pivot carries a side's 3 wheels, 2 bearings
    arm_m = per_wheel * abs(CAD["layout_mm"]["axles_x"]["R"]) / 1000          # N.m at the rear arm root
    z = CAD["inputs"]["alu_t_mm"]["value"] * 40.0 ** 2 / 6                     # 40 x 4 mm arm, in-plane bending
    sig = arm_m * 1000 / z
    return {"landing_speed_mps": round(v, 2), "peak_force_n": round(f, 0), "peak_g": round(g, 1),
            "per_wheel_n": round(per_wheel, 0), "x_static": round(per_wheel / static_wheel, 1),
            "knee_actuator_n": round(knee, 0), "knee_rated_dynamic_n": V["knee_force_rated_n"],
            "knee_rated_static_n": V["knee_force_static_n"], "knee_ok": knee <= V["knee_force_static_n"],
            "pivot_bearing_n": round(brg, 0), "bearing_c0_n": V["bearing_c0_n"], "bearing_ok": brg <= V["bearing_c0_n"],
            "rear_arm_stress_mpa": round(sig, 0), "arm_ok": sig * 1.5 <= V["alu_yield_mpa"],
            "electronics_ok": g <= V["electronics_g_limit"],
            "note": "Calculated: six tyres as one spring, no damping (the dampers act on the bogies only); worst case"}


def run():
    en = energy()
    sp = springs(en)
    cm = cam(en)
    pt = pitch(en)
    ld = landing(en)
    hazard = en["stored_j"] > V["finger_j"]
    findings = []
    if hazard:
        findings.append(f"stores {en['stored_j']} J, over the {V['finger_j']:.0f} J finger rule: needs a guard, a "
                        "'cock only to fire' rule and an unwind command")
    tower = HOPCAD["tower_above_deck_mm"] if HOPCAD else sp["tower_above_deck_mm"]
    if tower > 0:
        findings.append(f"the springs need a tower {tower} mm above the deck"
                        + (" (concept CAD)" if HOPCAD else " (sums; the CAD measures it exactly)"))
    if HOPCAD and HOPCAD["clashes"]:
        findings.append("the cam, lever and motor do not fit the freed bay: they run into "
                        + ", ".join(sorted({k.split("/")[1] for k in HOPCAD["clashes"]}))
                        + " (concept CAD): the packs would have to move as well")
    if not ld["knee_ok"]:
        findings.append(f"landing puts about {ld['knee_actuator_n']:.0f} N on each knee actuator (L16: "
                        f"{V['knee_force_static_n']:.0f} N static): the knees need a mechanical lock or end stop")
    if not ld["bearing_ok"]:
        findings.append("the rocker pivot bearings see more than their static rating on landing")
    findings.append("a straight-up hop lands where it took off: the wheels are back in the same ruts, so it frees "
                    "the rover only if the hop is angled or the wheels drive the moment they land")
    worth = not hazard and tower <= 0 and ld["knee_ok"] and not (HOPCAD and HOPCAD["clashes"])
    rec = ("Worth a prototype." if worth else
           "Not worth fitting to 2A now. The knees already raise the belly 29 mm with the wheels loaded and driving, "
           "and the inchworm (CP-R10) moves the wheels out of their ruts; the hop adds stored energy in a student "
           "kit, a module that does not fit the bay, a tower on the deck and landing loads the knees cannot take, for a jump that lands in the same "
           "place. Keep it as a research variant: revisit with an angled foot and a knee lock if field tests "
           "(CP-R12) show the knees and inchworm still get stuck.")
    return {"inputs": {k: {"value": v[0], "source": v[1]} for k, v in A.items()}, "energy": en, "springs": sp,
            "cam": cm, "pitch": pt, "landing": ld, "finger_hazard": hazard, "findings": findings,
            "worth_fitting": worth, "recommendation": rec,
            "_note": "CP-R14 desk study: quasi-static and energy sums with labelled inputs; nothing is built"}


def main():
    res = run()
    OUT.mkdir(exist_ok=True)
    (OUT / "rover2_hop.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
    for k in ("energy", "springs", "cam", "pitch", "landing"):
        print(k, res[k])
    print("findings:")
    for f in res["findings"]:
        print(" -", f)
    print(res["recommendation"])


if __name__ == "__main__":
    main()
