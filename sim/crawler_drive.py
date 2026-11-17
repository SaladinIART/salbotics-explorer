"""CP-W2 of product/rover/PLAN.md (D-027 item 11): four wheels or two tracks for crawler 2B?

    python sim/crawler_drive.py   -> sim/out/crawler_drive.json and a printed summary

Owner (grill, CP-W2): the crawler must drive over a 3 mm weld bead or plate lap on a steel wall. It carries the
CP-W1 magnet plate (60.6 N at a 5 mm gap) under its belly; the drive must hold that gap, cross the weld, climb and
turn on the spot. Compared, each first-order with labelled inputs:
  1. seam: a driven wheel pressed onto the wall climbs a step only up to r (1 - cos phi), tan phi = grip; a track
     climbs with its raised front;
  2. magnet gap over the weld: the gap grows while the weld lifts the running gear (wheels: one axle, so the module
     rises half the weld; a rigid track bottom riding on the weld: the whole weld), and the pull and the sliding
     safety factor drop with it; the weld passing under the module must still clear it;
  3. turning on the spot (skid steer): the drive force each side needs over what the grip gives;
  4. climbing torque per motor against an N20-class gearmotor, and the top speed;
  5. mass and parts.
PLC view: choose the conveyor (rollers or a belt) from the load, the joints in the floor and the turns.
"""
from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "sim" / "out"
_spec = importlib.util.spec_from_file_location("crawler_adhesion", ROOT / "sim" / "crawler_adhesion.py")
W1 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(W1)
ADH = json.loads((OUT / "crawler_adhesion.json").read_text(encoding="utf-8"))
G = 9.81

A = {
    "seam_mm": (3.0, "Owner (CP-W2): a 3 mm weld bead or plate lap"),
    "grip_mu": (W1.V["grip_mu"], "Assumption (CP-W1): rubber on painted steel"),
    "mass_kg": (W1.V["mass_kg"], "Owner (CP-W1)"),
    "attraction_n": (ADH["magnet"]["pull_n"], "Calculated (CP-W1): the magnet plate at its 5 mm gap"),
    "gap_mm": (W1.V["gap_mm"], "Owner (CP-W1)"),
    "wheelbase_mm": (W1.V["wheelbase_mm"], "Assumption (CP-W1)"),
    "track_width_mm": (150.0, "Assumption: left to right running-gear centres (180 mm wide body)"),
    "wheel_d_choices_mm": ((40, 50, 60, 65, 80), "Supplier-published: common rubber robot wheel sizes"),
    "wheel_g": (25.0, "Assumption: one 60 mm rubber wheel with hub"),
    "track_contact_mm": (150.0, "Design: track ground contact as long as the wheelbase"),
    "track_front_lift_mm": (15.0, "Assumption: the track's raised front (idler above the contact line)"),
    "track_sprocket_r_mm": (15.0, "Assumption: small rubber track sprocket"),
    "track_set_g": (70.0, "Assumption: one rubber track with its sprocket and idlers"),
    "motor_g": (12.0, "Supplier-published: N20 gearmotor with encoder, about 10-12 g"),
    "bracket_g": (8.0, "Assumption: a printed or bent motor bracket"),
    "crr_wheel": (W1.V["rolling_crr"], "Assumption (CP-W1)"),
    "crr_track": (0.06, "Assumption: rubber track, internal losses double the rolling resistance"),
    "lateral_k_wheel": (0.6, "Assumption: a small round patch scrubs sideways at about 0.6 of the full grip"),
    "lateral_k_track": (0.9, "Assumption: a long track resists sideways sliding at about 0.9 of the full grip"),
    "n20_stall_kgcm": (2.4, "Assumption: N20 1:150 at 6 V, typical listing (check at CP-W4)"),
    "n20_rpm": (100.0, "Assumption: N20 1:150 at 6 V, no load"),
    "torque_margin_min": (2.0, "Design: a motor runs at under half its stall torque climbing"),
    "crossing_sf_min": (1.5, "Design: the sliding safety factor may dip to 1.5 for the moment it crosses a weld"),
}
V = {k: v[0] for k, v in A.items()}
MAG = ADH["magnet"]


def pull_at(gap_mm):
    return W1.magnet_pull(MAG["pole_w_mm"], MAG["pole_l_mm"], MAG["magnet_t_mm"], gap_mm, W1.V["wall_t_mm"][0])[0]


def wheels():
    mu, h = V["grip_mu"], V["seam_mm"]
    k = 1.0 - 1.0 / math.sqrt(1.0 + mu * mu)                    # step climbable per unit radius
    d = next(dd for dd in V["wheel_d_choices_mm"] if dd / 2 * k >= h)
    W = V["mass_kg"] * G
    rise = h / 2                                                # one axle on the weld: the module rises half of it
    f = pull_at(V["gap_mm"] + rise)
    drive = W + V["crr_wheel"] * V["attraction_n"]
    torque = drive / 4 * d / 2000                               # N.m per motor, 4 driven wheels
    ratio = V["lateral_k_wheel"] * V["wheelbase_mm"] / V["track_width_mm"]
    mass = 4 * (V["wheel_g"] + V["motor_g"] + V["bracket_g"])
    return {"wheel_d_mm": d, "max_step_mm": round(d / 2 * k, 1), "motors": 4,
            "weld_rise_mm": rise, "pull_on_weld_n": round(f, 1), "sliding_sf_on_weld": round(mu * f / W, 2),
            "weld_clearance_mm": V["gap_mm"] - h,
            "turn_ratio": round(ratio, 2), "turns_on_spot": ratio < 1.0,
            "torque_kgcm": round(torque / G * 100, 2), "torque_margin": round(V["n20_stall_kgcm"] / (torque / G * 100), 2),
            "top_speed_mps": round(V["n20_rpm"] / 60 * math.pi * d / 1000 * 0.85, 2), "mass_g": mass}


def tracks():
    mu, h = V["grip_mu"], V["seam_mm"]
    W = V["mass_kg"] * G
    rise = h                                                    # a rigid bottom riding on the weld: all of it
    f = pull_at(V["gap_mm"] + rise)
    drive = W + V["crr_track"] * V["attraction_n"]
    torque = drive / 2 * V["track_sprocket_r_mm"] / 1000
    ratio = V["lateral_k_track"] * V["track_contact_mm"] / (2 * V["track_width_mm"])
    mass = 2 * (V["track_set_g"] + V["motor_g"] + V["bracket_g"])
    return {"max_step_mm": V["track_front_lift_mm"], "motors": 2,
            "weld_rise_mm": rise, "pull_on_weld_n": round(f, 1), "sliding_sf_on_weld": round(mu * f / W, 2),
            "weld_clearance_mm": V["gap_mm"] - h,
            "turn_ratio": round(ratio, 2), "turns_on_spot": ratio < 1.0,
            "torque_kgcm": round(torque / G * 100, 2), "torque_margin": round(V["n20_stall_kgcm"] / (torque / G * 100), 2),
            "top_speed_mps": round(V["n20_rpm"] / 60 * 2 * math.pi * V["track_sprocket_r_mm"] / 1000 * 0.85, 2),
            "mass_g": mass}


def ok(o):
    return {"seam": o["max_step_mm"] >= V["seam_mm"], "gap_on_weld": o["sliding_sf_on_weld"] >= V["crossing_sf_min"],
            "weld_clears_module": o["weld_clearance_mm"] > 0, "turns": o["turns_on_spot"],
            "torque": o["torque_margin"] >= V["torque_margin_min"]}


def run():
    w, t = wheels(), tracks()
    w["checks"], t["checks"] = ok(w), ok(t)
    w_ok, t_ok = all(w["checks"].values()), all(t["checks"].values())
    if w_ok and (not t_ok or w["mass_g"] <= t["mass_g"]):
        pick = "wheels"
        why = (f"Four {w['wheel_d_mm']} mm wheels pass every check: they climb the {V['seam_mm']:.0f} mm weld, keep "
               f"the sliding safety factor at {w['sliding_sf_on_weld']} while one axle is on it (tracks drop to "
               f"{t['sliding_sf_on_weld']}: a rigid track lifts the whole magnet), turn on the spot "
               f"(ratio {w['turn_ratio']}), run faster ({w['top_speed_mps']} m/s against {t['top_speed_mps']}) and use "
               f"common parts (N20 motors, robot wheels). But they climb only {w['max_step_mm']} mm: a taller seam "
               f"needs bigger wheels or the tracks, which climb {t['max_step_mm']:.0f} mm.")
    elif t_ok:
        pick = "tracks"
        why = "Tracks pass every check and the wheels do not."
    else:
        pick = "neither"
        why = "Neither passes every check: see the failing checks."
    return {"inputs": {k: {"value": v[0], "source": v[1]} for k, v in A.items()}, "wheels": w, "tracks": t,
            "recommendation": {"pick": pick, "why": why},
            "_note": "CP-W2 desk study: first-order sums with labelled inputs; nothing is bought"}


def main():
    r = run()
    OUT.mkdir(exist_ok=True)
    (OUT / "crawler_drive.json").write_text(json.dumps(r, indent=1), encoding="utf-8")
    for k in ("wheels", "tracks", "recommendation"):
        print(k, json.dumps(r[k]))


if __name__ == "__main__":
    main()
