"""CP-B7 of product/rover/PLAN.md (D-032, optional): what would a self-transitioning crawler on magnetic wheels take?

    python sim/crawler_magwheel.py   -> sim/out/crawler_magwheel.json and a printed summary

CP-W3 found the belly-magnet Gecko cannot drive from the floor onto a wall: the magnet holds its nose to the floor.
The route it pointed to: the adhesion at each wheel (magnetic wheels) on two segments joined by a hinge, so the
front segment's wheels hold to the wall as soon as they touch it while the rear segment's still hold the floor.
First-order sizing, anchored on two published magnetic wheels (their pull per gram of wheel):
  1. the pull each wheel needs: on the wall (all four, safety factor 2.5) and in the corner (the front pair alone
     holds the robot, safety factor 1.5), on steel rims (grip 0.35);
  2. the wheel mass that gives it, for both anchors (the mass grows with the wheels, so it is solved, not guessed);
  3. the torque to roll a wheel off the floor onto the wall at the corner, against its own pull;
  4. the motor class, the robot's mass and a rough parts cost.
PLC view: sizing a magnetic chuck from the part's weight and a safety factor, then the actuator that can still
break it free.
"""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "sim" / "out"
G = 9.81

A = {
    "pull_per_g_low": (93.4 / 553.0, "Supplier-published (US Navy-funded report, DTIC ADA591109): a 100 mm wheel of 36 "
                                     "N52 magnets, 1.22 lb (553 g), 21 lbf (93.4 N)"),
    "pull_per_g_high": (289.4 / 1000.0, "Supplier-published (Magswitch MagWheel 150 spec sheet): 29.5 kg breakaway "
                                        "(289 N), 1 kg"),
    "grip_steel_mu": (0.35, "Assumption: steel rim on painted steel"),
    "sf_wall": (2.5, "Owner (CP-W1): sliding safety factor on the wall"),
    "sf_corner": (1.5, "Design (CP-W3): in the corner the front pair alone holds it"),
    "base_g": ({"segments_and_hinge": 220.0, "brain": 150.0, "pack": 107.0, "payload": 200.0, "wiring": 60.0,
                "motors": 4 * 90.0},
               "Assumption: two 3 mm aluminium segments with a hinge; the CP-B1 brain, pack, payload and wiring; four "
               "25 mm gearmotors (about 90 g each)"),
    "wheel_r_mm": (40.0, "Assumption: an 80 mm magnetic wheel"),
    "corner_lever": (0.3, "Assumption: rolling a wheel off one plate onto the other takes about 0.3 x pull x radius"),
    "motor_25d_kgcm": (10.0, "Assumption: a 25 mm 12 V metal gearmotor around 1:100, typical listings"),
    "n20_kgcm": (2.4, "Assumption (CP-W2): the Gecko's N20"),
    "magwheel_rm_per_100g": (40.0, "Assumption: a magnet-and-steel-disc wheel costs about RM 40 per 100 g to make"),
    "gecko_rm": (788.62, "Calculated (CP-B2): one Gecko's parts"),
}
V = {k: v[0] for k, v in A.items()}


def size(k_n_per_g):
    base = sum(V["base_g"].values())
    mu = V["grip_steel_mu"]
    # per wheel: max(wall: SF x W / mu / 4, corner: SF x W / mu / 2) = c x W, W from the total mass (g -> N)
    c = max(V["sf_wall"] / 4, V["sf_corner"] / 2) / mu
    # k m >= c g (base + 4 m) / 1000  ->  m (k - 4 c g / 1000) >= c g base / 1000
    denom = k_n_per_g - 4 * c * G / 1000
    if denom <= 0:
        return {"feasible": False}
    m = c * G * base / 1000 / denom
    total = base + 4 * m
    pull = k_n_per_g * m
    torque = V["corner_lever"] * pull * V["wheel_r_mm"] / 1000             # N.m
    kgcm = torque / G * 100
    return {"feasible": True, "wheel_g": round(m), "pull_per_wheel_n": round(pull, 1), "robot_g": round(total),
            "corner_torque_kgcm": round(kgcm, 1), "n20_enough": V["n20_kgcm"] >= 2 * kgcm,
            "motor_25d_margin": round(V["motor_25d_kgcm"] / kgcm, 2),
            "parts_rm": round(V["gecko_rm"] + 4 * m / 100 * V["magwheel_rm_per_100g"] + 150.0, 0)}


def run():
    lo, hi = size(V["pull_per_g_low"]), size(V["pull_per_g_high"])
    rec = (f"Possible as a heavier crawler: {hi['robot_g']}-{lo['robot_g']} g on four {hi['wheel_g']}-{lo['wheel_g']} g "
           f"magnetic wheels (the two published wheels differ by nearly 2 x in pull per gram), with 25 mm gearmotors "
           f"(the N20 is too weak to roll a wheel off the floor: {hi['corner_torque_kgcm']}-{lo['corner_torque_kgcm']} "
           f"kg.cm needed per wheel) and parts of about RM {hi['parts_rm']:.0f}-{lo['parts_rm']:.0f}. Before deciding: "
           "make or buy one magnetic wheel and measure its pull and the torque to roll it over an inside corner "
           "(add it to the CP-B4 rig). Keep the Gecko as it is; this would be a second model.")
    return {"inputs": {k: {"value": v[0], "source": v[1]} for k, v in A.items()}, "low_anchor": lo, "high_anchor": hi,
            "recommendation": rec, "_note": "CP-B7 desk study: first-order sizing on two published wheels"}


def main():
    r = run()
    OUT.mkdir(exist_ok=True)
    (OUT / "crawler_magwheel.json").write_text(json.dumps(r, indent=1), encoding="utf-8")
    print(json.dumps({k: r[k] for k in ("low_anchor", "high_anchor")}, indent=1))
    print(r["recommendation"])


if __name__ == "__main__":
    main()
