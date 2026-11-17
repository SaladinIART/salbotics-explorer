"""CP-W1 of product/rover/PLAN.md (D-027 item 11): what must crawler 2B's adhesion module give to stay on a wall?

    python sim/crawler_adhesion.py   -> sim/out/crawler_adhesion.json and a printed summary

Owner (grill, CP-W1): a light inspection crawler of about 1.2 kg (the ESP32-S3 brain carrier, a small 2S pack, 2-4
N20-class gearmotors, the swappable adhesion module, 200 g for a camera or sensor); safety factor 2.5 against sliding
down a vertical wall and 2 against peeling off (the tether can tug it); the magnet plate sized for a 5 mm air gap on
2 mm steel (thin plate saturates); the fan for smooth walls with bumps under 2 mm.

Sums (first-order, every input labelled; the bench (CP-W4) measures the real module):
  1. the attraction the wall must give: against sliding (grip), and against peeling (the weight's moment about the
     lower axle, plus a tether tug at the rear);
  2. magnet plate: two pole blocks on a steel backing plate, flux across the air gap twice, limited by the magnet
     (a simple magnetic circuit with leakage) or by the wall's steel saturating between the poles; the lightest
     block size that gives the attraction; its pull at other gaps and on 5 mm steel;
  3. fan and skirt: the suction pressure on the skirt area, the leak under the skirt, the air power, the electric
     power, the run time on the pack and the noise; the skirt size that needs the least power within the footprint;
  4. the tether: a safety line rated against a short fall.
PLC view: a load-holding brake sized from the load, the lever arm and a safety factor, then a check that the brake
fits and what it costs to keep it on.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "sim" / "out"
G = 9.81
MU0 = 4e-7 * math.pi

A = {
    # the crawler
    "mass_kg": (1.2, "Owner (CP-W1): light inspection crawler, module and 200 g payload included"),
    "com_off_wall_mm": (45.0, "Assumption: centre of mass 45 mm off the wall (wheels, chassis plate, brain, pack)"),
    "wheelbase_mm": (150.0, "Assumption: 150 mm between the axles (W2 sets it)"),
    "footprint_mm": ((220.0, 180.0), "Assumption: the body's outline on the wall, length x width"),
    "tether_tug_n": (5.0, "Assumption: the tether can pull 5 N straight off the wall at the rear end"),
    # margins (owner)
    "sf_slide": (2.5, "Owner (CP-W1)"),
    "sf_peel": (2.0, "Owner (CP-W1)"),
    "grip_mu": (0.5, "Assumption: rubber on painted steel or glass, dry (owner: as recommended)"),
    "rolling_crr": (0.03, "Assumption: rubber tyre rolling resistance on a hard wall"),
    # magnet plate
    "gap_mm": (5.0, "Owner (CP-W1): 1 mm of paint plus clearance over welds"),
    "wall_t_mm": ((2.0, 5.0), "Owner (D-027 plan): 2-5 mm steel walls; sized on 2 mm"),
    "magnet_br_t": (1.40, "Supplier-published: N52 NdFeB remanence 1.42-1.47 T, taken low"),
    "leakage": (0.6, "Assumption: share of the magnet's flux that crosses the gap (side leakage, fringing)"),
    "wall_bsat_t": (1.5, "Assumption: mild steel worked to 1.5 T (saturates near 2 T), conservative"),
    "spread": (2.0, "Assumption: the flux in the wall spreads to twice the pole width between the poles"),
    "magnet_density": (7.5, "Supplier-published: NdFeB 7.4-7.6 g/cm3"),
    "steel_density": (7.85, "Supplier-published"),
    "backing_t_mm": (5.0, "Design: steel backing plate (keeper) 5 mm"),
    "pole_gap_mm": (15.0, "Design: space between the two pole blocks"),
    "frame_g": (40.0, "Assumption: the module's holder and screws"),
    # fan and skirt
    "skirt_gap_mm": (0.5, "Assumption: effective leak gap of a brush skirt over bumps under 2 mm"),
    "orifice_cd": (0.6, "Assumption: discharge coefficient of the leak under the skirt"),
    "air_density": (1.2, "Supplier-published: air at 20 C"),
    "fan_eff": (0.30, "Assumption: small ducted fan + brushless motor + ESC, air power over electric power"),
    "fan_max_pa": (2500.0, "Assumption: static pressure a 50-64 mm ducted fan reaches (listings 1.5-3 kPa)"),
    "pack_wh": (18.5, "Supplier-published: 2S 2,500 mAh Li-ion (7.4 V)"),
    "base_w": (4.0, "Assumption: brain, motors and sensors while the fan runs"),
    "fan_noise_dba": (85.0, "Assumption: small ducted fan at full power, at 1 m (listings 80-95 dB(A))"),
    "fan_module_g": (180.0, "Assumption: 64 mm ducted fan 60 g, ESC 20 g, skirt and frame 100 g"),
    # tether
    "fall_m": (0.3, "Design: slack the tether may have before it catches"),
    "catch_stretch_m": (0.03, "Assumption: rope and knot stretch that stops the fall"),
    "tether_rating_n": (1500.0, "Supplier-published: 2 mm Dyneema (UHMWPE) cord, about 150 kgf break"),
}
V = {k: v[0] for k, v in A.items()}


def needed_force():
    W = V["mass_kg"] * G
    slide = V["sf_slide"] * W / V["grip_mu"]
    # peel about the lower axle: the weight acts com_off_wall from the wall; the tether tugs off the wall at the rear
    # (the full wheelbase from the lower axle); the attraction acts at the module's centre (half the wheelbase)
    h, L = V["com_off_wall_mm"] / 1000, V["wheelbase_mm"] / 1000
    peel = V["sf_peel"] * (W * h + V["tether_tug_n"] * L) / (L / 2)
    need = max(slide, peel)
    drive = W + V["rolling_crr"] * need                    # climbing straight up
    return {"weight_n": round(W, 2), "slide_n": round(slide, 1), "peel_n": round(peel, 1), "need_n": round(need, 1),
            "governs": "sliding" if slide >= peel else "peeling", "climb_drive_n": round(drive, 2),
            "climb_grip_margin": round(V["grip_mu"] * need / drive, 2)}


def magnet_pull(w_mm, l_mm, tm_mm, gap_mm, wall_mm):
    """Two pole blocks w x l x tm (w across the gap direction... the strip's width), N-S on a steel keeper."""
    Ap = w_mm * l_mm * 1e-6                                # one pole face, m2
    b_mag = V["magnet_br_t"] * V["leakage"] * tm_mm / (tm_mm + 2 * gap_mm)   # flux crosses the gap twice
    phi_wall = V["wall_bsat_t"] * wall_mm * 1e-3 * V["spread"] * w_mm * 1e-3  # the wall carries the flux pole to pole
    b = min(b_mag, phi_wall / Ap)
    return b * b * Ap / MU0, b_mag > phi_wall / Ap         # both poles: 2 x B^2 A / (2 mu0)


def magnet_mass_g(w, l, tm):
    mag = 2 * w * l * tm / 1000 * V["magnet_density"]
    back = w * (2 * l + V["pole_gap_mm"]) * V["backing_t_mm"] / 1000 * V["steel_density"]
    return mag + back + V["frame_g"]


def magnet_design(need):
    best = None
    for tm in (5, 10, 15, 20):
        for w in range(10, 81, 5):
            for l in range(10, 61, 5):
                f, sat = magnet_pull(w, l, tm, V["gap_mm"], V["wall_t_mm"][0])
                if f < need:
                    continue
                m = magnet_mass_g(w, l, tm)
                if best is None or m < best["mass_g"]:
                    best = {"pole_w_mm": w, "pole_l_mm": l, "magnet_t_mm": tm, "mass_g": round(m, 1),
                            "pull_n": round(f, 1), "wall_saturated": sat,
                            "size_mm": [w, 2 * l + V["pole_gap_mm"], tm + V["backing_t_mm"]]}
    w, l, tm = best["pole_w_mm"], best["pole_l_mm"], best["magnet_t_mm"]
    best["pull_at_gap_n"] = {f"{g} mm": round(magnet_pull(w, l, tm, g, V["wall_t_mm"][0])[0], 1) for g in (3, 5, 8)}
    best["pull_on_5mm_steel_n"] = round(magnet_pull(w, l, tm, V["gap_mm"], V["wall_t_mm"][1])[0], 1)
    best["note"] = ("First-order magnetic circuit; magnet shops publish the pull of their assemblies at a gap: buy two "
                    "candidates and measure (CP-W4)")
    return best


def fan_design(need):
    best = None
    Lmax, Wmax = V["footprint_mm"]
    for sl in range(80, int(Lmax) + 1, 10):
        for sw in range(60, int(Wmax) + 1, 10):
            area = sl * sw * 1e-6
            dp = need / area
            if dp > V["fan_max_pa"]:
                continue
            leak = 2 * (sl + sw) * 1e-3 * V["skirt_gap_mm"] * 1e-3
            q = V["orifice_cd"] * leak * math.sqrt(2 * dp / V["air_density"])
            air_w = dp * q
            elec = air_w / V["fan_eff"]
            if best is None or elec < best["electric_w"]:
                best = {"skirt_mm": [sl, sw], "pressure_pa": round(dp), "flow_l_s": round(q * 1000, 1),
                        "air_w": round(air_w, 1), "electric_w": round(elec, 1)}
    t_h = V["pack_wh"] / (best["electric_w"] + V["base_w"])
    best.update({"run_time_min": round(t_h * 60, 1), "noise_dba_1m": V["fan_noise_dba"], "mass_g": V["fan_module_g"],
                 "note": "Smooth walls only; the leak gap sets the power: a skirt that seals better halves it"})
    return best


def tether():
    W = V["mass_kg"] * G
    peak = W * (1 + 2 * V["fall_m"] / V["catch_stretch_m"]) ** 0.5 + W   # energy into a linear stretch, plus weight
    return {"catch_peak_n": round(peak, 1), "rating_n": V["tether_rating_n"],
            "margin": round(V["tether_rating_n"] / peak, 1),
            "note": "A safety line held by a person or tied above, never a power cable carrying the load"}


def run():
    need = needed_force()
    mag = magnet_design(need["need_n"])
    fan = fan_design(need["need_n"])
    teth = tether()
    rec = {
        "first_module": "magnet",
        "why": (f"The magnet plate gives the {need['need_n']} N with no power and no noise and weighs "
                f"{mag['mass_g']} g; the fan needs about {fan['electric_w']} W ({fan['run_time_min']} min on the pack) "
                f"and is loud, and it only works on smooth walls."),
        "module_bay": {"size_mm": [120, 80], "mounting": "4 x M3 into heat-set inserts on the chassis plate",
                       "connector": "JST-XH 4P: battery +, ground, a PWM signal (fan ESC), a module-present pin",
                       "magnet_gap_set_by": "spacers between the module and the chassis plate (5 mm gap to the wall)",
                       "mass_limit_g": 250},
    }
    return {"inputs": {k: {"value": v[0], "source": v[1]} for k, v in A.items()}, "need": need, "magnet": mag,
            "fan": fan, "tether": teth, "recommendation": rec,
            "_note": "CP-W1 desk study: first-order sums with labelled inputs; nothing is bought"}


def main():
    res = run()
    OUT.mkdir(exist_ok=True)
    (OUT / "crawler_adhesion.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
    for k in ("need", "magnet", "fan", "tether", "recommendation"):
        print(k, json.dumps(res[k]))


if __name__ == "__main__":
    main()
