"""Which unknown matters most? (SWOT of 2026-12-29)

    python sim/e6_uncertainty.py   -> sim/out/e6_uncertainty.json and product/rover/E6_UNCERTAINTY.md   (about 10 s)

Nothing on Explorer 6 is measured, so every margin stands on assumed or published numbers. Here all of them vary at the same
time, inside a stated range, and the project's own sums (rover2_check.py, rover2_pivot.json) are repeated 40,000 times.
Two answers come out: how often each promise still holds, and how much of the doubt each single measurement would remove.

The share of runs that pass is NOT the chance that the real robot works: the ranges are Assumptions, and what the sums leave
out (dynamics, tyre shape, heat, mistakes in building) is left out here too. It is for choosing what to measure first.
PLC view: before ordering a drive you ask which unknown on the load sheet could change the choice, and measure that one.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sim"))
import rover2_check as K  # noqa: E402

OUT = ROOT / "sim" / "out" / "e6_uncertainty.json"
PAGE = ROOT / "product" / "rover" / "E6_UNCERTAINTY.md"
N, SEED, BINS = 40_000, 29, 20
KT = 1.40 / 3.0                                     # N.m per A, sim/e6_checks.py "kt_nm_a"

# name: (low, nominal, high, what it is, why this range, what settles it). Drawn from a triangle that peaks at the nominal.
# Every range is an Assumption; where the nominal comes from is in rover2_check.py and rover2_pivot.py.
INPUTS = {
    "mass": (0.97, 1.00, 1.15, "Robot's mass, against the CAD's", "it has only ever grown", "weigh the parts as they arrive (S8.1)"),
    "torque_per_amp": (0.75, 1.00, 1.10, "Wheel torque per amp", "the maker extrapolates the stall torque", "one wheel on the bench (S2.7)"),
    "current_limit": (0.90, 1.00, 1.00, "Current the driver really gives, of 3 A", "heat", "one wheel on the bench (S2.8)"),
    "grip_kerb": (0.50, 0.80, 1.00, "Tyre grip on a concrete kerb", "never measured; dust and wet lower it", "pull one wheel with a luggage scale"),
    "grip_grass": (0.35, 0.60, 0.80, "Tyre grip on short grass", "dry to damp", "pull one wheel with a luggage scale"),
    "rolling": (0.05, 0.10, 0.20, "Rolling resistance on grass", "small wheels sink in", "pull one loaded wheel over grass"),
    "efficiency": (0.30, 0.45, 0.55, "Motor and gearbox efficiency", "small brushed motors", "one wheel on the bench (S2.7)"),
    "pack": (0.75, 1.00, 1.05, "Energy the battery gives, against its label", "cheap cells, cold, age", "one timed discharge"),
    "bearing": (0.93, 1.00, 1.00, "Pivot bearing's strength, of 4.6 kN", "sellers list 4.3 to 4.6 kN", "the maker's own data sheet"),
    "shock": (2.00, 3.00, 4.50, "Hardest knock, in g", "3 is the design rule, not a measurement", "a phone on the body, or the robot's tilt sensor"),
}
PROMISES = {
    "kerb": "Climbs the 150 mm kerb, straight on",
    "slope": "Climbs a 20 degree grass slope",
    "runtime": "Runs at least 4 hours of a lab day",
    "bearing": "Rear pivot bearing keeps its 1.5 margin",
    "speed": "Reaches 0.5 m/s with 30 % in hand",
}


def draw(rng, n=N, inputs=None):
    return {k: rng.triangular(v[0], v[1], v[2] + 1e-9, n) for k, v in (inputs or INPUTS).items()}


def kerb_table(g, zc):
    """Smallest 'largest wheel torque' for the kerb, per newton of weight, against grip; infinite where no split of forces holds."""
    mus = np.linspace(INPUTS["grip_kerb"][0], INPUTS["grip_kerb"][2], 51)
    out = []
    for mu in mus:
        r = [K.climbable(g, K.A["step_mm"] / 1000, w, zc, mu, 0.5) for w in (0, 1, 2)]
        out.append(max(x[1] for x in r) * g["r"] if all(x[0] for x in r) else math.inf)
    return mus, np.array(out)


def base():
    """The robot as it stands: geometry, mass, centre of mass, and the present margins."""
    res = json.loads((ROOT / "sim/out/rover2_check.json").read_text(encoding="utf-8"))
    piv = json.loads((ROOT / "sim/out/rover2_pivot.json").read_text(encoding="utf-8"))
    q = res["geometry"]
    g = K.geometry(*(q[k] for k in GEOM))
    return res, g, min(c["margin"] for c in piv["bearings"]["rear"].values())


GEOM = ("wheel_d_mm", "rear_to_middle_mm", "middle_to_front_mm", "bogie_pivot_above_axle_mm", "tray_floor_z_mm")


def outcomes(x, res, g, rear):
    m = res["mass"]["total_g"] / 1000 * x["mass"]
    weight = m * K.G
    have = 3.0 * x["current_limit"] * KT * x["torque_per_amp"]
    mus, per_n = kerb_table(g, res["mass"]["com_z_mm"] / 1000)
    i = np.clip(np.searchsorted(mus, x["grip_kerb"], side="right") - 1, 0, len(mus) - 1)    # the lower grip: the careful side
    kerb = per_n[i] * weight <= have
    th = math.radians(K.A["slope_deg"])
    need = math.sin(th) + x["rolling"] * math.cos(th)
    slope = (need <= x["grip_grass"] * math.cos(th)) & (weight * need / 6 * g["r"] <= have)
    speed_nm = weight * K.A["crr_paving"] / 6 * g["r"]
    rpm = 150 * K.A["pack_v"] / 12.0
    top = rpm * (1 - speed_nm / (5.5 * KT * x["torque_per_amp"])) * math.pi * 2 * g["r"] / 60
    v_max = rpm * math.pi * 2 * g["r"] / 60
    du = K.A["duty"]
    watts = lambda v, crr: crr * weight * v / x["efficiency"] + 6 * 0.2 * (v / v_max) * K.A["pack_v"]
    power = du["drive_grass"] * watts(0.3, x["rolling"]) + du["drive_paving"] * watts(0.5, K.A["crr_paving"]) + 0.2
    hours = K.A["pack_v"] * K.A["pack_mah"] / 1000 * K.A["usable"] * x["pack"] / power
    margin = rear * x["bearing"] / (x["mass"] * x["shock"] / 3.0)
    return ({"kerb": kerb, "slope": slope, "runtime": hours >= 4.0, "bearing": margin >= 1.5, "speed": top * 0.7 >= 0.5},
            {"hours": hours, "margin": margin})


def share(x, ok):
    """How much of the doubt about ok (yes or no) goes away when x alone is known: 0 none, 1 all of it."""
    p = ok.mean()
    if p in (0.0, 1.0):
        return 0.0
    edges = np.quantile(x, np.linspace(0, 1, BINS + 1))
    b = np.clip(np.searchsorted(edges, x, side="right") - 1, 0, BINS - 1)
    left = sum((b == k).mean() * (ok[b == k].mean() - p) ** 2 for k in range(BINS) if (b == k).any())
    return max(0.0, left / (p * (1 - p)) - (BINS - 1) / len(x))


OTHER_RANGES = {                                    # would another guess change the order? name: {input: factor on (low side, high side)}
    "every range half as wide": {k: (0.5, 0.5) for k in INPUTS},
    "knocks between 2.5 and 3.5 g": {"shock": (0.5, 1 / 3)},
    "motors down to half their label": {"torque_per_amp": (2.0, 1.0)},
    "drivers down to 2 A": {"current_limit": (10 / 3, 1.0)},
}


def widen(factors):
    out = dict(INPUTS)
    for k, (lo, hi) in factors.items():
        v = INPUTS[k]
        out[k] = (v[1] - (v[1] - v[0]) * lo, v[1], v[1] + (v[2] - v[1]) * hi, *v[3:])
    return out


def least_grip(g, zc):
    """The grip under which no split of the wheel forces climbs the kerb, whatever the motors."""
    mus, per_n = kerb_table(g, zc)
    return float(mus[np.isfinite(per_n)][0])


def rank(ok, x, settles=None):
    """Each measurement's share of all the doubt that single measurements can remove; one test can settle several inputs."""
    tests = {}
    for k, v in INPUTS.items():
        t = v[5].split(" (")[0]
        for p in PROMISES:
            doubt = float(ok[p].mean() * (1 - ok[p].mean()))
            tests[t] = tests.get(t, 0.0) + (settles[p][k] if settles else share(x[k], ok[p])) * doubt
    total = sum(tests.values()) or 1.0
    return [{"test": t, "share_of_what_can_be_settled": round(float(v / total), 3)} for t, v in sorted(tests.items(), key=lambda q: -q[1])]


def run():
    res, g, rear = base()
    one = {k: np.array([v[1]]) for k, v in INPUTS.items()}
    now, extra = outcomes(one, res, g, rear)
    x = draw(np.random.default_rng(SEED))
    ok, _ = outcomes(x, res, g, rear)
    out = {"_label": "Calculated from Assumption ranges; for choosing what to measure first, not a prediction of success",
           "runs": N, "seed": SEED, "at_nominal": {k: bool(v[0]) for k, v in now.items()},
           "nominal_hours": round(float(extra["hours"][0]), 1), "nominal_rear_margin": round(float(extra["margin"][0]), 2),
           "pass_share": {k: round(float(v.mean()), 3) for k, v in ok.items()},
           "all_pass_share": round(float(np.logical_and.reduce(list(ok.values())).mean()), 3),
           "settles": {p: {k: round(share(x[k], ok[p]), 3) for k in INPUTS} for p in PROMISES},
           "ranges": {k: v[:3] for k, v in INPUTS.items()}}
    out["what_to_measure_first"] = rank(ok, x, out["settles"])
    out["least_kerb_grip"] = round(least_grip(g, res["mass"]["com_z_mm"] / 1000), 2)
    out["least_slope_grip"] = round(math.tan(math.radians(K.A["slope_deg"])) + K.A["crr_grass"], 2)
    out["other_ranges"] = {}
    for name, f in OTHER_RANGES.items():
        y = draw(np.random.default_rng(SEED), inputs=widen(f))
        o2, _ = outcomes(y, res, g, rear)
        out["other_ranges"][name] = {"pass_share": {k: round(float(v.mean()), 3) for k, v in o2.items()}, "first": rank(o2, y)[:3]}
    return out


def page(o):
    pc = lambda v: f"{v * 100:.0f} %"
    L = ["# Explorer 6: which unknown matters most?", "",
         "Generated by `sim/e6_uncertainty.py`; do not edit by hand. **Calculated from Assumption ranges.**", "",
         "Nothing is measured yet, so every margin stands on published or assumed numbers. Here they all vary at the same time and the",
         f"project's own sums are repeated {o['runs']:,} times. **The shares below are not the chance that the real robot works.** The ranges",
         "are assumptions, and building mistakes, heat and dynamics are not in them. They answer one question: what to measure first?", "",
         "## Does each promise survive the doubt?", "",
         "| Promise | With today's numbers | Runs that still pass | What decides it |", "|---|---|---|---|"]
    for p, text in PROMISES.items():
        top = sorted(o["settles"][p].items(), key=lambda q: -q[1])[:2]
        why = ", ".join(f"{INPUTS[k][3].split(',')[0].lower()} ({pc(v)} of the doubt)" for k, v in top if v >= 0.05) or "nothing in these ranges"
        L.append(f"| {text} | {'passes' if o['at_nominal'][p] else 'fails'} | {pc(o['pass_share'][p])} | {why} |")
    L += ["", f"All five together: {pc(o['all_pass_share'])} of the runs.", "", "## What to measure first", "",
          "| Order | Measurement | Share of the doubt it settles |", "|---|---|---|"]
    L += [f"| {i} | {t['test'][0].upper() + t['test'][1:]} | {pc(t['share_of_what_can_be_settled'])} |"
          for i, t in enumerate(o["what_to_measure_first"], 1)]
    L += ["", "- **Grip has a cliff.** Below a grip of about " + f"{o['least_kerb_grip']} no motor gets the robot over the 150 mm kerb, because the wheels",
          f"  slip whatever the torque. The 20 degree grass slope needs about {o['least_slope_grip']}. Test it first: [BENCH_GRIP.md](BENCH_GRIP.md).",
          "- **Knocks** can only be measured on a robot that drives. A bearing under its 1.5 margin has less in hand; it does not break at 1.49.",
          "- **The motor test stays necessary.** It also proves the encoder, the driver, the heat and the control program, which these sums",
          "  take for granted. It is simply not where the doubt about climbing sits.", "", "## Would other guesses change the order?", "",
          "| If instead | First | Second | Third |", "|---|---|---|---|"]
    for name, v in o["other_ranges"].items():
        L.append(f"| {name} | " + " | ".join(f"{t['test']} ({pc(t['share_of_what_can_be_settled'])})" for t in v["first"]) + " |")
    L += ["", "## The ranges", "", "| Unknown | Low | Today | High | Why this range |", "|---|---|---|---|---|"]
    L += [f"| {v[3]} | {v[0]:g} | {v[1]:g} | {v[2]:g} | {v[4]} (Assumption) |" for v in INPUTS.values()]
    return "\n".join(L) + "\n"


def main():
    o = run()
    OUT.write_text(json.dumps(o, indent=1) + "\n", encoding="utf-8", newline="\n")
    PAGE.write_text(page(o), encoding="utf-8", newline="\n")
    print(json.dumps({k: o[k] for k in ("at_nominal", "nominal_hours", "nominal_rear_margin", "pass_share", "all_pass_share",
                                        "what_to_measure_first")}, indent=1))


if __name__ == "__main__":
    main()
