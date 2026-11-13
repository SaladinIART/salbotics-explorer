"""Rover (modular steel robot kit) base sizing, CP-1 of product/rover/PLAN.md (D-021).

    python sim/rover_sizing.py   -> sim/out/rover_sizing.json and a printed summary

Reads cad/rover/rover.json. Every result is Calculated from the values in that file, most of which are Assumptions
until CP-2 (CAD), CP-4 (parts) and CP-9 (bench) replace them. PLC view: this is sizing a drive from the load
cases, once per configuration, the way you would pick a motor and breaker for a conveyor.

Load cases per wheel (4 wheels, all driven, skid steering):
- Ramp: climb `ramp_deg` at steady speed with rolling resistance.
- Acceleration: `accel_m_s2` on the flat.
- Point turn: each wheel slides sideways against tyre friction. Resisting moment = mu * m * g * a
  (a = half wheelbase); the wheels push with lever arm b (half track), so each wheel needs
  F = mu * m * g * a / (4 * b). It cannot push more than its own grip mu * m * g / 4, so a point turn only works
  when a <= b (wheelbase <= track).
- Steered turn (forklift setup, D-024): the rear bogie steers, so every wheel rolls on its own circle and nothing
  scrubs: each wheel only pushes against rolling resistance, F = crr * m * g / 4.
Design torque = worst case x mass_stress x dynamic. Required stall torque = design torque x gate_margin
(same factors as the earlier test bed Gate A).
"""
from __future__ import annotations

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SPEC = json.loads((ROOT / "cad" / "rover" / "rover.json").read_text(encoding="utf-8"))
OUT = ROOT / "sim" / "out"
G = 9.81
KGCM_PER_NM = 1 / 0.0980665

CONFIGS = {
    "base": [],
    "base_line_follower": ["line_follower"],
    "base_remote_control": ["remote_control"],
    "base_forklift_loaded": ["forklift", "forklift_load", "steering"],
}
STEERED = {"base_forklift_loaded"}         # D-024: the forklift pack always steers with the rear bogie


def body_mass_g(spec=SPEC, material: str | None = None) -> float:
    """Body panels' mass for a material (default: the spec's material). Calculated from panel areas."""
    mat = spec["materials"][material or spec["body"]["material"]]
    g_per_mm2 = mat["thickness_mm"] * mat["density_g_cm3"] / 1000.0
    total = 0.0
    for p in spec["body"]["panels"]:
        total += p["w"] * p["h"] * p["count"] * (1 - p["cutout_fraction"]) * g_per_mm2
    return total


def cad_body_mass_g(spec=SPEC, material: str | None = None) -> float:
    """Body mass from CAD when CP-2 has written it (other materials scaled by thickness x density), else the
    panel estimate."""
    cad = spec["body"].get("cad_mass_g")
    if cad is None:
        return body_mass_g(spec, material)
    base = spec["materials"][spec["body"]["material"]]
    mat = spec["materials"][material or spec["body"]["material"]]
    return cad * (mat["thickness_mm"] * mat["density_g_cm3"]) / (base["thickness_mm"] * base["density_g_cm3"])


def control_pack_mass_g(spec=SPEC) -> float:
    """D-025: second 2S pack (same cells and holder as the motor pack) with its BMS, switch and the INA219."""
    b, c = spec["battery"], spec["control_battery"]
    return (b["series"] * b["cell_mass_g"] + b["holder_mass_g"] + c["bms_mass_g"] + c["switch_mass_g"]
            + c["ina219_mass_g"])


def masses(packs: list[str], spec=SPEC, material: str | None = None) -> dict:
    d, e, b, pk = spec["drive"], spec["electronics"], spec["battery"], spec["packs"]
    parts = {
        "body": cad_body_mass_g(spec, material),
        "motors": 4 * d["motor_mass_g"],
        "wheels": 4 * d["wheel_mass_g"],
        "battery": b["series"] * b["cell_mass_g"] + b["holder_mass_g"],
        **({"control_battery": control_pack_mass_g(spec)} if "control_battery" in spec else {}),   # D-025
        "electronics": sum(e[k]["mass_g"] for k in ("controller", "motor_drivers", "logic_regulator", "protection")
                           + tuple(k for k in ("carrier_pcb", "imu") if k in e)),   # CP-P5: carrier PCB and IMU
        "wiring_fasteners": e["wiring_and_connectors_g"] + e["fasteners_g"],
    }
    for name in packs:
        if name == "forklift_load":
            parts["forklift_load"] = pk["forklift"]["max_load_g"]
        else:
            parts[name] = pk[name]["mass_g"]
    parts = {k: round(v, 1) for k, v in parts.items()}
    return {"parts_g": parts, "total_g": round(sum(parts.values()), 1)}


def wheel_cases(total_g: float, spec=SPEC, steered: bool = False) -> dict:
    t = spec["targets"]
    m = total_g / 1000.0
    r = spec["drive"]["wheel_diameter_mm"] / 2000.0
    a = (spec["packs"]["steering"]["wheelbase_mm"] if steered else spec["frame"]["wheelbase_mm"]) / 2000.0
    b = spec["frame"]["track_mm"] / 2000.0
    mu, crr = t["tyre_mu"], t["rolling_resistance"]
    th = math.radians(t["ramp_deg"])
    ramp_f = m * G * (math.sin(th) + crr * math.cos(th)) / 4
    accel_f = m * (t["accel_m_s2"] + crr * G) / 4
    turn_f = crr * m * G / 4 if steered else mu * m * G * a / (4 * b)
    grip_f = mu * m * G / 4
    forces = {"ramp": ramp_f, "accel": accel_f, ("steer_turn" if steered else "point_turn"): turn_f}
    worst = max(forces, key=forces.get)
    return {
        "force_per_wheel_n": {k: round(v, 3) for k, v in forces.items()},
        "torque_per_wheel_nm": {k: round(v * r, 4) for k, v in forces.items()},
        "worst_case": worst,
        "grip_per_wheel_n": round(grip_f, 3),
        "point_turn_possible": turn_f <= grip_f,
        "wheelbase_over_track": round(a / b, 3),
    }


def requirement(total_g: float, spec=SPEC, steered: bool = False) -> dict:
    f, t, b = spec["factors"], spec["targets"], spec["battery"]
    cases = wheel_cases(total_g, spec, steered)
    worst_nm = cases["torque_per_wheel_nm"][cases["worst_case"]]
    design_nm = worst_nm * f["mass_stress"] * f["dynamic"]
    stall_nm = design_nm * f["gate_margin"]
    d_m = spec["drive"]["wheel_diameter_mm"] / 1000.0
    loaded_rpm = t["top_speed_m_s"] / (math.pi * d_m) * 60
    no_load_rpm = loaded_rpm / t["speed_at_fraction_of_no_load"]
    w0 = no_load_rpm * 2 * math.pi / 60
    v_nom = b["series"] * b["cell_nominal_v"]
    return {
        **cases,
        "design_torque_per_wheel_nm": round(design_nm, 4),
        "required_stall_torque_nm": round(stall_nm, 4),
        "required_stall_torque_kgcm": round(stall_nm * KGCM_PER_NM, 2),
        "required_no_load_rpm_at_battery_nominal": round(no_load_rpm, 1),
        "battery_nominal_v": round(v_nom, 2),
        "required_peak_mech_power_w": round(stall_nm * w0 / 4, 2),
        "_peak_power_note": "Linear DC motor: peak output = stall torque x no-load speed / 4. A motor must reach this at the battery voltage.",
    }


def electrical(total_g: float, spec=SPEC, packs: list[str] = (), steered: bool = False) -> dict:
    """Run time and current estimates. Motor current at the design point uses the efficiency Assumption."""
    f, b, e, d, du, t = (spec["factors"], spec["battery"], spec["electronics"], spec["drive"],
                         spec["duty_for_runtime"], spec["targets"])
    v_nom = b["series"] * b["cell_nominal_v"]
    m = total_g / 1000.0
    a = spec["frame"]["wheelbase_mm"] / 2000.0
    bb = spec["frame"]["track_mm"] / 2000.0
    # Average mechanical power: rolling while driving, scrub while turning, nothing while idle
    drive_frac = 1 - du["turn_fraction"] - du["idle_fraction"]
    p_roll = m * G * t["rolling_resistance"] * du["avg_speed_m_s"]
    turn_force_total = (t["rolling_resistance"] * m * G if steered     # steered: rolling only
                        else t["tyre_mu"] * m * G * a / bb)            # skid: all 4 wheels scrub
    p_turn = turn_force_total * du["avg_speed_m_s"]
    p_mech_avg = drive_frac * p_roll + du["turn_fraction"] * p_turn
    p_motor_avg = p_mech_avg / f["motor_efficiency"]
    logic_ma = e["controller"]["avg_current_ma_5v"] + e["sensors_base"]["avg_current_ma_5v"]
    for name in packs:
        logic_ma += spec["packs"].get(name, {}).get("avg_current_ma_5v", 0.0)
    p_logic = 5.0 * logic_ma / 1000.0 / e["logic_regulator"]["efficiency"]
    energy_wh = v_nom * b["cell_capacity_mah"] / 1000.0 * b["usable_fraction"]
    stall_a = d["stall_current_a_at_battery_nominal"]
    split = "control_battery" in spec                 # D-025: the logic has its own identical pack
    if split:
        runtime_motor_h, runtime_ctrl_h = energy_wh / p_motor_avg, energy_wh / p_logic
        runtime_h = min(runtime_motor_h, runtime_ctrl_h)
        peak_a = 4 * stall_a                          # the motor pack carries no logic current
    else:
        runtime_h = energy_wh / (p_motor_avg + p_logic)
        peak_a = 4 * stall_a + logic_ma / 1000.0 * 5.0 / v_nom / e["logic_regulator"]["efficiency"]
    extra = ({"runtime_motor_pack_h": round(runtime_motor_h, 1), "runtime_control_pack_h": round(runtime_ctrl_h, 1)}
             if split else {})
    return {
        **extra,
        "avg_motor_power_w": round(p_motor_avg, 2),
        "avg_logic_power_w": round(p_logic, 2),
        "logic_current_5v_a": round(logic_ma / 1000.0, 3),
        "battery_usable_wh": round(energy_wh, 1),
        "runtime_h": round(runtime_h, 1),
        "peak_battery_current_a_all_stalled": round(peak_a, 1),
        "fuse_a": int(math.ceil(peak_a / 5.0) * 5),
        "cell_min_continuous_a": round(peak_a, 1),
        "logic_regulator_load_fraction": round(logic_ma / 1000.0 / 3.0, 2),
        "_note": "Stall current is an Assumption (rover.json drive); measure at CP-9 and re-run.",
    }


def forklift_tipping(total_g_without_load: float, spec=SPEC) -> dict:
    """Static forward tipping about the front axle with the load at its centre. Robot CoG assumed at mid wheelbase."""
    fk = spec["packs"]["forklift"]
    a = spec["frame"]["wheelbase_mm"] / 2000.0
    restoring = total_g_without_load / 1000.0 * a
    tipping = fk["max_load_g"] / 1000.0 * fk["load_centre_ahead_of_front_axle_mm"] / 1000.0
    return {"restoring_kg_m": round(restoring, 4), "tipping_kg_m": round(tipping, 4),
            "static_margin": round(restoring / tipping, 2),
            "_note": "Rough CP-1 estimate (CoG at mid wheelbase). Superseded by sim/forklift_check.py, which uses the CAD centres of mass: static margin 1.95, braking tip 4.3 m/s2 with the load raised."}


def material_compare(spec=SPEC) -> dict:
    out = {}
    for mat in (k for k in spec["materials"] if not k.startswith("_")):
        body = cad_body_mass_g(spec, mat)
        tot = masses(CONFIGS["base_forklift_loaded"], spec, mat)["total_g"]
        out[mat] = {"body_g": round(body, 1), "robot_forklift_loaded_g": tot,
                    "required_stall_torque_kgcm": requirement(tot, spec, True)["required_stall_torque_kgcm"]}
    return out


def run(spec=SPEC) -> dict:
    res = {"evidence": "Calculated from cad/rover/rover.json; inputs mostly Assumption (see that file)", "configs": {}}
    for name, packs in CONFIGS.items():
        ms = masses(packs, spec)
        st = name in STEERED
        res["configs"][name] = {"mass": ms, "steered": st, "requirement": requirement(ms["total_g"], spec, st),
                                "electrical": electrical(ms["total_g"], spec, packs, st)}
    worst = max(res["configs"], key=lambda k: res["configs"][k]["requirement"]["required_stall_torque_nm"])
    res["sizing_config"] = worst
    res["motor_spec_to_buy"] = {
        "min_stall_torque_kgcm_at_battery_nominal": res["configs"][worst]["requirement"]["required_stall_torque_kgcm"],
        "min_no_load_rpm_at_battery_nominal": res["configs"][worst]["requirement"]["required_no_load_rpm_at_battery_nominal"],
        "battery_nominal_v": res["configs"][worst]["requirement"]["battery_nominal_v"],
        "min_peak_mech_power_w": res["configs"][worst]["requirement"]["required_peak_mech_power_w"],
    }
    no_load = (res["configs"]["base_forklift_loaded"]["mass"]["total_g"] - spec["packs"]["forklift"]["max_load_g"]
               - spec["packs"]["steering"]["mass_g"])                # the CP-1 rough case had no steering
    res["forklift_tipping"] = forklift_tipping(no_load, spec)
    res["materials"] = material_compare(spec)
    return res


def main() -> None:
    res = run()
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "rover_sizing.json").write_text(json.dumps(res, indent=2), encoding="utf-8")
    for name, c in res["configs"].items():
        r, e = c["requirement"], c["electrical"]
        print(f"{name:22s} {c['mass']['total_g']:7.0f} g  worst={r['worst_case']:10s} "
              f"stall>={r['required_stall_torque_kgcm']:4.2f} kg.cm  run {e['runtime_h']:.1f} h  "
              f"peak {e['peak_battery_current_a_all_stalled']:.1f} A")
    print("motor spec:", res["motor_spec_to_buy"])
    print("forklift tipping:", res["forklift_tipping"])
    for k, v in res["materials"].items():
        print(f"{k:16s} body {v['body_g']:6.0f} g  robot+fork+load {v['robot_forklift_loaded_g']:6.0f} g  "
              f"stall>={v['required_stall_torque_kgcm']:.2f} kg.cm")


if __name__ == "__main__":
    main()
