"""D-025 power split, CP-B1 of product/rover/PLAN.md: two identical 2S 18650 packs, one for the motors and one for
the controllers.

    python sim/power_split.py   -> sim/out/power_split.json and a printed summary

What it answers:
1. Current budget per pack (average and peak), run time per pack, the control fuse.
2. Brown-out: how low the 3.3 V supply of the ESP32 falls when every motor (and the forklift's servo and lift)
   stalls at once, with one shared pack (before D-025) and with the split (after).

PLC view: the same reason a machine has a separate 24 V control supply. A drive starting or stalling must never
drop the PLC's supply, or the controller resets while the motors are still powered.

Every input is labelled in ASSUMPTIONS (Assumption / Supplier-published / Design); every output is Calculated.
The pack, cell and motor figures come from cad/rover/rover.json (most are Assumptions until CP-9 measures them).
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sim"))
import rover_sizing as RS  # noqa: E402

SPEC = RS.SPEC
OUT = ROOT / "sim" / "out"

ASSUMPTIONS = {
    # --- control loads (the carrier's current table, product/rover/pcb/carrier.py CURRENTS) ---
    "control_peak_5v_a": (0.6, "Assumption (carrier.py: ESP32 with Wi-Fi transmitting, buzzer, pack logic)"),
    # --- motor-side loads ---
    "servo_stall_a": (2.0, "Supplier-published (Cytron 10 kg.cm servo listing, 2.0 A stall)"),
    "lift_stall_a": (1.6, "Assumption (sim/forklift_check.py motor_stall_a)"),
    "ptc_hold_a": (1.1, "Design (F2 and F3, Bourns MF-R110: the servo and the lift feeds are limited to this)"),
    "servo_hold_avg_a": (0.15, "Assumption: servo holding the bogie, rolled round by the rear motors (D-024)"),
    # --- the path from the cells to the regulator ---
    "cell_resistance_ohm": (0.05, "Assumption: a new 18650 of the 2500-3350 mAh class, at room temperature"),
    "bms_resistance_ohm": (0.01, "Assumption: 2S 15 A protection board (two MOSFETs in the negative lead)"),
    "fuse_resistance_ohm": (0.008, "Assumption: 10 A blade fuse"),
    "switch_wire_resistance_ohm": (0.02, "Assumption: rocker switch, XT30, 18 AWG leads and the carrier copper"),
    # --- the control chain: regulator -> diode -> DevKit's 3.3 V regulator -> ESP32-S3 ---
    "regulator_dropout_v": (1.2, "Assumption: LM2596 module at about 0.6 A (TI quotes about 1.2 V typical at 3 A)"),
    "regulator_out_v": (5.2, "Design (U2 set to 5.2 V, carrier.py)"),
    "diode_drop_v": (0.45, "Assumption: 1N5819 Schottky at 0.6 A"),
    "ldo_dropout_v": (1.0, "Assumption: the DevKit's 3.3 V regulator, conservative (AMS1117 class)"),
    "esp32_min_v": (3.0, "Assumption: ESP32-S3 lowest supply for normal running (Espressif datasheet range 3.0-3.6 V)"),
    "control_fuse_hold_a": (1.1, "Design: the same PTC as F2 / F3 (Bourns MF-R110), on the control input"),
}


def a(key: str) -> float:
    return ASSUMPTIONS[key][0]


def pack_resistance_ohm() -> float:
    """Cells in series + BMS + fuse + switch and wires (the same path for both packs)."""
    return (SPEC["battery"]["series"] * a("cell_resistance_ohm") + a("bms_resistance_ohm") + a("fuse_resistance_ohm")
            + a("switch_wire_resistance_ohm"))


def control_input_needed_v(load_5v_a: float) -> float:
    """Lowest regulator input that still keeps the ESP32 at its minimum supply. Above regulator_out + dropout the
    regulator holds 5.2 V; below it the output follows the input down by the dropout."""
    need_5v_rail = a("esp32_min_v") + a("ldo_dropout_v")              # at the DevKit's 5 V pin
    need_reg_out = need_5v_rail + a("diode_drop_v")
    return need_reg_out + a("regulator_dropout_v")


def control_pack_current_a(load_5v_a: float, pack_v: float) -> float:
    eff = SPEC["electronics"]["logic_regulator"]["efficiency"]
    return a("regulator_out_v") * load_5v_a / eff / pack_v


def brownout(stall_a: float, load_5v_a: float) -> dict:
    """Resting pack voltage below which a stall of stall_a resets the ESP32 (the pack sags by I x R)."""
    b = SPEC["battery"]
    r = pack_resistance_ohm()
    need = control_input_needed_v(load_5v_a)
    v_cut = b["series"] * b["cell_cutoff_v"]
    v_full = b["series"] * b["cell_full_v"]
    v_warn = 6.8                                                   # firmware warning (rover_config.h kBattWarnV)
    i_ctrl = control_pack_current_a(load_5v_a, v_cut)
    sag = (stall_a + i_ctrl) * r
    reset_below = need + sag
    usable = v_full - v_cut
    return {
        "pack_resistance_ohm": round(r, 3),
        "stall_current_a": round(stall_a, 2),
        "sag_v": round(sag, 2),
        "regulator_input_needed_v": round(need, 2),
        "resets_when_resting_pack_below_v": round(reset_below, 2),
        "pack_cutoff_v": round(v_cut, 2),
        "pack_warning_v": v_warn,
        "margin_above_cutoff_v": round(v_cut - reset_below, 2),
        "share_of_voltage_range_that_resets": round(max(0.0, min(1.0, (reset_below - v_cut) / usable)), 2),
        "safe": reset_below < v_cut,
    }


def run() -> dict:
    b = SPEC["battery"]
    e = SPEC["electronics"]
    sizing = RS.run()
    v_nom = b["series"] * b["cell_nominal_v"]
    v_cut = b["series"] * b["cell_cutoff_v"]
    energy_wh = v_nom * b["cell_capacity_mah"] / 1000.0 * b["usable_fraction"]
    eff = e["logic_regulator"]["efficiency"]

    # Control pack: average (rover.json) and peak (carrier current table)
    configs = {}
    for name, packs in RS.CONFIGS.items():
        logic_ma = e["controller"]["avg_current_ma_5v"] + e["sensors_base"]["avg_current_ma_5v"]
        logic_ma += sum(SPEC["packs"].get(p, {}).get("avg_current_ma_5v", 0.0) for p in packs)
        p_logic = 5.0 * logic_ma / 1000.0 / eff
        el = sizing["configs"][name]["electrical"]
        p_motor = el["avg_motor_power_w"]
        if name == "base_forklift_loaded":
            p_motor += a("servo_hold_avg_a") * v_nom                 # the servo runs from the motor pack (D-025)
        configs[name] = {
            "control_avg_5v_a": round(logic_ma / 1000.0, 3),
            "control_pack_avg_a": round(p_logic / v_nom, 3),
            "control_pack_runtime_h": round(energy_wh / p_logic, 1),
            "motor_pack_avg_w": round(p_motor, 2),
            "motor_pack_avg_a": round(p_motor / v_nom, 2),
            "motor_pack_runtime_h": round(energy_wh / p_motor, 1),
            "first_to_run_out": "motor" if energy_wh / p_motor < energy_wh / p_logic else "control",
            "shared_pack_runtime_h": round(energy_wh / (p_motor + p_logic), 1),
            **({"_note": "motor pack includes the servo holding the bogie (rover_sizing.py leaves it out)"}
               if name == "base_forklift_loaded" else {}),
        }
    ctrl_peak_pack_a = control_pack_current_a(a("control_peak_5v_a"), v_cut)

    # Motor pack peaks: 4 drive motors stalled; the forklift adds the servo and lift feeds (limited by their PTCs)
    stall = SPEC["drive"]["stall_current_a_at_battery_nominal"]
    motor_peak = {"base": 4 * stall,
                  "forklift": 4 * stall + min(a("servo_stall_a"), a("ptc_hold_a")) + min(a("lift_stall_a"), a("ptc_hold_a"))}

    before = {k: brownout(v, a("control_peak_5v_a")) for k, v in motor_peak.items()}
    after = brownout(0.0, a("control_peak_5v_a"))                  # the control pack sees no motor current

    return {
        "evidence": "Calculated from cad/rover/rover.json and the labelled ASSUMPTIONS below",
        "assumptions": {k: {"value": v, "label": lab} for k, (v, lab) in ASSUMPTIONS.items()},
        "pack": {"series": b["series"], "nominal_v": v_nom, "cutoff_v": v_cut, "usable_wh": round(energy_wh, 1),
                 "control_pack_mass_g": round(RS.control_pack_mass_g(), 1)},
        "configs": configs,
        "control_fuse": {
            "peak_control_pack_current_a_at_cutoff": round(ctrl_peak_pack_a, 2),
            "fuse_hold_a": a("control_fuse_hold_a"),
            "hold_over_peak": round(a("control_fuse_hold_a") / ctrl_peak_pack_a, 1),
            "ok": a("control_fuse_hold_a") >= 1.5 * ctrl_peak_pack_a,
            "_note": "PTC on the control input: holds the controllers' peak with room to spare, trips on a short",
        },
        "motor_pack_peak_a": {k: round(v, 1) for k, v in motor_peak.items()},
        "brownout_shared_pack": before,
        "brownout_split": after,
    }


def main() -> None:
    res = run()
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "power_split.json").write_text(json.dumps(res, indent=2), encoding="utf-8")
    for name, c in res["configs"].items():
        print(f"{name:22s} control {c['control_pack_avg_a']:.2f} A ({c['control_pack_runtime_h']:.1f} h)  "
              f"motor {c['motor_pack_avg_a']:.2f} A ({c['motor_pack_runtime_h']:.1f} h)  "
              f"shared pack {c['shared_pack_runtime_h']:.1f} h")
    print("control fuse:", res["control_fuse"])
    for k, v in res["brownout_shared_pack"].items():
        print(f"shared pack, {k} stall: resets below {v['resets_when_resting_pack_below_v']} V "
              f"(cut-off {v['pack_cutoff_v']} V, {v['share_of_voltage_range_that_resets']:.0%} of the voltage range)")
    v = res["brownout_split"]
    print(f"split: resets below {v['resets_when_resting_pack_below_v']} V, {v['margin_above_cutoff_v']} V under the cut-off")


if __name__ == "__main__":
    main()
