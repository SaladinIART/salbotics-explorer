"""CP-B1 (D-025): two identical 2S packs, one for the motors and one for the controllers. sim/power_split.py."""
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim"))
import power_split as PS  # noqa: E402
import rover_sizing as RS  # noqa: E402


@pytest.fixture(scope="module")
def res():
    return PS.run()


def test_saved_result_is_current(res):
    saved = json.loads((ROOT / "sim" / "out" / "power_split.json").read_text(encoding="utf-8"))
    assert saved == json.loads(json.dumps(res))


def test_every_input_carries_an_evidence_label():
    for key, (value, label) in PS.ASSUMPTIONS.items():
        assert isinstance(value, (int, float)), key
        assert label.split(":")[0].split(" (")[0] in ("Assumption", "Supplier-published", "Design"), key


def test_control_pack_is_identical_and_counted_in_the_mass():
    spec = RS.SPEC
    assert spec["control_battery"]["identical_to"] == "battery"
    b, c = spec["battery"], spec["control_battery"]
    want = b["series"] * b["cell_mass_g"] + b["holder_mass_g"] + c["bms_mass_g"] + c["switch_mass_g"] + c["ina219_mass_g"]
    assert RS.control_pack_mass_g() == pytest.approx(want)
    for name, packs in RS.CONFIGS.items():
        assert RS.masses(packs)["parts_g"]["control_battery"] == pytest.approx(want, abs=0.1), name


def test_shared_pack_browns_out_and_the_split_does_not(res):
    for name, b in res["brownout_shared_pack"].items():
        assert not b["safe"] and b["resets_when_resting_pack_below_v"] > b["pack_cutoff_v"], name
    after = res["brownout_split"]
    assert after["safe"] and after["margin_above_cutoff_v"] > 0.5
    # the forklift's servo and lift feeds make it worse than the base
    shared = res["brownout_shared_pack"]
    assert shared["forklift"]["resets_when_resting_pack_below_v"] > shared["base"]["resets_when_resting_pack_below_v"]


def test_brownout_arithmetic(res):
    r = PS.pack_resistance_ohm()
    assert r == pytest.approx(2 * 0.05 + 0.01 + 0.008 + 0.02)
    need = PS.control_input_needed_v(0.6)
    assert need == pytest.approx(3.0 + 1.0 + 0.45 + 1.2)
    b = res["brownout_shared_pack"]["base"]
    i_ctrl = PS.control_pack_current_a(0.6, 6.4)
    assert b["sag_v"] == pytest.approx((8.0 + i_ctrl) * r, abs=0.01)
    assert b["resets_when_resting_pack_below_v"] == pytest.approx(need + b["sag_v"], abs=0.01)


def test_motor_pack_peaks_respect_the_ptcs(res):
    stall = RS.SPEC["drive"]["stall_current_a_at_battery_nominal"]
    assert res["motor_pack_peak_a"]["base"] == pytest.approx(4 * stall)
    assert res["motor_pack_peak_a"]["forklift"] == pytest.approx(4 * stall + 1.1 + 1.1)
    assert res["motor_pack_peak_a"]["forklift"] <= 10.5           # F1 10 A blows only on a longer overload


def test_control_fuse_holds_the_peak(res):
    f = res["control_fuse"]
    assert f["ok"] and f["hold_over_peak"] >= 1.5


def test_motor_pack_runs_out_first(res):
    for name, c in res["configs"].items():
        assert c["first_to_run_out"] == "motor", name
        assert min(c["motor_pack_runtime_h"], c["control_pack_runtime_h"]) > c["shared_pack_runtime_h"], name


def test_sizing_reports_both_run_times():
    out = RS.run()
    for name, c in out["configs"].items():
        e = c["electrical"]
        assert e["runtime_h"] == min(e["runtime_motor_pack_h"], e["runtime_control_pack_h"]), name
        assert e["peak_battery_current_a_all_stalled"] == pytest.approx(
            4 * RS.SPEC["drive"]["stall_current_a_at_battery_nominal"])
