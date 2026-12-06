"""CP-V11b (D-040): the firmware's loops, setups and guards on the simulated robot, through the real firmware
(sim/sil/e6_sil_checks.py). Needs mujoco and ziglang. About 20 s."""
import importlib.util
import json
import re
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
pytest.importorskip("mujoco")
if importlib.util.find_spec("ziglang") is None:
    pytest.skip("ziglang not installed (pip install ziglang)", allow_module_level=True)
sys.path.insert(0, str(ROOT / "sim" / "sil"))
import e6_sil_checks as E  # noqa: E402

SETUPS = (ROOT / "firmware" / "lib" / "rover_core" / "src" / "rover_setups.h").read_text(encoding="utf-8")


def const(name):
    return float(re.search(rf"constexpr \w+ {name} = ([0-9.]+)f?;", SETUPS).group(1))


@pytest.fixture(scope="module")
def chart():
    return E.chart()


def test_the_commissioning_chart_lands_on_the_built_in_gains_and_they_pass(chart):
    assert (chart["kp"], chart["ki"]) == E.builtin_gains() == (0.2, 2.0)
    for k in ("recheck_75_from_rest", "recheck_minus60_from_60"):
        assert chart[k]["pass"], chart[k]
    assert chart["steps"][-1]["pass"] and chart["steps"][-1]["t90_s"] < E.RISE_S


def test_the_old_170_rpm_recheck_cannot_pass_the_motor_tops_out_at_150(chart):
    x = chart["recheck_170_from_60"]
    assert not x["pass"] and x["pinned_s"] > 2.0


def test_the_old_gains_sit_on_the_edge_and_the_new_ones_have_neighbours_that_pass():
    r = E.bench_robot()
    assert E.step(r, 0.05, 0.5)["pass"] and not E.step(r, 0.05, 1.0)["pass"]
    assert all(E.step(r, kp, ki)["pass"] for kp, ki in ((0.2, 1.0), (0.2, 5.0), (0.5, 2.0)))


def test_the_built_in_gains_hold_speed_on_the_ground():
    assert E.ground(*E.builtin_gains(), 0.30)["pass"]


def test_setup_gates_caps_and_steering():
    assert E.guard_gates()["pass"]
    assert E.guard_caps()["pass"]
    assert E.guard_steering()["pass"]


def test_tilt_guards_with_the_settled_flat_warning():
    assert "{\"flat\", 0.50f, r2::Steering::kSpin, 3000, 500, 12.0f, true}" in SETUPS
    assert E.guard_tilt()["pass"]


def test_kerb_touch_current_sits_between_a_start_and_the_kerb_face():
    k = E.kerb_currents()
    a = const("kKerbTouchA")
    assert max(k["start_peak_a_0deg_up"], k["start_peak_a_10deg_up"]) < a < k["face_peak_a"]
    assert k["over_2_5a_s_after_touch"] is not None and k["over_2_5a_s_after_touch"] < 0.5


def test_the_floor_is_never_an_obstacle_at_any_knee_position():
    rows = E.settle_floor((0, 250, 500, 1000))
    assert all(r["floor_never_obstacle"] for r in rows), rows
    assert E.floor_consts() == (const("kFloorDriveM"), const("kFloorUpM"))


def test_obstacle_stop_fires_but_the_tyre_overhang_is_open_for_cp_v11c():
    o = E.guard_obstacle()["flat"]
    assert o["first_stop_line"].startswith("STOP: obstacle") and o["tyre_gap_at_stop_mm"] > 30
    assert o["laser_behind_tyre_mm"] == 145                     # F1: the rule is measured from the lasers


def test_the_report_was_generated_from_the_results_and_matches_the_firmware():
    rep = (ROOT / "product" / "rover" / "E6_SIL_CHECKS.md").read_text(encoding="utf-8")
    res = json.loads((ROOT / "sim" / "out" / "e6_sil_checks.json").read_text(encoding="utf-8"))
    assert rep.startswith("# Explorer 6: the firmware's loops") and "do not edit by hand" in rep
    assert res["builtin_gains"] == {"kp": 0.2, "ki": 2.0}
    assert f"{const('kFloorDriveM'):g} m at 500" in rep and "over 2.5 A" in rep and "12 deg (Simulated)" in rep
    assert all(f["floor_never_obstacle"] for f in res["settle"]["floor"])
