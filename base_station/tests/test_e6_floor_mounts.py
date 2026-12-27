"""CP-N6 (D-048): the floor sensors in the CAD sit where the simulator and the firmware have them, and nothing hides them."""
import json
import re
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "sim")]
CHECKS = json.loads((ROOT / "cad/rover/out/rover2_checks.json").read_text(encoding="utf-8"))
VIEW = CHECKS["sensors"]["floor_sensors"]
CFG = (ROOT / "firmware/lib/rover_core/src/rover_config.h").read_text(encoding="utf-8")
FLOOR_H = (ROOT / "firmware/lib/rover_core/src/rover_floor.h").read_text(encoding="utf-8")


def test_cad_and_simulator_have_the_same_places():
    E = pytest.importorskip("e6_grid")
    for end, m, names in (("front", E.FRONT, ("FL", "FR")), ("rear", E.REAR, ("RL", "RR"))):
        assert VIEW["yaw_out_deg"][end] == m["yaw_out"] and VIEW["tilt_down_deg"][end] == m["pitch"]
        for n, side in zip(names, (1, -1)):                    # L = the robot's left = +y, at the front and at the rear
            assert VIEW["places"][n] == pytest.approx([1000 * m["x"], side * 1000 * m["y"], 1000 * m["z"]], abs=0.05)


def test_no_part_hides_a_view_and_no_bracket_hides_a_laser():
    c = CHECKS["checks"]
    assert c["floor_sensor_views_clear"] and c["laser_views_clear"] and c["estop_reach_clear"] and c["electronics_no_clash"]
    assert c["no_clash_over_travel"] and CHECKS["all_ok"]


def test_the_cad_leaves_out_what_the_firmware_leaves_out():
    own = float(re.search(r"kOwnPartsMm = ([\d.]+)f", FLOOR_H).group(1))
    grid = CHECKS["inputs"]["elec"]["value"]["grid"]
    assert grid["own_y"] == own and int(re.search(r"kRearMask = (\d)", FLOOR_H).group(1)) == 2


def test_no_laser_keeps_the_floor_sensors_address():
    addr = re.search(r"kTofAddr\[3\] = \{(.*?)\}", CFG).group(1).split(", ")
    assert "0x29" not in addr and len(set(addr)) == 3
