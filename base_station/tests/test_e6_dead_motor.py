"""E6_GAPS B5: the real firmware in the simulator with broken motor wires: it names them, holds its place and allows only
what it can still do safely (manual_e6/what_to_do.md)."""
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("mujoco")
pytest.importorskip("ziglang")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "sim" / "sil"), str(ROOT / "sim")]
from sil import SilRobot  # noqa: E402

RL, ML, FL, RR, MR, FR = range(6)


def robot(uphill_deg=0.0, dead=(), setup="slope", **kw):
    r = SilRobot(settle_s=0.5, **kw)
    r.console("reset", 0.3)
    r.console(f"setup {setup}", 0.3)
    if uphill_deg:
        r.tilt_world(-uphill_deg)
        r.run(0.3)
    r.dead_motors = set(dead)
    r.log = ""
    return r


def drive(r, v, seconds, until=None):
    for _ in range(int(seconds * 10)):
        r.L.sil_console(f"vel {v} 0".encode())
        r.run(0.1)
        if until and until in r.log:
            return True
    return False


def moved(r, seconds):
    x = r.pos()[0]
    r.run(seconds)
    return r.pos()[0] - x


def test_one_dead_motor_is_named_and_the_robot_holds_its_place_on_a_slope_then_crawls():
    r = robot(20, dead=[ML])
    assert drive(r, 0.2, 15, "motor not pulling: middle-left. Reset, then drive it back slowly")
    assert abs(moved(r, 3.0)) < 0.02                       # it crept 0.1 m a second and more with the wheels only braked
    assert "motion allowed" in r.console("reset", 0.3)
    drive(r, 0.3, 1.0)
    x = r.pos()[0]
    drive(r, 0.3, 3.0)
    assert 0.12 < (r.pos()[0] - x) / 3.0 < 0.165           # crawling uphill, no faster than 0.15 m/s
    assert r.log.count("STOP: motor not pulling") == 1


def test_three_dead_motors_drive_down_but_not_up():
    r = robot(15, dead=[RL, FL, MR])
    assert drive(r, 0.15, 20, "motor not pulling: rear-left, front-left, middle-right. Reset, then drive back on flat")
    r.console("reset", 0.3)
    x = r.pos()[0]
    drive(r, 0.15, 2.0)
    assert "too steep with 3 dead motors" in r.log and abs(r.pos()[0] - x) < 0.05
    drive(r, -0.15, 2.0)
    assert r.pos()[0] - x < -0.15


def test_four_dead_motors_lock_the_robot():
    r = robot(0, dead=[RL, ML, FL, MR], setup="flat")
    assert drive(r, 0.15, 20, "Do not drive: block wheels, switch off, carry (2 people)")
    assert "Reset refused" in r.console("reset", 0.3)
    x = r.pos()[0]
    drive(r, 0.15, 2.0)
    assert abs(r.pos()[0] - x) < 0.01


def test_hot_healthy_motors_and_restless_servos_raise_nothing():
    r = robot(0, setup="flat")
    r.motor_r, r.motor_ke, r.servo_a = np.full(6, 1.45), np.full(6, 0.92), 0.5
    assert not drive(r, 0.3, 20, "not pulling")
    assert "STOP" not in r.log


def test_a_lost_laser_on_a_slope_holds_its_place_too():
    r = robot(20)
    drive(r, 0.2, 1.0)
    r.sensor_fault(tof=(0, 0, 1))
    assert drive(r, 0.2, 3, "front laser not answering")
    assert abs(moved(r, 3.0)) < 0.02


def test_after_the_e_stop_the_wheels_are_only_braked():
    r = robot(0, setup="flat")
    r.estop(True)
    r.run(0.5)
    r.estop(False)
    r.run(0.5)
    assert np.allclose(r.duty, 0.0)                        # the returning power moves nothing until `reset`
