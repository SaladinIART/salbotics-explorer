"""E6_GAPS.md A4, A5: a sensor that dies while driving stops the robot and says so. Real firmware in MuJoCo (Simulated)."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim" / "sil"))
pytest.importorskip("mujoco")
pytest.importorskip("ziglang")
if sys.platform != "win32":
    pytest.skip("the firmware DLL is built for Windows", allow_module_level=True)

import sil as S  # noqa: E402

WALL = [("wall", (2.6, 0.0, 0.3), (0.1, 1.0, 0.3))]          # its face 2.5 m ahead


def driving(geoms=()):
    r = S.SilRobot(geoms)
    r.console("reset", 0.3)
    hold(r, 1.0)
    assert r.vx() > 0.2
    r.log = ""
    return r


def hold(r, seconds, cmd="vel 0.3 0"):
    for _ in range(round(seconds / 0.1)):                     # a held key: the command every 100 ms
        r.console(cmd, 0.1)


@pytest.mark.parametrize("mode", [1, 2], ids=["silent", "every read fails"])
@pytest.mark.parametrize("k, name", [(0, "front-left"), (1, "front-right"), (2, "front")])
def test_a_laser_that_dies_stops_the_robot_until_reset(k, name, mode):
    r = driving()
    r.sensor_fault(tof=[mode if i == k else 0 for i in range(3)])
    hold(r, 1.0)                                              # the key stays held
    assert f"STOP: {name} laser not answering" in r.log
    assert f"Refused: {name} laser not answering" in r.log
    assert abs(r.vx()) < 0.01
    r.log = ""
    r.console("reset", 0.3)                                   # the person decides: on with the lasers that are left
    assert f"Driving without the {name} laser" in r.log
    hold(r, 1.0)
    assert r.vx() > 0.2


def test_all_lasers_dead_never_reaches_the_wall():
    r = driving(WALL)
    r.sensor_fault(tof=(2, 2, 2))
    hold(r, 9.0)
    assert r.pos()[0] < 1.0 and "STOP: " in r.log


def test_nothing_within_reach_is_not_a_dead_laser():
    r = driving()                                             # an empty floor: 8190 all the way
    hold(r, 4.0)
    assert "laser" not in r.log and r.vx() > 0.2


def test_a_laser_that_comes_back_is_used_again():
    r = driving(WALL)
    r.sensor_fault(tof=(1, 1, 1))
    hold(r, 0.5)
    r.sensor_fault()
    r.run(0.3)
    assert "Laser back: front." in r.log
    r.console("reset", 0.3)
    hold(r, 9.0)
    assert "obstacle" in r.log and r.pos()[0] < 2.5


@pytest.mark.parametrize("mode", [1, 2], ids=["no answer", "all zeros"])
def test_a_dead_tilt_sensor_stops_the_robot_and_reset_is_refused(mode):
    r = driving()
    r.sensor_fault(imu=mode)
    hold(r, 1.0)
    assert "STOP: tilt sensor (IMU) not answering" in r.log and abs(r.vx()) < 0.01
    r.log = ""
    r.console("reset", 0.3)
    hold(r, 0.5)
    assert "Reset refused: tilt sensor (IMU) not answering" in r.log and abs(r.vx()) < 0.01
    r.sensor_fault()                                          # it answers again: reset, then it drives
    r.run(0.1)
    r.console("reset", 0.3)
    hold(r, 1.0)
    assert r.vx() > 0.2
