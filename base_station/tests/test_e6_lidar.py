"""CP-L1 (D-049): the optional map pack's lidar in the simulator, against hand sums. It must change nothing for the robot."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "sim" / "sil"), str(ROOT / "sim")]
import e6_checks as C  # noqa: E402
import e6_lidar as LD  # noqa: E402

X, _, Z = LD.MOUNT
WALL = ("wall", (3.05, 0.0, 0.5), (0.05, 8.0, 0.5))              # its near face is 3.0 m from the start


def placed(geoms=(), pitch_deg=0.0, yaw_deg=0.0):
    """The robot held where it starts, turned by hand."""
    r = C.Robot(C.build(list(geoms), 0.001, 1.0))
    pose(r, pitch_deg, yaw_deg)
    return r


def pose(r, pitch_deg=0.0, yaw_deg=0.0):
    p, y = math.radians(pitch_deg) / 2, math.radians(yaw_deg) / 2
    r.d.qpos[3:7] = [math.cos(y) * math.cos(p), -math.sin(y) * math.sin(p), math.cos(y) * math.sin(p), math.sin(y) * math.cos(p)]
    mujoco.mj_forward(r.m, r.d)


def turn(r, lidar, each=None):
    for t in range(1, 101):
        if each:
            each(t)
        lidar.step(r.d, t)
    (s,) = lidar.take()
    return s


def at(s, deg):
    return int(np.argmin(np.abs((np.degrees(s["angle"]) - deg + 180) % 360 - 180)))


def test_a_wall_ahead_is_seen_where_the_sums_say():
    r = placed([WALL])
    s = turn(r, LD.Lidar(r.m))
    assert len(s["r_m"]) == 500 and s["t_ms"][0] == 1 and s["t_ms"][-1] == 100
    x0 = r.d.xpos[r.body][0]
    for deg in (0, 30, -45):
        k = at(s, deg)
        assert s["r_m"][k] == pytest.approx((3.0 - x0 - X) / math.cos(s["angle"][k]), abs=0.002)
    assert s["r_m"][at(s, 180)] == 0                            # nothing behind it, and a level beam never meets the floor


def test_nose_down_it_sees_the_floor():
    r = placed(pitch_deg=5)
    s = turn(r, LD.Lidar(r.m, rho={"floor": 5.0}))               # a very bright floor: the beam meets it at 5 deg
    beam_z = r.d.xpos[r.body][2] + Z * math.cos(math.radians(5)) - X * math.sin(math.radians(5))
    assert s["r_m"][at(s, 0)] == pytest.approx(beam_z / math.sin(math.radians(5)), abs=0.01)
    r = placed(pitch_deg=5)
    assert turn(r, LD.Lidar(r.m, rho={"floor": 0.05}))["r_m"][at(s, 0)] == 0     # a dark one, at a grazing angle, is lost


def test_turning_while_it_scans_is_in_the_readings():
    r = placed([WALL])
    s = turn(r, LD.Lidar(r.m), each=lambda t: pose(r, yaw_deg=0.03 * t))         # 30 deg a second
    k = at(s, -30)                                                                # measured after about 8 ms
    seen = math.radians(0.03 * s["t_ms"][k]) + s["angle"][k]
    x = r.d.xpos[r.body][0] + X * math.cos(math.radians(0.03 * s["t_ms"][k]))
    assert s["r_m"][k] == pytest.approx((3.0 - x) / math.cos(seen), abs=0.003)
    k = at(s, 30)                                                                 # after about 92 ms: 2.75 deg further round
    assert s["r_m"][k] == pytest.approx((3.0 - x) / math.cos(math.radians(0.03 * s["t_ms"][k]) + s["angle"][k]), abs=0.003)
    assert abs((3.0 - x) / math.cos(s["angle"][k]) - s["r_m"][k]) > 0.05          # ignoring the turn would be clearly wrong


def test_the_error_is_the_suppliers():
    wall = [("near", (0.0, 1.05, 0.5), (8.0, 0.05, 0.5))]                        # face 1.0 m to the left: the +/-20 mm band
    r, e, off = placed(wall), [], []
    k = None
    for seed in range(40):
        lidar = LD.Lidar(r.m, rng=np.random.default_rng(seed))
        got = []
        for _ in range(3):
            s = turn(r, lidar)
            k = at(s, 90)
            got += list(s["r_m"][k - 5:k + 6] * np.cos(s["angle"][k - 5:k + 6] - math.pi / 2) - 1.0)
        e += got
        off.append(np.mean(got))
    assert np.std(e) == pytest.approx(0.020 / 2.7, rel=0.2)
    assert np.std(off) == pytest.approx(0.020 / 2.7 * math.sqrt(0.5), rel=0.3)    # the fixed half does not average out


def test_black_and_far_walls_are_lost():
    far = [("far", (11.05, 0.0, 0.5), (0.05, 9.0, 0.5))]
    r = placed(far)
    see = lambda rho: turn(r, LD.Lidar(r.m, rho={"far": rho}))["r_m"]
    assert see(0.8)[0] == pytest.approx(11.0 - r.d.xpos[r.body][0] - X, abs=0.002)
    assert see(0.05)[0] == 0                                     # Calculated: 12 m x sqrt(0.05 / 0.8) = 3 m


@pytest.mark.skipif(sys.platform != "win32", reason="the firmware DLL is built for Windows")
def test_nothing_on_the_robot_is_in_its_view_while_the_knees_move():
    pytest.importorskip("ziglang")
    from sil import SilRobot
    r = SilRobot(settle_s=0.5, lidar=True)
    r.console("reset", 0.3)
    for where in ("20", "990"):                                 # both ends (E6_MAP_PACK.md: 30 mm lower it saw the front arms)
        r.console("knee " + where, 7)
        assert not any(s["own"].any() for s in r.lidar.take())


@pytest.mark.parametrize("name", LD.ROOMS)
def test_the_robot_has_room_to_start_and_sees_walls_all_round(name):
    r = placed(LD.room(name))
    s = turn(r, LD.Lidar(r.m))
    assert s["r_m"][s["r_m"] > 0].min() > 0.4
    assert (s["r_m"] > 0).mean() > (0.75 if name == "corridor" else 0.95)
    names = [g[0] for g in LD.room(name)]
    assert len(names) == len(set(names))


def test_the_twin_rooms_look_the_same_from_inside():
    r = placed(LD.room("twins"))
    seen = []
    for x in (1.0, 5.0):
        r.d.qpos[:2] = x, -2.2
        mujoco.mj_forward(r.m, r.d)
        seen.append(turn(r, LD.Lidar(r.m))["r_m"])
    assert np.mean(np.abs(seen[0] - seen[1]) < 0.01) > 0.85      # the rest looks out of the door into the hall


@pytest.mark.skipif(sys.platform != "win32", reason="the firmware DLL is built for Windows")
def test_the_robot_does_not_notice_the_lidar():
    pytest.importorskip("ziglang")
    from sil import SilRobot
    end = []
    for lidar in (False, True):
        r = SilRobot(LD.room("rooms"), settle_s=0.5, lidar=lidar)
        t0 = r.t_ms
        r.console("reset", 0.3)
        for _ in range(15):
            r.L.sil_console(b"vel 0.3 0.2")
            r.run(0.1)
        end.append((r.d.qpos.copy(), r.log))
    assert np.array_equal(end[0][0], end[1][0]) and end[0][1] == end[1][1]
    scans = r.lidar.take()
    assert len(scans) == (r.t_ms - t0 + 500) // 100 and r.lidar.take() == []
    assert SilRobot(settle_s=0.1).lidar is None                 # off unless asked for
