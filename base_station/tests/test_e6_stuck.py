"""E6_GAPS.md A3, A11: a ramp or a wall alongside must not read as "Stuck", and spinning wheels still must. Real firmware in MuJoCo (Simulated)."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim" / "sil"))
pytest.importorskip("mujoco")
pytest.importorskip("ziglang")
if sys.platform != "win32":
    pytest.skip("the firmware DLL is built for Windows", allow_module_level=True)

import demo as D  # noqa: E402
import sil as S  # noqa: E402

LASER_NOISE = 0.015                                  # Assumption: 1.5 % of the distance, one standard deviation


class Noisy(S.SilRobot):
    def _cone_mm(self, k):
        mm = super()._cone_mm(k)
        return mm if mm >= 2000 else int(round(mm * (1 + self.rng.normal(0, LASER_NOISE))))


def robot(geoms, setup="slope", **kw):
    r = Noisy(geoms, **kw)
    r.console("reset", 0.3)
    r.console(f"setup {setup}", 0.3)
    r.log = ""
    return r


@pytest.mark.parametrize("deg", [3, 5, 10, 15])
def test_a_planned_move_up_a_ramp_is_not_stuck(deg):
    r = robot([D.ramp(deg, 4.0)])
    r.console("go 200", 0.1)
    r.run(9.0)
    assert "Stuck" not in r.log
    assert "Done." in r.log


def test_wheels_that_spin_without_moving_are_still_stuck():
    """Held off the ground with a wall 1.0 m ahead: the wheels turn, the laser distance stays."""
    r = robot([("wall", (1.1, 0.0, 0.3), (0.1, 0.6, 0.3))], stand_m=0.10)
    for _ in range(20):                              # 0.25 m/s for 2 s: 50 cm on the wheels
        r.console("vel 0.25 0", 0.1)
    assert "Stuck: the wheels turn but the front laser shows no progress" in r.log


def forward(r, metres, v=0.25):
    """Holds the forward key until it has come this far, 1.5 times the planned time at most; returns how far it came."""
    x0 = r.d.xpos[r.r.body][0]
    for _ in range(int(metres / v * 15)):
        if r.d.xpos[r.r.body][0] - x0 >= metres:
            break
        r.console(f"vel {v} 0", 0.1)
    return r.d.xpos[r.r.body][0] - x0


@pytest.mark.parametrize("setup", ["flat", "slope"])
def test_driving_along_a_wall_or_a_corridor_is_not_stuck(setup):
    """A11: the side lasers look 45 deg out, so beside a wall their distance stays the same. Before the fix: 12 stops in 2.5 m."""
    walls = [("left", (2.0, 0.70, 0.5), (4.0, 0.05, 0.5)), ("right", (2.0, -0.75, 0.5), (4.0, 0.05, 0.5))]
    r = robot(walls, setup)
    assert forward(r, 2.0) >= 2.0
    assert "Stuck" not in r.log and min(r.tof_mm[:2]) < 1200      # and it did see the walls


def test_past_furniture_with_nothing_ahead_is_not_stuck():
    r = robot([("desk", (1.6, 0.85, 0.4), (0.6, 0.3, 0.4)), ("box", (2.6, -0.8, 0.3), (0.2, 0.3, 0.3))], "rough")
    assert forward(r, 2.0) >= 2.0 and "Stuck" not in r.log


def test_spinning_beside_a_wall_with_something_ahead_is_still_stuck():
    r = robot([("wall", (1.0, 0.0, 0.3), (0.1, 0.6, 0.3)), ("side", (0.5, 0.7, 0.3), (0.8, 0.1, 0.3))], stand_m=0.10)
    forward(r, 0.5)
    assert "Stuck: the wheels turn but the front laser shows no progress" in r.log
