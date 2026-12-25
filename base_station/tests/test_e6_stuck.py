"""E6_GAPS.md A3: a ramp must not read as "Stuck", and spinning wheels still must. Real firmware in MuJoCo (Simulated)."""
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
