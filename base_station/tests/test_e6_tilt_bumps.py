"""E6_GAPS.md A8: stones do not read as a tilt; a real tilt still stops the robot. Real firmware in MuJoCo (Simulated)."""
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


def drive_over_stones(cmd, stones):
    r = S.SilRobot(stones)
    r.console("reset", 0.3)
    r.log = ""
    r.console(cmd, 0.1)
    for _ in range(80):
        r.run(0.1) if cmd.startswith("go") else r.console(cmd, 0.1)
    return r.log


def stones(seed):
    """The demo's stones (seed 14), laid out again from another seed."""
    real = D.random.Random
    D.random.Random = lambda _n: real(seed)
    try:
        return D.world("rough")
    finally:
        D.random.Random = real


def test_stones_are_not_a_tilt_with_go():                     # the body really leans 5 deg at most
    assert "STOP: tilted" not in drive_over_stones("go 250", D.world("rough"))


def test_stones_never_stop_it_and_warn_in_half_the_layouts_at_most():
    """D-052 (owner, 2026-12-29): one layout says little. Over 60 layouts 23 gave a false "select Slope" warning, none a stop."""
    logs = [drive_over_stones("vel 0.5 0", stones(s)) for s in [14, *range(201, 216)]]
    assert not any("STOP: tilted" in x for x in logs)
    assert sum("Tilt " in x for x in logs) <= len(logs) // 2


@pytest.mark.parametrize("deg, within_s", [(35, 0.5), (45, 0.3), (-45, 0.3)])
def test_a_real_tilt_still_stops_it(deg, within_s):
    r = S.SilRobot(stand_m=0.1)
    r.console("reset", 0.3)
    r.run(1.0)
    r.log = ""
    r.imu_tilt_deg = deg
    r.run(within_s)
    assert "STOP: tilted" in r.log
