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


@pytest.mark.parametrize("cmd", ["go 250", "vel 0.5 0"])
def test_stones_are_not_a_tilt(cmd):                          # the body really leans 5 deg at most
    r = S.SilRobot(D.world("rough"))
    r.console("reset", 0.3)
    r.log = ""
    r.console(cmd, 0.1)
    for _ in range(80):
        r.run(0.1) if cmd.startswith("go") else r.console(cmd, 0.1)
    assert "STOP: tilted" not in r.log
    if cmd.startswith("vel"):                                 # with `go`, 1 run in 8 still warned once
        assert "Tilt" not in r.log


@pytest.mark.parametrize("deg, within_s", [(35, 0.5), (45, 0.3), (-45, 0.3)])
def test_a_real_tilt_still_stops_it(deg, within_s):
    r = S.SilRobot(stand_m=0.1)
    r.console("reset", 0.3)
    r.run(1.0)
    r.log = ""
    r.imu_tilt_deg = deg
    r.run(within_s)
    assert "STOP: tilted" in r.log
