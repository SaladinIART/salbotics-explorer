"""The keyboard demo (sim/sil/demo.py): its keys reach the real firmware and the scenes do what their hints say."""
import sys
from pathlib import Path

import pytest

pytest.importorskip("mujoco")
pytest.importorskip("ziglang")
if sys.platform != "win32":
    pytest.skip("the firmware DLL is built for Windows", allow_module_level=True)
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "sim" / "sil"))
import demo as D  # noqa: E402


def said(d, text):
    return any(text in n for n in d.notes)


def test_obstacle_stop_needs_a_fresh_press():
    d = D.Demo("flat")
    d.step(5, fwd=1)
    assert said(d, "STOP: obstacle") and d.latched and abs(d.r.vx()) < 0.02
    x = d.r.pos()[0]
    d.step(1, fwd=1)                                        # still held: no creeping
    assert abs(d.r.pos()[0] - x) < 0.02
    d.step(0.3)
    d.step(1, fwd=-1)
    assert not d.latched and d.r.pos()[0] < x - 0.1


def test_estop_needs_release_and_reset():
    d = D.Demo("flat")
    d.toggle_estop()
    d.step(0.5, fwd=1)
    d.toggle_estop()
    d.step(0.3)
    x = d.r.pos()[0]
    d.step(0.6, fwd=-1)
    assert said(d, "reset needed") and abs(d.r.pos()[0] - x) < 0.02
    d.step(0.2)
    d.reset()
    d.step(0.2)
    d.step(0.8, fwd=-1)
    assert d.r.pos()[0] < x - 0.1


def test_held_spin_is_steady():
    d = D.Demo("flat")
    d.step(1, turn=1)
    for _ in range(6):
        d.step(0.5, turn=1)
        assert 0.4 < d.r.d.qvel[5] < 0.6
    assert not said(d, "Tilt")


def test_knees_down_without_a_fault():
    d = D.Demo("flat")
    d.knees("down")
    d.step(5)
    assert said(d, "Knees low") and not said(d, "knee fault")


@pytest.mark.parametrize("scene, setup, seconds, height", [("slope", 2, 18, 1.0), ("kerb", 3, 16, 0.14)])
def test_climbs(scene, setup, seconds, height):
    d = D.Demo(scene)
    d.setup(setup)
    d.step(0.3)
    d.step(seconds, fwd=1)
    assert d.r.pos()[2] > height


def test_steep_ramp_ends_in_the_tilt_hold():
    d = D.Demo("steep")
    d.setup(2)
    d.step(0.3)
    for _ in range(25):
        d.step(1.5, fwd=1)
        d.step(0.3)
        if said(d, "tilted 30 deg"):
            return
    raise AssertionError(d.notes)
