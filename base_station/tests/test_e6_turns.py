"""E6_GAPS.md A1 (2026-12-25): turning on the spot is smooth at every speed and programmed turns finish. The corners
used to swing between the spin's and the arc's angles, because the choice was made from the speed loops' output."""
import importlib.util
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
pytest.importorskip("mujoco")
if importlib.util.find_spec("ziglang") is None:
    pytest.skip("ziglang not installed (pip install ziglang)", allow_module_level=True)
sys.path.insert(0, str(ROOT / "sim" / "sil"))
import sil as S  # noqa: E402


class Yaw:
    """The body's true heading, counted past 180 deg."""

    def __init__(self, r):
        self.r, self.total, self.last = r, 0.0, self._now(r)

    @staticmethod
    def _now(r):
        m = r.d.xmat[r.r.body]
        return math.degrees(math.atan2(m[3], m[0]))

    def add(self):
        a = self._now(self.r)
        self.total += (a - self.last + 180.0) % 360.0 - 180.0
        self.last = a


def robot():
    r = S.SilRobot()
    r.console("reset", 0.3)
    r.log = ""
    return r


@pytest.mark.parametrize("w", [0.8, -1.2, 2.0])
def test_a_held_spin_is_smooth(w):
    r = robot()
    y, rates = Yaw(r), []
    for i in range(50):                                        # 5 s, the command refreshed every 0.1 s
        r.console(f"vel 0 {w}", 0.1)
        y.add()
        if i >= 10:                                            # after the corners have swung over
            rates.append(float(r.d.qvel[5]))
    assert y.total == pytest.approx(math.degrees(w * 5.0), rel=0.10)
    assert min(abs(x) for x in rates) > 0.85 * abs(w)          # never stops to swing the corners again
    assert math.hypot(*r.pos()[:2]) < 0.06                     # on the spot
    assert "Tilt" not in r.log and "Stuck" not in r.log


@pytest.mark.parametrize("deg", [90, -90, 180])
def test_a_programmed_turn_finishes(deg):
    r = robot()
    y = Yaw(r)
    r.console(f"turn {deg}", 0.1)
    for _ in range(80):
        r.run(0.1)
        y.add()
    assert "Done." in r.log and "Stuck" not in r.log
    assert y.total == pytest.approx(deg, abs=3.0)


def test_a_square_ends_where_it_started():
    r = robot()
    r.console("square 60", 0.1)
    for _ in range(400):
        r.run(0.1)
        if "Done." in r.log:
            break
    assert "Done." in r.log and "Stuck" not in r.log
    assert math.hypot(*r.pos()[:2]) < 0.03


def test_the_set_up_commands_point_the_corners_where_the_guide_says():
    """E6_GAPS.md A2: each command typed once, wheels in the air (E6_COMMISSIONING.md section 4, bench S3.2, S7.4)."""
    us = {}
    docs = [(ROOT / "product" / "rover" / n).read_text(encoding="utf-8")
            for n in ("E6_COMMISSIONING.md", "BENCH_2A_STAGES.md", "BENCH_2A.md")]
    r = S.SilRobot(stand_m=0.10)
    r.console("reset", 0.3)
    want = {"vel 0 0.01": (-46, 46, 43, -43), "vel 0.01 0": (0, 0, 0, 0), "drive 20 -60 2000": (60, 22, -57, -19),
            "drive 20 60 2000": (-22, -60, 19, 57)}            # front-left, front-right, rear-left, rear-right
    for cmd, deg in want.items():
        assert all(cmd in d for d in (docs[:1] if cmd == "vel 0 0.01" else docs)), cmd   # the spin: a warning there
        r.console(cmd, 2.5)
        us[cmd] = [int(u) for u in r.servo_us]
        got = [(u - 1500) / S.SERVO_US_PER_DEG for u in us[cmd]]
        assert got == pytest.approx(deg, abs=1.0), cmd
    # D-047: the scale is the pulse change between a corner's two ends over the angle turned
    left, right, spin = us["drive 20 -60 2000"], us["drive 20 60 2000"], us["vel 0 0.01"]
    for corner, far, change in ((0, left, 1179), (1, right, 1179), (2, left, 1105), (3, right, 1105)):
        assert abs(far[corner] - spin[corner]) == pytest.approx(change, abs=3), corner
        assert all(f"{change} us" in d for d in docs[:2])


def test_a_slow_tight_arc_stays_an_arc():
    r = robot()
    y = Yaw(r)
    for _ in range(50):
        r.console("vel 0.05 0.5", 0.1)                         # tighter than the 60 deg lock allows
        y.add()
    assert 0.0 < y.total < math.degrees(0.5 * 5.0)             # the tightest arc turns slower than asked
    assert math.hypot(*r.pos()[:2]) > 0.15                     # and it moves along: not a spin
    assert "Tilt" not in r.log and "Stuck" not in r.log


# E6_GAPS.md A10 (2026-12-25): the setup's speed limit used to be applied after the speed loops. Both sides reached the
# same ceiling and the turn was lost: these commands drove straight on.
@pytest.mark.parametrize("setup, limit", [("flat", 0.50), ("rough", 0.35), ("slope", 0.25)])
def test_a_full_speed_arc_still_turns_in_every_setup(setup, limit):
    r = robot()
    r.console(f"setup {setup}", 0.3)
    y, fast = Yaw(r), 0.0
    for _ in range(30):
        r.console("vel 0.5 0.5", 0.1)
        y.add()
        fast = max(fast, math.hypot(*r.d.qvel[:2]))
    assert y.total > 25.0
    assert fast < limit * 1.10                                 # and the limit still holds


def test_it_steers_while_climbing_the_ramp():
    import demo as D
    d = D.Demo("slope")
    d.setup(2)
    d.step(0.3)
    d.step(6, fwd=1)
    assert d.tilt_deg() > 18
    y = Yaw(d.r)
    for _ in range(25):
        d.step(0.1, fwd=1, turn=1)
        y.add()
    assert y.total > 18.0                                      # 4 deg before the fix


@pytest.mark.parametrize("setup", ["rough", "slope"])
def test_programmed_moves_finish_in_the_slower_setups(setup):
    r = robot()
    r.console(f"setup {setup}", 0.3)
    r.log = ""
    r.console("go 100", 0.1)
    for _ in range(120):
        r.run(0.1)
        if "Done." in r.log:
            break
    assert "Done." in r.log and "Stuck" not in r.log
    assert r.pos()[0] == pytest.approx(1.0, abs=0.03) and abs(r.pos()[1]) < 0.03


def test_the_learners_slider_setting_keeps_the_teaching_speed():
    """teaching_rules.md: learners drive in Flat at 0.25 m/s or less, and the phone page opens at 45 %. 60 % is too fast."""
    rules = (ROOT / "product/rover/manual_e6/teaching_rules.md").read_text(encoding="utf-8")
    page = (ROOT / "firmware/lib/SalboticsRobot/src/dashboard_html.h").read_text(encoding="utf-8")
    assert "Top speed at 45 %" in rules and "60 % is already 0.31 m/s" in rules
    # autocomplete off: a browser must not bring back the last driver's setting when the page is reloaded
    assert 'id="vmax" min="20" max="100" value="45" autocomplete="off"><span class="num" id="vmaxv">45 %' in page
    r = robot()
    for pct, told in ((45, 0.23), (60, 0.31)):
        for _ in range(15):
            r.console(f"rc {pct} 0", 0.2)
        assert r.vx() == pytest.approx(told, abs=0.015), pct
        assert (r.vx() <= 0.25) == (pct == 45)
