"""The keyboard demo (sim/sil/demo.py): its keys reach the real firmware and the scenes do what their hints say."""
import math
import re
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


# Lesson 1 (product/rover/manual_e6/lesson_1_*.md): what the teacher's guide promises is what the simulator does.
LESSON = Path(__file__).resolve().parents[2] / "product" / "rover" / "manual_e6"


@pytest.mark.parametrize("setup, name, mps", [(0, "Flat", 0.50), (1, "Rough", 0.35), (2, "Slope", 0.25)])
def test_lesson_stop_reading(setup, name, mps):
    d = D.Demo("flat")
    d.setup(setup)
    d.step(0.3)
    d.step(6, fwd=1)
    seen = int(re.search(r"STOP: obstacle (\d+) mm", "\n".join(d.notes)).group(1))
    row = re.search(rf"\| {name} \| (\d+) mm \| about (\d+) mm \| about (\d+) mm",
                    (LESSON / "lesson_1_teacher.md").read_text(encoding="utf-8"))
    predicted, told, still = map(int, row.groups())
    assert predicted == round(120 + 400 * mps + 145)
    assert abs(seen - told) <= 10 and abs(d.r.tof_mm[2] - still) <= 15


def test_lesson_estop_coasts_much_further_than_letting_go():
    far = {}
    for how in ("let go", "e-stop"):
        d = D.Demo("flat")
        d.step(2, fwd=-1)
        x = d.r.pos()[0]
        if how == "e-stop":
            d.toggle_estop()
        d.step(2)
        far[how] = abs(d.r.pos()[0] - x)
    assert far["let go"] < 0.08 and 0.18 < far["e-stop"] < 0.30


def test_lesson_slope_holds_then_rolls_after_the_estop():
    d = D.Demo("slope")
    d.setup(2)
    d.step(0.3)
    d.step(10, fwd=1)
    x = d.r.pos()[0]
    d.step(3)
    assert abs(d.r.pos()[0] - x) < 0.03
    d.toggle_estop()
    d.step(4)
    assert x - d.r.pos()[0] > 1.5


def test_lesson_kerb_needs_its_own_setup():
    d = D.Demo("kerb")
    d.step(5, fwd=1)
    assert said(d, "STOP: obstacle") and d.r.pos()[2] < 0.02
    d = D.Demo("kerb")
    d.setup(3)
    d.step(0.3)
    d.step(0.6, turn=1)
    assert said(d, "obstacle stop off") and said(d, "steering locked straight")


# Lesson 2: the numbers in lesson_2_teacher.md
def turn(d, angle, **keys):
    """Hold the keys until the body has turned by `angle` deg: seconds taken, and the size of the path across."""
    def yaw():
        m = d.r.d.xmat[d.r.r.body]
        return math.degrees(math.atan2(m[3], m[0]))
    t, total, last, ys = 0.0, 0.0, yaw(), []
    while abs(total) < angle and t < 30:
        d.step(0.05, **keys)
        t, now = t + 0.05, yaw()
        total, last = total + (now - last + 180) % 360 - 180, now
        ys.append(d.r.pos()[1])
    return t, max(ys) - min(ys)


def test_lesson_2_turn_on_the_spot_and_circle():
    t, _ = turn(D.Demo("flat"), 360, turn=1)
    assert 11.5 < t < 13
    t, across = turn(D.Demo("flat"), 360, fwd=1, turn=1)
    assert 16 < t < 18.5 and 2.15 < across < 2.45


@pytest.mark.parametrize("setup, words", [(2, "no spin on a slope"), (3, "steering locked straight")])
def test_lesson_2_setups_refuse_a_spin(setup, words):
    d = D.Demo("flat")
    d.setup(setup)
    d.step(0.3)
    if setup == 2:
        t, _ = turn(d, 90, turn=1)
        assert 8 < t < 13
    else:
        d.step(2, turn=1)
        assert abs(d.r.pos()[0]) < 0.02
    assert said(d, words)


def test_lesson_2_it_does_not_see_behind():
    d = D.Demo("flat")
    turn(d, 180, turn=1)
    d.step(0.5)
    d.step(6, fwd=-1)
    assert d.r.pos()[0] > 1.2 and not said(d, "STOP")       # against the box (its near face is at 1.6 m)


# Lesson 3: the numbers in lesson_3_teacher.md
def test_lesson_3_sums():
    guide = (LESSON / "lesson_3_teacher.md").read_text(encoding="utf-8")
    rows = {"Force along the slope": lambda s, t: f"{12.04 * 9.81 * s:.0f} N",
            "Torque for each wheel": lambda s, t: f"{12.04 * 9.81 * s / 6 * 0.065:.2f} N·m",
            "Share of the motor's maximum": lambda s, t: f"{100 * 12.04 * 9.81 * s / 6 * 0.065 / 2.45:.0f} %",
            "Grip needed": lambda s, t: f"{t:.2f}"}
    for name, f in rows.items():
        a, b = (f(math.sin(math.radians(g)), math.tan(math.radians(g))) for g in (20, 32))
        assert f"| {name} | {a} | {b} |" in guide


@pytest.mark.parametrize("setup, seconds, capped", [(2, 10.5, False), (1, 7.5, False), (0, 10.5, True)])
def test_lesson_3_ramp_times(setup, seconds, capped):
    d = D.Demo("slope")
    d.setup(setup)
    d.step(0.3)
    on = 0.0
    for _ in range(340):
        d.step(0.05, fwd=1)
        if d.tilt_deg() > 18:
            on += 0.05
        elif on > 1:
            break
    assert on == pytest.approx(seconds, abs=0.7)
    assert said(d, "select Slope") == capped


def test_lesson_3_too_steep_holds_but_lets_it_back_down():
    d = D.Demo("steep")
    d.setup(2)
    d.step(0.3)
    for _ in range(25):
        d.step(1.5, fwd=1)
        d.step(0.3)
        if d.tilt_deg() > 29:
            break
    assert any(n.startswith("STOP: tilted") for n in d.notes)
    x = d.r.pos()[0]
    d.step(3, fwd=1)
    assert d.r.pos()[0] < x + 0.05
    d.step(0.3)
    d.step(4, fwd=-1)
    assert d.tilt_deg() < 3


# Lesson 4: the answers in lesson_4_teacher.md
def dead_stop(d, limit, **keys):
    """Hold the keys until the robot names dead motors: seconds taken (None: it named none), and the latest message."""
    before, t = [n for n in d.notes if "motor not pulling" in n], 0.0
    while t < limit:
        d.step(0.1, **keys)
        t += 0.1
        new = [n for n in d.notes if n.startswith("STOP: motor not pulling") and n not in before]
        if new:
            return t, new[-1]
    return None, ""


def lesson_4_row(card):
    guide = (LESSON / "lesson_4_teacher.md").read_text(encoding="utf-8")
    return re.search(rf"\| {card} \(F\d\) \| ([^|]+) \| (\d) \| ([^|]+) \|", guide).groups()


@pytest.mark.parametrize("card, todo", [("A", "Reset, then drive it back slowly"), ("C", "Reset, then drive back on flat ground"),
                                        ("D", "Do not drive: block wheels, switch off, carry (2 people)")])
def test_lesson_4_cards(card, todo):
    names, working, after = lesson_4_row(card)
    assert len(names.split(",")) == 6 - int(working) == len(D.CARDS[card])
    d = D.Demo("flat", card)
    d.step(1)
    t, message = dead_stop(d, 20, fwd=-1)
    assert message == f"STOP: motor not pulling: {names}. {todo}"
    assert t == pytest.approx(float(after.split()[0]), abs=1)
    d.step(0.3)
    d.reset()
    d.step(0.3)
    assert said(d, "Reset refused") == (card == "D")
    if card == "A":                                         # a restart repairs nothing, and the card is still in
        d.load(d.scene, d.card)
        assert dead_stop(d, 20, fwd=-1)[1] == message


def test_lesson_4_healthy_card_says_nothing_and_a_dead_motor_cannot_be_seen():
    end = {}
    for card in "AB":
        d = D.Demo("flat", card)
        d.step(1)
        d.step(5, fwd=-1)
        end[card] = d.r.pos()[:2]
        assert max(d.r.wheel_rpm()) - min(d.r.wheel_rpm()) < 3 and not said(d, "not pulling")
    assert math.dist(end["A"], end["B"]) < 0.05
    assert dead_stop(d, 15, fwd=-1)[0] is None              # d is card B: 20 s in all
    assert lesson_4_row("B")[:2] == ("none", "6")


def test_lesson_4_three_dead_on_the_ramp():
    d = D.Demo("slope", "C")
    d.setup(2)
    d.step(0.3)
    assert dead_stop(d, 15, fwd=1)[0] and d.tilt_deg() > 18
    x = d.r.pos()[0]
    d.step(4)
    assert abs(d.r.pos()[0] - x) < 0.01
    for _ in range(3):                                      # it may name the third motor only on the way down
        d.reset()
        d.step(0.3)
        if dead_stop(d, 12, fwd=-1)[0] is None:
            break
        d.step(0.3)
    assert abs(d.r.pos()[2]) < 0.02 and any("rear-left, front-left, middle-right" in n for n in d.notes)


def test_lesson_3_kerb_up_and_off_again_without_a_stop():
    d, high = D.Demo("kerb"), 0.0
    d.setup(3)
    d.step(0.3)
    for _ in range(160):
        d.step(0.1, fwd=1)
        high = max(high, d.tilt_deg())
    assert d.r.pos()[2] > 0.14 and 24 < high < 28
    d.step(0.3)
    d.step(10, fwd=-1)
    assert d.r.pos()[2] < 0.02 and not said(d, "STOP")
