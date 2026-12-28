"""CP-L3 (D-049): the live map beside the keyboard demo, without its windows: what goes in, what it shows, and that the robot
does not notice."""
import pickle
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("mujoco")
if sys.platform != "win32":
    pytest.skip("the firmware DLL is built for Windows", allow_module_level=True)
pytest.importorskip("ziglang")
ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "sim" / "sil"), str(ROOT / "sim")]
import demo as D  # noqa: E402
import mapview as V  # noqa: E402


@pytest.fixture(scope="module")
def driven():
    d = D.Demo("rooms")
    d.show_map(True)
    d.step(2.5, 1, 0)
    d.step(1.5, 0, 1)
    return d


def test_the_map_grows_while_driving(driven):
    m = driven.map
    assert m.fix.state == "ok" and m.error_m < 0.03
    assert m.path[-1][0] > 0.8 and len(m.wheels) > 20
    assert m.mapper.walls().sum() > 300
    assert not any("pose x" in n for n in driven.notes)          # our question to the robot stays off the panel


def test_the_picture_shows_robot_walls_and_both_paths(driven):
    im = driven.map.image(600, 500)
    assert im.shape == (500, 600, 3)
    for colour in (V.UNSEEN, V.FLOOR, V.WALL, V.MAP_LINE, V.BEAM, V.WHEEL_LINE):
        assert (im == colour).all(-1).sum() > 20, colour
    left, right = driven.map.text()
    assert left.count("\n") == right.count("\n") == 2 and right.startswith("sure")


def test_it_draws_before_the_first_turn_of_the_lidar():
    m = V.LiveMap()
    assert (m.image(300, 200) == V.UNSEEN).all() and "waiting" in m.text()[1]


def test_the_robot_drives_the_same_with_the_map_on():
    end = []
    for on in (False, True):
        d = D.Demo("rooms")
        if on:
            d.show_map(True)
        d.step(1.5, 1, 0)
        d.step(0.5, 0, 1)
        end.append((d.r.d.qpos.copy(), d.notes))
    assert np.array_equal(end[0][0], end[1][0]) and end[0][1] == end[1][1]


def test_a_new_scene_starts_a_new_map_and_off_means_off():
    d = D.Demo("rooms")
    assert d.map is None and d.r.lidar is None                   # off unless asked for
    d.show_map(True)
    d.step(0.5)
    d.load("corridor")
    assert d.map.fix is None and d.r.lidar is not None
    d.step(0.5)
    assert d.map.fix is not None
    d.show_map(False)
    d.step(0.2)
    assert d.map is None and d.r.lidar is None


def test_what_goes_to_the_other_process_can_travel():
    sent = []

    class To:
        def put(self, msg):
            sent.append(pickle.loads(pickle.dumps(msg)))

    d = D.Demo("rooms")
    d.show_map(True, To())
    d.step(0.6)
    assert {m[0] for m in sent} == {"new", "pose", "turn"}
    here = V.LiveMap()
    for msg in sent:
        here.put(msg)
    assert here.fix.state == "ok"


def test_the_panel_shows_the_speed_along_the_robot():
    d = D.Demo("rooms")
    while abs(d.r.d.xmat[d.r.r.body][0]) > 0.15:                  # turn until it faces across the hall
        d.step(0.05, 0, 1)
    d.step(0.3)
    d.step(0.6, 1, 0)
    assert d.speed() > 0.2 > abs(d.r.vx())


def test_every_place_to_map_has_a_hint_and_the_old_scenes_are_unchanged():
    assert all(n in D.HELP for n in D.SCENES + D.ROOMS)
    assert D.SCENES == ("flat", "rough", "slope", "kerb", "steep") and not set(D.SCENES) & set(D.ROOMS)
