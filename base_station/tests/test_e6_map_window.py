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
        assert (im == colour).all(-1).sum() > (5 if colour == V.WHEEL_LINE else 20), colour      # it lies mostly under the blue one
    left, right = driven.map.text()
    assert left.count("\n") == right.count("\n") == 3 and right.startswith("sure")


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


# ------------------------------------------------------------ CP-L4: the keys S, L and P
def test_save_carry_load_and_find(driven, tmp_path, monkeypatch):
    monkeypatch.setattr(D, "MAPS", tmp_path)
    d = D.Demo("rooms")
    d.show_map(True)
    d.load_map()
    assert "none saved" in d.map.note and d.map.mapper.finder is None      # no file: the map goes on as it was
    driven.save_map()
    assert "saved as rooms.npz" in driven.map.note and driven.map.text()[1].endswith("rooms.npz")
    d.carry((1.6, 0.2, 100))                                     # another day, another place
    d.load_map()
    assert d.map.searching()
    d.step(0.4)
    for _ in range(12):
        if d.map.fix.state != "search":
            break
        assert "NOT SURE" in d.map.text()[1] and d.map.image(300, 200).shape == (200, 300, 3)
        d.step(0.5, 0, 1)
    assert d.map.fix.state == "ok" and d.map.error_m < 0.05
    d.step(0.5, 0, 1)
    assert (d.map.image(300, 300) == V.MAP_LINE).all(-1).any() and d.map.wheel_error_m < 0.1


def test_a_lost_or_searching_map_is_not_saved(driven, tmp_path):
    m = V.LiveMap()
    m.put(("save", str(tmp_path / "x.npz")))
    assert m.note.startswith("not saved") and not list(tmp_path.iterdir())
    (tmp_path / "x.npz").write_bytes(b"PK no map")
    m.put(("load", str(tmp_path / "x.npz")))
    assert "cannot be read" in m.note and m.mapper.finder is None


def test_carrying_needs_a_standing_robot_in_a_room():
    d = D.Demo("flat")
    d.carry()
    assert "places to map" in d.notes[-1] and abs(d.r.pos()[0]) < 0.05
    d = D.Demo("twins")
    d.step(1.0, 1, 0)
    x = d.r.pos()[0]
    d.carry((4, 0, 0))
    assert "stop before" in d.notes[-1] and abs(d.r.pos()[0] - x) < 0.01
    d.step(1.0)
    d.carry()                                                    # anywhere free
    a = d.r.pos()[:2].copy()
    d.step(0.5)
    assert np.hypot(*(d.r.pos()[:2] - a)) < 0.02 and not any(n.startswith("STOP") for n in d.notes)
