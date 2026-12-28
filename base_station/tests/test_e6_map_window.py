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


# ------------------------------------------------------------ the map saves itself (owner, 2026-12-28)
def files(folder):
    return {p.name: p.read_bytes() for p in folder.iterdir() if "waiting" not in p.name}


@pytest.fixture()
def maps(tmp_path, monkeypatch):
    monkeypatch.setattr(D, "MAPS", tmp_path)
    return tmp_path


@pytest.fixture(scope="module")
def saved_by_itself(tmp_path_factory):
    """A short drive after which nobody pressed S, and the program is simply gone."""
    folder = tmp_path_factory.mktemp("maps")
    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(D, "MAPS", folder)
        d = D.Demo("rooms", autosave=True)
        d.show_map(True)
        assert d.map.note == ""
        d.step(2.5, 1, 0)
        d.step(1.5, 0, 1)
        d.step(0.5)
        assert "rooms.auto.npz" not in files(folder)             # the first copy does not count yet
        d.step(5.5)
        assert "autosaved at" in d.map.text()[1]
    return files(folder)["rooms.auto.npz"]


def test_after_a_crash_the_last_map_is_offered_and_the_robot_finds_its_place(saved_by_itself, maps):
    (maps / "rooms.auto.npz").write_bytes(saved_by_itself)
    d = D.Demo("rooms", autosave=True)
    d.show_map(True)
    d.step(0.3)
    assert "L loads it" in d.map.text()[1] and d.map.mapper.finder is None      # offered, not forced
    d.step(1.0, 1, 0)                                            # not where it stood when the map began
    d.load_map()
    assert "rooms.auto.npz loaded" in d.map.note
    for _ in range(12):
        d.step(0.5, 0, 1)
        if d.map.fix.state == "ok":
            break
    assert d.map.fix.state == "ok" and d.map.error_m < 0.05


def test_a_robot_lifted_while_mapping_does_not_spoil_the_autosaved_map(maps):
    d = D.Demo("rooms", autosave=True)
    d.show_map(True)
    d.step(10.6)
    good = files(maps)
    assert "rooms.auto.npz" in good
    d.step(4.3)                                                  # a second copy waits; now someone lifts the robot
    d.carry((4.0, 0.2, 170))                                     # here it said "sure", 4 m off, until 2026-12-28 (JUMP in e6_map.py)
    d.step(3.0)
    assert d.map.fix.state != "ok" and files(maps) == good


def test_a_map_just_begun_does_not_replace_a_bigger_one(saved_by_itself, maps):
    big = V.M.Mapper(lidar_xy=V.LD.MOUNT[:2])
    big.free[100:400, 100:400], big._seen = 5, (np.array([100, 100]), np.array([399, 399]))
    big.save(maps / "rooms.auto.npz", start=np.zeros(3))
    before = files(maps)
    d = D.Demo("rooms", autosave=True)
    d.show_map(True)
    d.step(11.0)
    assert files(maps) == before and "L loads it" in d.map.note
    (maps / "rooms.auto.npz").write_bytes(b"PK broken")          # but it does replace one that cannot be read
    d.step(5.5)
    assert "autosaved at" in d.map.note


def test_the_map_saved_by_hand_is_never_touched_and_the_newest_is_loaded(driven, saved_by_itself, maps):
    import os
    driven.save_map()
    (maps / "rooms.auto.npz").write_bytes(saved_by_itself)
    hand, auto = maps / "rooms.npz", maps / "rooms.auto.npz"
    mine = hand.read_bytes()
    for newest, other in ((hand, auto), (auto, hand)):
        os.utime(other, (1000, 1000)), os.utime(newest, (2000, 2000))
        m = V.LiveMap()
        m.put(("new", np.zeros(3), str(auto)))
        m.put(("load", str(hand)))
        assert m.note == f"{newest.name} loaded" and m.searching()
    auto.write_bytes(b"PK broken")                               # the newest cannot be read: the other one, and it says so
    m.put(("load", str(hand)))
    assert m.note.startswith("rooms.npz loaded (rooms.auto.npz cannot be read") and hand.read_bytes() == mine


def test_a_full_disk_does_not_stop_the_map(maps, monkeypatch):
    d = D.Demo("rooms", autosave=True)
    d.show_map(True)

    def full(*a, **k):
        raise OSError("no space left")
    monkeypatch.setattr(V.M.Mapper, "save", full)
    d.step(1.0)
    assert "autosave failed" in d.map.note and d.map.fix.state == "ok"


def test_without_the_window_nothing_is_saved_by_itself(maps):
    d = D.Demo("rooms")
    d.show_map(True)
    d.step(11.0)
    assert not list(maps.iterdir())
