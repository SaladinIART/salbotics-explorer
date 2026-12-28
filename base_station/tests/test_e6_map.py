"""CP-L2 (D-049): the mapping core on made-up rooms: walls as lines, a lidar and wheels from sums, no simulator."""
import copy
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim"))
import e6_map as M  # noqa: E402

ANGLE = -np.arange(500) * 2 * math.pi / 500                     # clockwise, as the lidar turns


def box(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


ROOM = box(-2, -1.5, 4, 3) + box(2.6, 1.6, 3.4, 2.2) + [(1.0, -1.5, 1.0, -0.6)]         # a room, a table, a short wall
CORRIDOR = box(-2, -0.8, 18, 0.8)


def turned(lines, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [(c * a - s * b, s * a + c * b, c * d - s * e, s * d + c * e) for a, b, d, e in lines]


def look(lines, pose, angle, far=9.5):
    """The true distances from the lidar (150 mm ahead of the middle) at each angle; pose is one per angle."""
    o = pose[:, :2] + 0.15 * np.stack([np.cos(pose[:, 2]), np.sin(pose[:, 2])], -1)
    v = np.stack([np.cos(pose[:, 2] + angle), np.sin(pose[:, 2] + angle)], -1)
    best = np.full(len(angle), np.inf)
    for x0, y0, x1, y1 in lines:
        ex, ey = x1 - x0, y1 - y0
        den = v[:, 0] * ey - v[:, 1] * ex
        den = np.where(np.abs(den) < 1e-12, 1e-12, den)
        t = ((x0 - o[:, 0]) * ey - (y0 - o[:, 1]) * ex) / den
        u = ((x0 - o[:, 0]) * v[:, 1] - (y0 - o[:, 1]) * v[:, 0]) / den
        best = np.where((t > 0.03) & (u >= 0) & (u <= 1) & (t < best), t, best)
    return np.where(best <= far, best, 0.0)


def drive(lines, way, scale=1.0, bend=0.0, seed=1, m=None, start=None, wheels_from=(0.0, 0.0, 0.0), t0=0):
    """Drives from point to point at 0.4 m/s; the wheels measure `scale` too far and turn `bend` rad too much a metre.
    Returns the mapper and per turn (t, true pose, wheels' pose, Fix)."""
    rng = np.random.default_rng(seed)
    m = m or M.Mapper()
    p = np.array(start if start is not None else (0.0, 0.0, 0.0))
    o = np.array(wheels_from)
    log, t, w = [], t0, 0
    m.odometry(t, *o)
    while w < len(way) and t < t0 + 120_000:
        poses, times = [], []
        for _ in range(10):                                     # one turn of the lidar: 10 steps of 10 ms
            dx, dy = way[w][0] - p[0], way[w][1] - p[1]
            e = M.wrap(math.atan2(dy, dx) - p[2])
            v, om = (0.0 if abs(e) > 0.3 else 0.4), max(-0.7, min(0.7, 3 * e))
            step = np.array([v * 0.01, 0.0, om * 0.01])
            p, o = M.compose(p, step), M.compose(o, step * [scale, 1, 1] + [0, 0, bend * v * 0.01])
            t += 10
            m.odometry(t, *o)
            poses.append(p)
            times.append(t)
        r = look(lines, np.repeat(poses, 50, 0), ANGLE)
        r = np.where(r > 0, r + rng.normal(size=500) * 0.008, 0)
        f = m.scan(np.repeat(times, 50), ANGLE, r)
        log.append((t, p.copy(), o.copy(), f))
        if math.hypot(way[w][0] - p[0], way[w][1] - p[1]) < 0.06:
            w += 1
    assert w == len(way)
    return m, log


def error(entry, start=(0.0, 0.0)):
    """(m, deg) against the truth; start: where the robot stood when the map was begun, facing along x."""
    _, p, _, f = entry
    return math.hypot(f.x - p[0] + start[0], f.y - p[1] + start[1]), abs(math.degrees(M.wrap(f.th - p[2])))


ROUND = [(2.2, 0.2), (2.0, 2.3), (-1.2, 2.2), (-1.2, -0.8), (0, 0)] * 2


@pytest.fixture(scope="module")
def once_round():
    return drive(ROOM, ROUND[:5])


@pytest.mark.parametrize("deg", [0, 27])
def test_bad_wheels_are_corrected(deg):
    lines = turned(ROOM, deg)
    way = [turned([(x, y, 0, 0)], deg)[0][:2] for x, y in ROUND]
    m, log = drive(lines, way, scale=1.05, bend=math.radians(3))
    _, p, o, _ = log[-1]
    assert math.hypot(*(o - p)[:2]) > 0.5                        # the wheels alone are far off
    e = np.array([error(v) for v in log])
    assert e[:, 0].max() < 0.10 and e[:, 1].max() < 3 and e[-1, 0] < 0.05
    assert all(v[3].state in ("first", "ok") for v in log)


def test_the_map_shows_the_room(once_round):
    m, _ = once_round
    wall = np.argwhere(m.walls()) * M.CELL_M - m.half
    gap = np.min([np.hypot(*(wall - np.clip(((wall - [a, b]) @ [c - a, d - b]) / ((c - a) ** 2 + (d - b) ** 2), 0, 1)[:, None]
                             * [c - a, d - b] - [a, b]).T) for a, b, c, d in ROOM], 0)
    assert len(wall) > 300 and np.quantile(gap, 0.99) < 0.08     # nothing drawn where there is no wall
    pic = m.picture()
    at = lambda x, y: pic[m.n - 1 - round((y + m.half) / M.CELL_M), round((x + m.half) / M.CELL_M)]
    assert at(0, 0) == 255 and at(10, 10) == 160 and at(-2, 1) == 0


def test_the_distances_to_the_walls_are_right():
    rng = np.random.default_rng(3)
    m = M.Mapper(half_m=2.0)
    for lo, hi in ((0, 80), (30, 50), (0, 10)):                  # the whole map, then parts of it
        i = rng.integers(lo, hi, (12, 2))
        m.hits[i[:, 0], i[:, 1]] = 3
        m._measure(i.min(0), i.max(0))
    w = np.argwhere(m.walls())
    g = np.stack(np.meshgrid(range(m.n), range(m.n), indexing="ij"), -1).reshape(-1, 1, 2)
    true = np.minimum(np.sqrt(((g - w) ** 2).sum(-1)).min(1) * M.CELL_M, M.CAP_M).reshape(m.n, m.n)
    assert np.allclose(m.dist, true, atol=1e-5)


def test_a_plain_corridor_is_weak_only_along_it():
    m, log = drive(turned(CORRIDOR, 27), [turned([(13, 0, 0, 0)], 27)[0][:2]])
    weak = [v[3] for v in log if v[3].state == "weak"]
    assert len(weak) > 30 and not any(v[3].state == "lost" for v in log)
    assert all(abs(M.wrap(2 * (f.weak_dir - math.radians(27)))) < 0.3 for f in weak)
    assert max(error(v)[0] for v in log) < 0.15                  # good wheels carry it through


def test_carried_away_it_says_lost_and_leaves_the_map_alone(once_round):
    m, log = copy.deepcopy(once_round)
    before = m.hits.copy()
    t, _, o, _ = log[-1]
    m, log = drive(ROOM, [(-1.2, 1.0), (-1.2, 2.0)], m=m, start=(-1.0, 1.8, 2.0), wheels_from=o, t0=t)      # the wheels noticed nothing
    assert log[0][3].state == "lost" and not any(v[3].drawn for v in log if v[3].state in ("lost", "search"))
    first = next((k for k, v in enumerate(log) if v[3].state == "ok"), None)
    assert first is None or (first >= 30 and error(log[first])[0] < 0.10)      # after 3 s it searches; found is found right
    if first is None:
        assert np.array_equal(m.hits, before)


def test_carried_along_a_corridor_it_notices_at_the_end_wall():
    m, log = drive(CORRIDOR, [(13, 0), (12, 0)])
    t, p, o, _ = log[-1]
    m, log = drive(CORRIDOR, [(1, 0)], m=m, start=(p[0] - 3.0, 0, p[2]), wheels_from=o, t0=t)
    assert log[0][3].state != "lost"                             # known limit: nothing in view tells it yet
    assert any(v[3].state == "lost" for v in log) and log[-1][3].state in ("lost", "search")


def test_found_again_when_put_back(once_round):
    m, log = copy.deepcopy(once_round)
    t, p, o, _ = log[-1]
    gone = [m.scan(np.full(500, t + 100 * k), ANGLE, np.full(500, 0.7)) for k in range(1, 4)]     # something held around it
    assert gone[-1].state == "lost"
    m, log = drive(ROOM, [(1.5, 0.3), (0, 0.5)], m=m, start=p, wheels_from=o, t0=t + 300)
    assert log[5][3].state == "lost" and log[-1][3].state == "ok" and error(log[-1])[0] < 0.05    # only after 2 s that fit


def test_tilted_it_draws_nothing():
    m = M.Mapper()
    m.odometry(100, 0, 0, 0)
    r = look(ROOM, np.zeros((500, 3)), ANGLE)
    assert not m.scan(np.full(500, 100), ANGLE, r, tilt_rad=math.radians(10)).drawn and not m.walls().any()
    assert m.scan(np.full(500, 200), ANGLE, r).drawn


def test_no_wheels_or_no_readings():
    m = M.Mapper()
    assert m.scan(np.full(500, 100), ANGLE, np.ones(500)) is None
    m.odometry(100, 0, 0, 0)
    assert not m.scan(np.full(500, 100), ANGLE, np.zeros(500)).drawn
    r = look(ROOM, np.zeros((500, 3)), ANGLE)
    assert m.scan(np.full(500, 200), ANGLE, r).drawn
    assert m.scan(np.full(500, 300), ANGLE, np.zeros(500)).state == "lost"


def test_fast_enough_for_ten_turns_a_second(once_round):
    m, log = copy.deepcopy(once_round)
    t, p, o, _ = log[-1]
    r = look(ROOM, np.repeat(p[None], 500, 0), ANGLE)
    took = []
    for k in range(1, 21):
        a = time.perf_counter()
        m.scan(np.full(500, t + 100 * k), ANGLE, r)
        took.append(time.perf_counter() - a)
    assert np.median(took) < 0.05                                # a turn takes 0.1 s


def test_it_needs_no_simulator():
    code = "import sys; sys.path.insert(0, 'sim'); import e6_map; print(sorted({'mujoco', 'scipy', 'e6_checks', 'sil'} & set(sys.modules)))"
    assert subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True).stdout.strip() == "[]"


# ------------------------------------------------------------ CP-L4: save, load, find its place
def shifted(lines, dx):
    return [(a + dx, b, c + dx, d) for a, b, c, d in lines]


# two rooms that look the same, each with a door to one hall; the hall has a cupboard at one end only
TWIN = [(-1.5, 0, 0.5, 0), (1.5, 0, 1.5, -3), (-1.5, -3, 1.5, -3), (-1.5, 0, -1.5, -3)] + box(-1.2, -2.8, -0.5, -2.0)
TWINS = TWIN + shifted(TWIN, 3.0) + [(4.5, 0, 6.0, 0), (6.0, 0, 6.0, 2), (6.0, 2, -1.5, 2), (-1.5, 2, -1.5, 0)] + box(5.0, 1.3, 6.0, 2.0)


@pytest.fixture(scope="module")
def saved(once_round, tmp_path_factory):
    p = tmp_path_factory.mktemp("maps") / "room.npz"
    once_round[0].save(p, start=np.array([1.0, 2.0, 3.0]))
    return p


@pytest.fixture(scope="module")
def saved_twins(tmp_path_factory):
    m, log = drive(TWINS, [(1.0, 1.0), (1.0, -1.2), (1.0, 1.0), (4.0, 1.0), (4.0, -1.2), (4.0, 0.9), (0, 1.0)], start=(0, 1.0, 0))
    assert log[-1][3].state == "ok"
    p = tmp_path_factory.mktemp("maps") / "twins.npz"
    m.save(p)
    return p


def test_a_saved_map_comes_back_the_same(once_round, saved):
    old, (m, more) = once_round[0], M.Mapper.load(saved)
    assert np.array_equal(m.hits, old.hits) and np.array_equal(m.free, old.free)
    assert np.allclose(m.dist, old.dist, atol=1e-6) and np.array_equal(more["start"], [1, 2, 3])
    assert m.finder is not None and not list(saved.parent.glob("*.new*"))


L_ROOM = [(-2, -1.5, 4, -1.5), (4, -1.5, 4, 1), (4, 1, 1, 1), (1, 1, 1, 3), (1, 3, -2, 3), (-2, 3, -2, -1.5)] + box(2.8, 0.4, 3.6, 1.0)


@pytest.fixture(scope="module")
def saved_l(tmp_path_factory):
    m, _ = drive(L_ROOM, [(2.5, -0.4), (-0.5, 0), (-0.6, 2.0), (-0.8, 0)])
    p = tmp_path_factory.mktemp("maps") / "l.npz"
    m.save(p)
    return p


@pytest.mark.parametrize("start", [(1.8, -0.6, 2.0), (-1.2, 2.2, -1.0), (3.2, -0.7, 0.4)])
def test_it_finds_its_place_from_anywhere(saved_l, start):
    m, _ = M.Mapper.load(saved_l)
    m, log = drive(L_ROOM, [(-0.4, 0.2), (0.6, -0.4)], m=m, start=start, wheels_from=(7, 7, 1))
    sure = [v for v in log if v[3].state != "search"]
    assert log[-1][3].state == "ok" and all(error(v)[0] < 0.05 and error(v)[1] < 1.5 for v in sure)


def test_a_room_almost_the_same_when_turned_round_stays_unsure(saved):
    """Known limit, on purpose: the wrong end of ROOM fits 85 to 92 %. Moved furniture can cost the right place as much."""
    m, _ = M.Mapper.load(saved)
    m, log = drive(ROOM, [(2.0, 0.6), (0.5, 0.2)], m=m, start=(1.5, 0.5, 2.0), wheels_from=(7, 7, 1))
    assert all(v[3].state == "search" or error(v)[0] < 0.05 for v in log)
    p = log[-1][1]
    assert any(math.hypot(q[0] - p[0], q[1] - p[1]) < 0.2 for q in m.finder.left())      # the right place is still among them


def test_one_table_moved_in_one_twin_room_does_not_fool_it(saved_twins):
    moved = TWINS[:4] + box(0.5, -2.8, 1.2, -2.0) + TWINS[8:]                             # in the left room only
    m, _ = M.Mapper.load(saved_twins)
    m, log = drive(moved, [(1.0, -1.4), (0.2, -1.2), (0.9, -0.9)], m=m, start=(0.2, -1.4, 0.0))
    assert all(error(v, start=(0, 1.0))[0] < 0.15 for v in log if v[3].state != "search")


@pytest.mark.parametrize("room", [0.0, 3.0])
def test_in_twin_rooms_it_is_not_sure_until_the_hall_tells(saved_twins, room):
    m, _ = M.Mapper.load(saved_twins)
    m, log = drive(TWINS, [(room + 1.0, -1.6), (room + 0.9, -1.0)], m=m, start=(room + 0.2, -1.6, 0.0))
    assert all(v[3].state == "search" for v in log) and len(m.finder.left()) >= 2
    t, p, o, _ = log[-1]
    m, log = drive(TWINS, [(room + 1.0, 1.0), (4.2, 1.0), (1.0, 1.0)], m=m, start=p, wheels_from=o, t0=t)
    sure = [v for v in log if v[3].state != "search"]
    assert sure and all(error(v, start=(0, 1.0))[0] < 0.05 for v in sure)


def test_in_another_building_it_is_never_sure(saved):
    m, _ = M.Mapper.load(saved)
    other = box(-3, -1, 1, 1) + box(-0.5, 0.4, 0.1, 1)
    m, log = drive(other, [(-1.6, -0.2)], m=m, start=(-1, 0, 2.6))
    assert all(v[3].state == "search" and not v[3].drawn for v in log)


def test_with_furniture_moved_it_is_right_or_not_sure(saved):
    moved = box(-2, -1.5, 4, 3) + box(1.6, 2.2, 2.4, 2.8) + [(1.0, -1.5, 1.0, -0.6)]
    m, _ = M.Mapper.load(saved)
    m, log = drive(moved, [(2.2, 0.2), (0, 0.8)], m=m, start=(0, 0, 0))
    assert all(error(v)[0] < 0.15 for v in log if v[3].state != "search")


def test_a_place_ruled_out_comes_back_when_it_fits_best():
    f = M.Finder(M.Mapper(half_m=2.0))
    f.places = [[np.zeros(3), False, 0.74], [np.ones(3), True, 0.90], [-np.ones(3), True, 0.60]]
    f._weigh()
    assert [q[1] for q in sorted(f.places, key=lambda q: -q[2])] == [False, False, True] and f._sure() is None


def test_files_that_are_no_map_are_refused(tmp_path, saved):
    bad = tmp_path / "bad.npz"
    bad.write_bytes(saved.read_bytes()[:200])
    with pytest.raises(Exception):
        M.Mapper.load(bad)
    np.savez(bad, version=2, cell_m=0.05)
    with pytest.raises(ValueError):
        M.Mapper.load(bad)
    with pytest.raises(ValueError):
        M.Mapper().save(tmp_path / "empty.npz")


def test_beyond_the_edge_of_the_map_it_is_not_sure_and_comes_back():
    """Found by the proof runs (CP-L5): driving off the map stopped the map program."""
    m, log = drive(box(-1, -1, 9, 1), [(6.0, 0.0), (0.0, 0.0)], m=M.Mapper(half_m=3.0))
    outside = [v for v in log if v[1][0] > 4.5]
    assert outside and all(v[3].state != "ok" for v in outside)      # only the two side walls are on the map there
    assert max(error(v)[0] for v in log) < 0.05 and log[-1][3].state == "ok"
