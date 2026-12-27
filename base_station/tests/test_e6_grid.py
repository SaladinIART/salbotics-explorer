"""CP-N2 (D-048): the VL53L5CX grid sensor model of sim/e6_grid.py against hand sums and the datasheet, the robot's own
parts in its view, and the saved mounting sweep. Needs mujoco."""
import json
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
pytest.importorskip("mujoco")
sys.path.insert(0, str(ROOT / "sim"))
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import e6_checks as C  # noqa: E402
import e6_grid as E  # noqa: E402

R = json.loads(E.OUT.read_text(encoding="utf-8"))
DOC = (ROOT / "product" / "rover" / "E6_GRID_SENSOR.md").read_text(encoding="utf-8")


def test_distances_match_the_hand_sums():
    h = E.hand_sums()
    assert h["ok"], h
    for what in ("floor", "wall 0.30 m", "150 mm lower floor"):
        assert sum(k.startswith(what) for k in h["rows"]) >= 4, what


@pytest.mark.parametrize("light", E.LIGHTS)
@pytest.mark.parametrize("n", (8, 4))
def test_a_grey_card_is_lost_at_the_datasheet_range(n, light):
    inner, corner = E.A["range_m"][0][n][light]
    assert E.range_card(n, light, n * n // 2 + n // 2) == pytest.approx(inner, rel=0.03)
    assert E.range_card(n, light, 0) == pytest.approx(corner, rel=0.03)


def test_a_wheel_and_an_arm_in_the_view_are_seen():
    m, d = E.flat_world()
    b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "body")
    for name in ("wheel_FL", "head_F_L"):
        g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, name)
        to = d.geom_xpos[g] - (d.xpos[b] + np.array([0.197, 0.08, 0.215]))
        yaw, pitch = math.degrees(math.atan2(to[1], to[0])), math.degrees(math.atan2(-to[2], math.hypot(*to[:2])))
        q, _, own = E.Grid(m, (0.197, 0.08, 0.215), yaw, pitch, light="dark").look(d)
        assert own.reshape(8, 8)[3:5, 3:5].all(), name
        assert q.reshape(8, 8)[3, 3] < np.linalg.norm(to), name


def test_noise_repeats_with_its_seed_and_has_the_datasheet_size():
    m, d = E.flat_world()
    mk = lambda s: E.mount(m, E.FRONT, 1, 2, light="dark")[0].with_noise(np.random.default_rng(s))
    assert (mk(3).frame(d)[0] == mk(3).frame(d)[0]).all()
    q, _, _ = mk(3).look(d)
    ok = np.isfinite(q)
    e = np.array([(g.frame(d)[0] / 1000 - np.where(ok, q, 0))[ok] / q[ok] for g in map(mk, range(150))])
    assert 2.7 * e.std() == pytest.approx(0.05, rel=0.12)          # +/-5 % at 2.7 sigma in the dark


def test_saved_sweep_belongs_to_the_mounts_in_the_code():
    for end, p in (("front", E.FRONT), ("rear", E.REAR)):
        x = R["fitted"][end]                                      # wider sideways than the sweep's choice since CP-N5
        assert x["mount"] == p, end
        was = R["ends"][end]["chosen"]                            # 3 to 4 mm further out since CP-N6 (the brackets)
        assert was["n"] == p["n"] and was["z"] == p["z"] and abs(was["x"] - p["x"]) < 0.005, end
        assert f"| {p['y'] * 1000:.0f} mm |" in DOC and f"{p['yaw_out']} deg" in DOC and f"{p['pitch']:.0f} deg" in DOC
        for pose, q in x["poses"].items():      # of 128: three corner zones a rear sensor (masked) and a tyre steered to 60 deg
            assert q["own_zones"] <= (6 if end == "rear" else 0) + (3 if pose.startswith("steer") else 0), (end, pose)
        assert all(f["frames_with_a_false_reading"] == 0 for f in x["false_alarms"].values())


def test_one_case_of_the_sweep_run_again():
    r = E.judge(E.FRONT, 1, 2)
    for li in E.LIGHTS:                                           # one 20 mm step: another computer may round differently
        for k, v in R["fitted"]["front"]["poses"]["drive"][li]["cases"].items():
            assert abs(r[li]["cases"][k] - v) <= 20, (li, k)


def test_one_sensor_misses_a_foot_in_front_of_a_tyre():
    for end in ("front", "rear"):
        c = R["ends"][end]["best_of"]["8 x 8, one sensor"]["cases"]
        assert c["dark"]["block 50 mm, y 225"] == c["sun"]["block 50 mm, y 225"] == 0


def test_simulated_robot_gets_the_frames_one_frame_and_the_bus_time_late():
    pytest.importorskip("ziglang")
    sys.path.insert(0, str(ROOT / "sim" / "sil"))
    import sil as S
    r = S.SilRobot(grids="dark", settle_s=0.3)
    assert set(r.grid) == {"front_L", "front_R", "rear_1", "rear_2"}
    mm, ok = r.grid["front_L"]
    assert mm.shape == (64,) and ok.reshape(8, 8)[7].all() and 200 < mm.reshape(8, 8)[7, 4] < 400
    (due, frames), = r._grid_due                                      # taken, but still on the bus (CP-N7)
    nxt = frames["front_L"][0]
    assert due % r.grid_every_ms == S.GRID_LATE_MS % r.grid_every_ms and not (r.grid["front_L"][0] == nxt).all()
    r.run(r.grid_every_ms / 1000)
    assert (r.grid["front_L"][0] == nxt).all()
    assert S.SilRobot(settle_s=0.05).grid == {}                     # off unless asked for: the older runs stay as they were


def test_page_carries_the_saved_numbers():
    for end in ("front", "rear"):
        x = R["ends"][end]
        s = x["with_mount_error"]
        row = f"| {s['dark']['edge_mm']} | {s['dark']['low_mm']} | {s['sun']['edge_mm']} | {s['sun']['low_mm']} |"
        assert row in DOC, (end, row)
        assert f"{x['top_speed_mps']['dark']:.2f} m/s" in DOC and f"{x['top_speed_mps']['sun']:.2f} m/s" in DOC
    for v in R["need_mm"].values():
        assert f"{v} mm" in DOC


def test_the_floor_is_seen_the_same_far_from_the_worlds_centre():
    """MuJoCo's ray cut-off also dropped the endless floor once the robot was more than the cut-off from the centre (found in CP-N5)."""
    m, d = E.flat_world()
    s = E.mount(m, E.FRONT, 1, 2, light="dark")[0]
    near = s.look(d)[0]
    d.qpos[0] += 11.0                                             # the test floor itself ends at 20 m
    mujoco.mj_kinematics(m, d)
    assert np.allclose(np.nan_to_num(s.look(d)[0], posinf=0), np.nan_to_num(near, posinf=0), atol=1e-6)


def test_the_rears_own_frame_is_only_in_the_masked_corner():
    m, d = E.flat_world()
    for k, s in enumerate(E.mount(m, E.REAR, -1, 2, light="dark")):
        for z in np.where(s.cast(d)[2].any(1))[0]:
            r, c = divmod(int(z), 8)
            assert r + (7 - c if k == 0 else c) <= 2, (k, z)   # kRearMask in rover_floor.h
