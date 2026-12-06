"""CP-V9 (D-040): the MuJoCo and URDF models of Explorer 6 agree with each other and with the CAD."""
import importlib.util
import json
import math
import tempfile
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("e6_model", ROOT / "sim" / "e6_model.py")
E6 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(E6)
mujoco = pytest.importorskip("mujoco")
import numpy as np  # noqa: E402

D = E6.load()
CHK = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
WHEELS = [f"wheel_{c}{s}" for s in "LR" for c in "RMF"]


def _mj():
    return mujoco.MjModel.from_xml_path(str(E6.OUT / "explorer6.xml"))


def _urdf():
    """The URDF as MuJoCo reads it. Its root link is fixed to the world there, so a copy keeps it a body of its own
    (MuJoCo's own tag, test only: the shipped URDF stays plain for Gazebo)."""
    text = (E6.OUT / "explorer6.urdf").read_text(encoding="utf-8")
    text = text.replace('<robot name="explorer6">',
                        '<robot name="explorer6"><mujoco><compiler fusestatic="false"/></mujoco>', 1)
    with tempfile.TemporaryDirectory() as t:
        p = Path(t) / "explorer6.urdf"
        p.write_text(text, encoding="utf-8")
        return mujoco.MjModel.from_xml_path(str(p))


def _body_pos(m, name):
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)].copy()


def test_files_are_current():
    for n, text in E6.generate().items():
        assert (E6.OUT / n).read_text(encoding="utf-8") == text, f"{n}: run python sim/e6_model.py"


def test_links_carry_every_gram_of_the_cad():
    """The links' masses add to the CAD total (drawn parts + wiring + fasteners), read from the CAD, not typed in."""
    links_g = sum(v["mass_g"] for v in D["links"].values())
    assert links_g == pytest.approx(CHK["mass"]["total_g"], abs=1.0)
    assert D["totals"]["drawn_g"] == pytest.approx(CHK["mass"]["cad_g"], abs=1.0)


@pytest.mark.parametrize("load", [_mj, _urdf])
def test_both_models_weigh_what_the_cad_weighs(load):
    m = load()
    assert sum(m.body_mass) == pytest.approx(CHK["mass"]["total_g"] / 1000.0, abs=0.001)


def test_the_two_models_agree_body_by_body():
    a, b = _mj(), _urdf()
    for name in D["links"]:
        ia = mujoco.mj_name2id(a, mujoco.mjtObj.mjOBJ_BODY, name)
        ib = mujoco.mj_name2id(b, mujoco.mjtObj.mjOBJ_BODY, name)
        assert a.body_mass[ia] == pytest.approx(b.body_mass[ib], abs=1e-6), name
        assert np.allclose(a.body_inertia[ia], b.body_inertia[ib], rtol=1e-4, atol=1e-9), name
        pa, pb = _body_pos(a, name), _body_pos(b, name)
        assert np.allclose(pa - _body_pos(a, "body"), pb - _body_pos(b, "body"), atol=1e-6), name


def test_wheels_sit_where_the_cad_puts_them():
    a = _mj()
    base = _body_pos(a, "body")
    lay = CHK["layout_mm"]
    for w in WHEELS:
        c, s = w[6], w[7]
        x, y, z = (_body_pos(a, w) - base) * 1000.0
        assert x == pytest.approx(lay["axles_x"][c], abs=0.01)
        assert y == pytest.approx(lay["wheel_y"] * (1 if s == "L" else -1), abs=0.01)
        assert z == pytest.approx(lay["axle_z"], abs=0.01)
    assert D["wheel"]["d_mm"] / 2 == pytest.approx(lay["axle_z"])   # z = 0 is the floor under the wheels


def test_joint_limits_agree_with_the_cad_and_each_other():
    a, b = _mj(), _urdf()
    inp = CHK["inputs"]
    want = {"rocker_L": (-inp["diff_stop_deg"]["value"], inp["diff_stop_deg"]["value"]),
            "front_L": tuple(CHK["knee_lift"]["actuator"]["knee_range_deg"]),
            "bogie_L": (-inp["bogie_stop_deg"]["value"], inp["bogie_stop_down_deg"]["value"]),
            "corner_FL": (-inp["steer_lock_deg"]["value"], inp["steer_lock_deg"]["value"])}
    for j, (lo, hi) in want.items():
        for m in (a, b):
            r = m.jnt_range[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)]
            assert math.degrees(r[0]) == pytest.approx(lo, abs=0.01) and math.degrees(r[1]) == pytest.approx(hi, abs=0.01)


def test_rockers_are_coupled_in_both():
    a = _mj()
    assert a.neq == 1 and a.eq_data[0][1] == -1.0               # right rocker = - left rocker
    text = (E6.OUT / "explorer6.urdf").read_text(encoding="utf-8")
    assert '<mimic joint="rocker_L" multiplier="-1"' in text


def test_settled_on_the_floor_only_the_wheels_carry_the_weight():
    m, d, loads = E6.settle(2.0)
    weight = CHK["mass"]["total_g"] / 1000.0 * 9.81
    assert set(loads) == set(WHEELS)                            # nothing but the six tyres touches
    assert sum(loads.values()) == pytest.approx(weight, rel=0.01)
    flat = json.loads((ROOT / "sim" / "out" / "rover2_contact.json").read_text(encoding="utf-8"))["cases"]["flat"]
    for v in loads.values():                                    # the paper sum: 19.5 N each on the flat (CP-R2)
        assert v == pytest.approx(flat["loads_n"][0], rel=0.05)
    q = {n: math.degrees(d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]])
         for n in ("rocker_L", "rocker_R", "bogie_L", "bogie_R")}
    assert abs(q["rocker_L"] + q["rocker_R"]) < 0.05           # the differential holds them opposite
    assert all(abs(v) < 2.0 for v in q.values())                # and level on the flat
