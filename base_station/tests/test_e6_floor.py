"""CP-N3 (D-048): the floor logic (rover_floor.h) on recorded MuJoCo drives (sim/e6_floor.py), Simulated only."""
import json
import re
import sys
from pathlib import Path

import pytest

pytest.importorskip("mujoco")
pytest.importorskip("ziglang")
if sys.platform != "win32":
    pytest.skip("the DLL is built for Windows", allow_module_level=True)

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim"))
import e6_floor as F  # noqa: E402
import e6_grid as E  # noqa: E402

R = json.loads(F.OUT.read_text(encoding="utf-8"))
HPP = (ROOT / "firmware/lib/rover_core/src/rover_floor.h").read_text(encoding="utf-8")
SEEDS = 10


@pytest.fixture(scope="module")
def drives():
    jobs = [("edge 1000", 1), ("block 50 y 225", 1), ("ramp 20", 1), ("ramp 20", -1), ("kerb 150", 1)]
    return {j: F.drive(*j) for j in jobs}


def judged(drives, *job):
    return F.judge((job, drives[job], SEEDS))[1]


def test_the_header_and_the_simulator_have_the_same_mountings():
    for name, p, sign in (("kFront", E.FRONT, 1), ("kRear", E.REAR, -1)):
        for side, s in (("Left", 1), ("Right", -1)):
            got = [float(x) for x in re.search(name + side + r" = \{([^}]*?)f, (?:true|false)\}", HPP)[1].split(",")]
            assert got == pytest.approx([abs(p["x"]) * 1000, sign * s * p["y"] * 1000, p["z"] * 1000, sign * s * p["yaw_out"], p["pitch"]])


def test_the_header_knows_how_the_body_sits_at_every_knee_height():
    rows = [[float(x.rstrip("f")) for x in g.split(", ")] for g in re.findall(r"\{(-?[\d.]+f, -?[\d.]+f, [\d.]+f, [\d.]+f)\}", HPP)]
    assert len(rows) == 3
    for knee, r in R["level"].items():
        k = int(knee) / 500
        i = min(int(k), 1)
        line = [a + (k - i) * (b - a) for a, b in zip(rows[i], rows[i + 1])]
        assert abs(line[0] - r["stance"][0]) < 0.3 and all(abs(a - b) < 3 for a, b in zip(line[1:], r["stance"][1:])), knee


def test_a_drop_is_unsure_first_and_sure_before_the_tyre_gets_there(drives):
    r = judged(drives, "edge 1000", 1)["dark"]
    assert r["unsure"]["gap_mm"]["worst"] >= 240 and r["edge"]["gap_mm"]["worst"] >= 90


def test_a_small_block_is_seen_in_a_room(drives):
    assert judged(drives, "block 50 y 225", 1)["dark"]["thing"]["gap_mm"]["worst"] >= 200


def test_ramps_are_never_an_edge(drives):
    for sign in (1, -1):
        for li in E.LIGHTS:
            assert judged(drives, "ramp 20", sign)[li]["edge"]["runs"] == 0


def test_the_kerb_climb_is_not_an_edge_but_its_far_edge_is(drives):
    r = judged(drives, "kerb 150", 1)["dark"]
    assert r["edge_while_climbing"] == 0 and r["far_edge_gap_mm"]["worst"] >= 90


def test_the_saved_results_hold():
    for name, r in R["scenes"].items():
        for li in E.LIGHTS:
            if name.startswith(("ramp", "level", "block", "wall", "stones")):
                assert r[li]["edge"]["runs"] == 0, (name, li)
            if name.startswith("edge"):
                assert r[li]["unsure"]["gap_mm"]["worst"] >= {"dark": 230, "sun": 90}[li], (name, li)
    for knee, r in R["level"].items():
        for case, n in r.items():                                 # both lights, brackets true and 2.5 deg off
            assert case == "stance" or not any(n.values()), (knee, case)
