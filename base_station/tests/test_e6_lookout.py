"""Explorer 6 v1.1 (CP-N4, CP-N5, D-048): the real firmware acts on the four floor sensors, in MuJoCo.

The full proof is sim/sil/e6_lookout_checks.py (about 4 minutes); its saved results are read here, and a few drives are run again.
"""
import importlib.util
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
pytest.importorskip("mujoco")
if importlib.util.find_spec("ziglang") is None:
    pytest.skip("ziglang not installed (pip install ziglang)", allow_module_level=True)
sys.path[:0] = [str(ROOT / "sim" / "sil"), str(ROOT / "sim")]
import e6_lookout_checks as L  # noqa: E402
from sil import SilRobot  # noqa: E402

R = json.loads((ROOT / "sim" / "out" / "e6_lookout_checks.json").read_text(encoding="utf-8"))


def test_every_pass_limit_of_d048_holds_in_the_saved_proof():
    cases = L.cases()
    assert set(R) == set(cases)
    for name, (runs, ok) in cases.items():
        r = R[name]
        assert r["runs"] == len(runs) == len(r["all"]), name
        assert r["passed"] == sum(bool(ok(x)) for x in r["all"]), name       # judged again with today's limits
        if name[0].isdigit():
            assert r["passed"] == r["runs"], name


def test_the_level_floor_runs_really_drove_ten_minutes():
    r = R["4 level floor, 10 minutes: no false stop"]["all"]
    assert sum(x["secs"] for x in r) >= 600 and all(x["way_m"] > 8 for x in r)
    assert sum(x["turned_deg"] > 300 for x in r) >= 8


@pytest.mark.parametrize("case", [
    dict(what="block", sign=1, setup="flat", v=0.5, y=0.0),
    dict(what="block", sign=1, setup="flat", v=0.5, y=-0.28),
    dict(what="block", sign=-1, setup="flat", v=0.25, y=0.28),
    dict(what="edge", sign=1, setup="rough", v=0.35, drop=0.15),
    dict(what="edge", sign=-1, setup="slope", v=0.25)], ids=lambda c: f"{c['what']} {c['setup']} {c['sign']}")
def test_it_stops_with_50_mm_left(case):
    r = L.run(case)
    assert r["min_gap_mm"] >= 50 and r["stops"] and not r["fell"], r


def test_a_dead_sensor_stops_it_and_then_it_may_only_crawl():
    r = L.run(dict(what="none", sign=1, setup="flat", v=0.5, fault={"front_L": "silent"}, fault_at=2.0, secs=7.0))
    assert r["stop_s"] <= 0.5 and 0.10 < r["end_v"] <= 0.155, r


def test_outside_flat_a_low_block_only_warns():
    r = L.run(dict(what="block", sign=1, setup="rough", v=0.25, h=0.1, y=0.0, secs=8.0))
    assert not r["stops"] and r["warned"] >= 1, r


def test_only_straight_back_is_allowed_at_an_edge():
    g, z, x0, _ = L.world("edge", 1)
    r = SilRobot(g, grids="dark", start_z=z, start_x=x0)
    r.console("reset", 0.3)
    r.run(1.5)
    r.log = ""
    for _ in range(60):
        r.console("vel 0.3 0", 0.1)
    assert "STOP: " in r.log
    r.console("reset", 0.3)
    x = r.pos()[0]
    for _ in range(10):
        r.console("vel 0.3 0", 0.1)
    assert r.pos()[0] < x + 0.01
    for _ in range(20):
        r.console("vel -0.2 0", 0.1)
    assert r.pos()[0] < x - 0.15


def test_a_v1_0_robot_without_the_sensors_drives_as_before():
    r = SilRobot()
    assert "not fitted" in r.console("grid", 0.3)
    r.console("reset", 0.3)
    for _ in range(20):
        r.console("vel 0.3 0", 0.1)
    assert r.speed() == pytest.approx(0.3, abs=0.05)
    assert "fitted, saved" in r.console("grid on", 0.3)
