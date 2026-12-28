"""CP-L5 (D-049): the saved proof runs of the map pack against the pass limits of PLAN.md. Simulated.

The runs take about 10 minutes of computing (`sim/sil/e6_map_proof.py`), so only their results are judged here."""
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim" / "sil"))
pytest.importorskip("mujoco")

import e6_map_proof as P  # noqa: E402


@pytest.fixture(scope="module")
def tries():
    return json.loads(P.RESULT.read_text(encoding="utf-8"))["tries"]


def test_every_case_holds_its_limit(tries):
    rows = P.judge(tries)
    assert set(rows) == {"drive", "anywhere", "twin", "corridor", "moved", "ramp"}
    assert all(ok for ok, _ in rows.values()), rows


def test_the_limits_are_those_of_the_plan():
    assert (P.END_M, P.END_DEG, P.WAY_M, P.PLACE_M, P.PLACE_DEG) == (0.05, 3.0, 0.15, 0.15, 5.0)


def test_one_wrong_place_or_one_crash_fails_the_case(tries):
    bad = json.loads(json.dumps(tries))
    bad["anywhere"][7]["result"] = "WRONG"
    bad["corridor"][0] = {"try": 0, "result": "CRASH", "error": "as in the first round"}
    rows = P.judge(bad)
    assert not rows["anywhere"][0] and not rows["corridor"][0] and rows["drive"][0]
