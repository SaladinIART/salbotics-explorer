"""CP-H6 (D-038): the bench kit lists, draws and prices everything the stages use."""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RV = ROOT / "product" / "rover"
sys.path.insert(0, str(RV))
import bench_kit as K  # noqa: E402


def test_every_tool_a_step_names_is_bought_made_or_owned():
    have = {b[0] for b in K.BUY} | set(K.OWNED) | set(K.rigs())
    used = K.users()
    assert set(used) <= have, set(used) - have
    assert set(K.rigs()) <= set(used)                          # every rig is used by a step
    assert {"multimeter", "clamp meter", "IR thermometer", "luggage scale", "kitchen scale", "angle gauge"} <= set(used)


def test_files_are_current():
    assert (RV / "E6_BENCH_KIT.md").read_text(encoding="utf-8") == K.md()
    for n, r in K.rigs().items():
        f = RV / "bench_rigs" / K.RIG_NAMES[n]
        assert f.with_suffix(".dxf").read_text(encoding="utf-8") == K.dxf_text(r)
        assert f.with_suffix(".png").stat().st_size > 2000


def test_rigs_have_the_owners_sizes():
    r = K.rigs()
    walls = next(p for p in r["kerb block"]["panels"] if p[0] == "long side")
    assert max(y for _, y in walls[2]) + K.T == 150.0
    side = next(p for p in r["ramp"]["panels"] if p[0] == "side")[2]
    assert abs(math.degrees(math.atan2(side[2][1], side[1][0])) - 20.0) < 0.05
    assert abs(math.hypot(side[2][1], side[1][0]) - 1200.0) < 0.2
    assert r["torque arm"]["panels"][0][3][0][0] - 20.0 == K.ARM == 200.0


def test_prices_are_labelled_and_in_the_order():
    order = (RV / "ORDER2.md").read_text(encoding="utf-8")
    assert "## Bench kit (one for both robots)" in order and f"RM {K.total():,.2f}" in order
    for _, item, q, rm, ev, note in K.BUY:
        assert item in order and rm > 0 and q > 0 and ev in ("Assumption", "Supplier-published") and note
