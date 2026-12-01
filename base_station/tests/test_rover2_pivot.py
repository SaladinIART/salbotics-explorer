"""CP-P2: Explorer 6 arm pivot sums (sim/rover2_pivot.py): the couple on a bearing pair, the closing load of the free body
in the FEA, and that the saved results are current and say plainly which checks fail."""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim"))
sys.path.insert(0, str(ROOT / "cad" / "rover"))
import fea  # noqa: E402
import rover2_pivot as V  # noqa: E402

SAVED = json.loads((ROOT / "sim" / "out" / "rover2_pivot.json").read_text(encoding="utf-8"))
L = json.loads((ROOT / "sim" / "out" / "rover2_loads.json").read_text(encoding="utf-8"))


def test_couple_by_hand():
    # 7 N.m about x on centres 7 mm apart: 1000 N each way; a force through the middle splits in half
    h = V.hub_couple([0.0, 5.0, 0.0], [7.0, 0.0, 0.0], 100.0, 100.0, 7.0)
    assert np.isclose(h["fr_n"], 1000.0) and h["fa_n"] == 5.0
    h = V.hub_couple([0.0, 0.0, 80.0], [0.0, 0.0, 0.0], 100.0, 100.0, 7.0)
    assert np.isclose(h["fr_n"], 40.0)
    # 70 N up, 10 mm outboard of the hub's middle: 0.7 N.m, 100 N each way, plus its 35 N half
    h = V.hub_couple([0.0, 0.0, 70.0], [0.0, 0.0, 0.0], 110.0, 100.0, 7.0)
    assert np.isclose(h["fr_n"], 135.0)


def test_couple_keeps_force_and_moment():
    # two bearings at +/- s/2 with the forces hub_couple uses must give back the force and the moment
    f, m, s = [30.0, 0.0, -50.0], [4.0, 0.0, -3.0], 7.0
    k = {sg: np.array([f[0] / 2 - sg * m[2] / (s / 1000), 0.0, f[2] / 2 + sg * m[0] / (s / 1000)]) for sg in (1, -1)}
    tot = sum(np.cross([0.0, sg * s / 2000, 0.0], k[sg]) for sg in (1, -1))
    assert np.allclose(sum(k.values()), f) and np.allclose(tot, m)
    assert np.isclose(V.hub_couple(f, m, 0.0, 0.0, s)["fr_n"], max(np.linalg.norm(v) for v in k.values()))


def test_unpushed_rows_are_the_listed_loads():
    rows = [r for r in V.all_cases() if r["push"] == "as listed"]
    for key, model in (("arm_cases", "masses where they are"), ("arm_cases_lumped", "masses at the body")):
        for r in rows:
            if r["model"] == model:
                assert r["fb"]["body_in"] == L[key][r["case"]]["sides"][r["side"]]["body_in"], r["case"]
    assert len(rows) == 2 * (len(L["arm_cases"]) + len(L["arm_cases_lumped"]))


def test_closing_load_closes():
    name = next(iter(fea.cases_for("body_arms", L)))[0]
    loads = dict(fea.cases_for("body_arms", L))[name]
    _, f, m = fea.balanced(loads, (0.0, 0.0, 167.0))
    assert np.allclose(f, 0, atol=1e-6) and np.allclose(m, 0, atol=1e-6)


def test_saved_results_are_current():
    now = json.loads(json.dumps(V.run(write=False)))
    assert now == SAVED


def test_results_say_what_passes_and_fails():
    rule = SAVED["rules"]["bearing_margin_min"]["value"]
    for hub, gs in SAVED["bearings"].items():
        for g, w in gs.items():
            assert w["ok"] == (w["margin"] >= rule) or abs(w["margin"] - rule) < 0.01, (hub, g)
    for g, w in SAVED["tube_and_clamp"].items():
        assert w["tube_ok"] and w["screw_ok"], g              # the tube and the four screws hold in every case
    assert all("source" in v for v in SAVED["rules"].values())


def test_post_clamps_the_tube_and_pins_hold():
    # CP-P1d: the rocking margin the owner set (1) in every group, under the full rule
    for g, w in SAVED["tube_and_clamp"].items():
        assert w["clamp_ok"] and w["rocking_margin"] >= 1.0, g
    assert len(SAVED["pins"]) == 9 and all(p["ok"] for p in SAVED["pins"].values())


def test_kingpins_and_every_bearing_hold():
    # CP-P1f: two 608 ten apart; now every bearing of the full rule holds 1.5, and the kingpin's nut keeps its seat shut
    kp = SAVED["bearings"]["kingpin"]["corner cases"]
    assert kp["ok"] and kp["pin"]["shoulder_ok"] and kp["pin"]["lift_off_ok"]
    assert all(w["ok"] for gs in SAVED["bearings"].values() for w in gs.values())


def test_bogie_bolt_and_bearings_hold():
    # CP-P1e: every group of the full rule, the bolt's steps, its flange and the lift-off
    assert all(w["ok"] for w in SAVED["bearings"]["bogie"].values())
    assert len(SAVED["bogie_bolt"]) == 6 and all(v["ok"] for v in SAVED["bogie_bolt"].values())
    assert SAVED["bogie_bolt"]["flange face"]["margin"] >= 1.0


def test_post_screws_hold_the_moment():
    # the group's y forces must give back the moments and the push
    sc = V.post_screws(37.0, 0.0, 0.0)
    pts = np.array(V.POST["wall_pts"] + V.POST["floor_pts"] + V.POST["lip_pts"], float)
    a = np.c_[np.ones(len(pts)), pts]
    f = a @ np.linalg.solve(a.T @ a, [0.0, 0.0, -37000.0])
    assert np.isclose(-(f @ pts[:, 1]), 37000.0) and np.isclose(f.sum(), 0) and np.isclose(f @ pts[:, 0], 0)
    assert np.isclose(max(sc.values()), abs(f).max())


def test_body_and_post_hold_the_side_pushes_and_gaps_hold_the_play():
    # CP-P2 run 3 (D-039 full rule): FEA with one wheel or all three of a side pushed sideways
    fea_out = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_fea.json").read_text(encoding="utf-8"))
    for n in ("body_arms", "rocker_block"):
        sp = fea_out["parts"][n]["side_push"]
        assert sp["in_rule"] and sp["stress_ok"] and sp["u_max_mm"] <= 1.0 and sp["n_cases"] == 416, n
    assert all(a["ok_with_play"] for a in fea_out["arm_clearance"]["arms"].values())
