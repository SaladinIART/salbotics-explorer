"""CP-M3: Explorer 6 FEA harness (cad/rover/fea.py): the pure helpers (load spreading, von Mises, CalculiX node
order, result reading), the hand-sum plate within 15 %, the mesh-convergence check, and a baseline result for every
structural part under every CP-M1 case."""
import json
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "cad" / "rover"))
import fea  # noqa: E402

R = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_fea.json").read_text(encoding="utf-8"))
L = json.loads((ROOT / "sim" / "out" / "rover2_loads.json").read_text(encoding="utf-8"))


def test_distribute_keeps_force_and_moment():
    rng = np.random.default_rng(1)
    X = rng.normal(size=(40, 3)) * 5 + [100, 20, 30]
    F = np.array([3.0, -7.0, 11.0])
    M = np.array([0.4, -0.2, 0.9])  # N.m
    P = np.array([90.0, 25.0, 50.0])
    f = fea.distribute(X, F, M, P)
    assert np.allclose(f.sum(axis=0), F)
    m = np.cross(X - P, f).sum(axis=0)
    assert np.allclose(m, M * 1000.0)


def test_von_mises():
    assert np.isclose(fea.von_mises([[100, 0, 0, 0, 0, 0]])[0], 100)
    assert np.isclose(fea.von_mises([[0, 0, 0, 50, 0, 0]])[0], 50 * np.sqrt(3))
    assert np.isclose(fea.von_mises([[80, 80, 80, 0, 0, 0]])[0], 0)


def test_tet10_order_finds_the_edges():
    C = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], float)
    edges = [(0, 1), (1, 2), (2, 0), (0, 3), (2, 3), (1, 3)]  # gmsh order
    mids = np.array([(C[a] + C[b]) / 2 for a, b in edges])
    assert fea.tet10_order(C, mids) == [0, 1, 2, 3, 5, 4]


def test_read_frd(tmp_path):
    def row(n, vals):
        return " -1" + f"{n:10d}" + "".join(f"{v:12.5E}" for v in vals) + "\n"
    txt = (" -4  DISP        4    1\n" + row(1, [0.1, 0.2, 0.3]) + " -3\n"
           " -4  STRESS      6    1\n" + row(1, [1, 2, 3, 4, 5, 6]) + " -3\n"
           " -4  DISP        4    1\n" + row(1, [1.0, 0, 0]) + " -3\n"
           " -4  STRESS      6    1\n" + row(1, [7, 0, 0, 0, 0, 0]) + " -3\n")
    p = tmp_path / "x.frd"
    p.write_text(txt)
    s = fea.read_frd(p)
    assert len(s) == 2 and np.allclose(s[0]["U"][1], [0.1, 0.2, 0.3]) and s[1]["S"][1][0] == 7


def test_hand_check_plate_within_15_percent():
    h = R["hand_check"]
    assert h["ok"] and abs(h["stress_error"]) <= 0.15 and abs(h["deflection_error"]) <= 0.15


def test_mesh_convergence():
    c = R["convergence"]
    assert len(c["rows"]) == 3 and c["rows"][-1]["nodes"] > c["rows"][0]["nodes"]
    assert c["ok"] and c["change_last_step_stress"] <= 0.10 and c["change_last_step_deflection"] <= 0.05


def test_every_structural_part_has_a_baseline():
    assert set(R["parts"]) == set(fea.PARTS)
    for name, p in R["parts"].items():
        n = len(fea.cases_for(name, L))
        assert p["n_cases"] == n > 0, name
        assert p["vm_away_max_mpa"] > 0 and p["u_max_mm"] >= 0, name  # the servo plate moves under 1 micron
        assert p["allowable_mpa"] == L["materials"][p["material"]]["allowable_mpa"]
        stress_ok = p["vm_away_max_mpa"] <= p["allowable_mpa"]
        if p["deflection_rule"].startswith("clearance"):          # D-036: arms judged on their running gaps
            assert p["ok"] == (stress_ok and R["arm_clearance"]["arms"][name]["ok"]), name
        else:
            assert p["ok"] == (stress_ok and p["u_max_mm"] <= 1.0), name
        assert 0 <= p["low_stress_volume_share"] <= 1
        assert (ROOT / "cad" / "rover" / p["picture"]).exists(), name


def test_fe_mass_matches_the_cad():
    base = L["mass_baseline"]["in_scope"]
    one = {"knuckle": ("knuckle", 6), "servo_plate": ("servo_plate", 4), "rocker_block": ("rocker_block", 2),
           "diff_bar": ("diff_bar", 1)}
    for name, (key, count) in one.items():
        fe = R["parts"][name]["fe_mass_g"]
        cad = base[key]["mass_g"] / count
        assert abs(fe / cad - 1) < 0.03, (name, fe, cad)


def test_knuckle_is_judged_at_its_cad_thickness():
    # CP-N1 (D-048): the plate thickness sets how far from the loads stress is read; it stayed at 6 mm after D-043
    kt = float(re.search(r"^KT = ([\d.]+)", (ROOT / "cad" / "rover" / "build_rover2.py").read_text(encoding="utf-8"), re.M)[1])
    assert fea.PARTS["knuckle"]["t"] == kt == R["parts"]["knuckle"]["plate_t_mm"]
