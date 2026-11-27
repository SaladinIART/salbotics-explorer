"""CP-M4: the 2D topology study (cad/rover/topo2d.py): the flat shell element against beam and plate sums, the
optimality-criteria step, and the study's results (every part, its kept share from its CP-M3 margin, pictures)."""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "cad" / "rover"))
import topo2d as T  # noqa: E402

OUT = ROOT / "cad" / "rover" / "out"
R = json.loads((OUT / "rover2_topo.json").read_text(encoding="utf-8"))
E, NU, TH = 70300.0, 0.33, 4.0


def grid(L, W, nx, ny):
    xs, ys = np.linspace(0, L, nx + 1), np.linspace(0, W, ny + 1)
    P = np.array([[x, y, 0.0] for y in ys for x in xs])
    tri = []
    for j in range(ny):
        for i in range(nx):
            a = j * (nx + 1) + i
            b, c, d = a + 1, a + nx + 1, a + nx + 2
            tri += [[a, b, d], [a, d, c]] if (i + j) % 2 else [[a, b, c], [b, d, c]]
    return P, np.array(tri)


def solve(P, tri, fix, F):
    n = len(P)
    K = np.zeros((6 * n, 6 * n))
    for e in tri:
        ke, _ = T.shell_k(P[e], E, NU, TH)
        idx = np.concatenate([np.arange(6 * v, 6 * v + 6) for v in e])
        K[np.ix_(idx, idx)] += ke
    free = np.setdiff1d(np.arange(6 * n), fix)
    U = np.zeros(6 * n)
    U[free] = np.linalg.solve(K[np.ix_(free, free)], F[free])
    return U


def cantilever(load_dof, rot=None):
    L, W = 100.0, 20.0
    P, tri = grid(L, W, 40, 8)
    Rm = np.eye(3) if rot is None else rot
    P = P @ Rm.T                                                   # each point p -> Rm p
    x = P @ Rm[:, 0]
    fix = np.concatenate([np.arange(6 * i, 6 * i + 6) for i in np.nonzero(x < 1e-9)[0]])
    tip = np.nonzero(np.abs(x - L) < 1e-9)[0]
    F = np.zeros(6 * len(P))
    d = Rm @ np.eye(3)[load_dof]
    for i in tip:
        F[6 * i:6 * i + 3] = 10.0 * d / len(tip)
    U = solve(P, tri, fix, F)
    return np.mean([U[6 * i:6 * i + 3] @ d for i in tip])


def test_element_has_six_rigid_modes_and_is_symmetric():
    """Without the drilling spring: 6 rigid modes and the 3 free drilling rotations have no stiffness."""
    K, _a = T.shell_k(np.array([[0, 0, 0], [10, 1, 0.5], [3, 8, -1.0]]), E, NU, TH, drill=0.0)
    assert np.allclose(K, K.T, atol=1e-6 * np.abs(K).max())
    ev = np.sort(np.abs(np.linalg.eigvalsh(K)))
    assert (ev[:9] < 1e-9 * ev[-1]).all() and ev[9] > 1e-6 * ev[-1]


def test_cantilever_strip_bends_as_a_beam():
    w = cantilever(2)
    wb = 10.0 * 100.0 ** 3 / (3 * E * 20.0 * TH ** 3 / 12)
    assert (1 - NU ** 2) - 0.01 < w / wb < 1.0                     # between plate (D) and beam (EI) stiffness
    v = cantilever(1)
    vb = 10.0 * 100.0 ** 3 / (3 * E * TH * 20.0 ** 3 / 12) + 10.0 * 100.0 / (5 / 6 * E / 2.66 * 20.0 * TH)
    assert 0.94 < v / vb < 1.0                                     # in plane: the membrane triangle ~4 % stiff


def test_answer_does_not_depend_on_the_frame():
    a, b = 0.7, 0.4
    Rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    Rz = np.array([[np.cos(b), -np.sin(b), 0], [np.sin(b), np.cos(b), 0], [0, 0, 1]])
    R = Rx @ Rz
    assert abs(cantilever(2, R) / cantilever(2) - 1) < 1e-6


def test_simply_supported_plate_matches_timoshenko():
    a, n = 100.0, 16
    P, tri = grid(a, a, n, n)
    fix = []
    for i, p in enumerate(P):
        if min(p[0], p[1], a - p[0], a - p[1]) < 1e-9:
            fix.append(6 * i + 2)
        fix += [6 * i, 6 * i + 1, 6 * i + 5]
    c = int(np.argmin(np.linalg.norm(P - [a / 2, a / 2, 0], axis=1)))
    F = np.zeros(6 * len(P))
    F[6 * c + 2] = 100.0
    U = solve(P, tri, np.array(fix), F)
    D = E * TH ** 3 / (12 * (1 - NU ** 2))
    assert abs(U[6 * c + 2] / (0.01160 * 100.0 * a ** 2 / D) - 1) < 0.02


def test_tie_rows_follow_a_rigid_motion():
    rng = np.random.default_rng(3)
    r, um, th = rng.normal(size=3), rng.normal(size=3), rng.normal(size=3)
    ui = um + np.cross(th, r)
    assert np.allclose(T.tie_rows(r) @ np.r_[ui, um, th], 0.0)


def test_oc_step_meets_the_volume():
    rng = np.random.default_rng(2)
    x = np.full(200, 0.5)
    dc = -rng.random(200)
    dv = np.ones(200)
    xn = T.oc_update(x, dc, dv, 80.0, lambda z: float(z.sum()), 0.2)
    assert abs(xn.sum() - 80.0) < 0.5 and xn.min() >= 0.3 - 1e-9 and xn.max() <= 0.7 + 1e-9


def test_every_part_studied_with_its_margin():
    assert set(R["parts"]) == set(T.DESIGN)
    for n, p in R["parts"].items():
        share = p["worst_share_cp_m3"]                            # the study's own input (the FEA moves on with the
        assert 0.0 < share and p["vf"] == round(min(0.95, max(0.40, 1.15 * share)), 3), n   # pockets, CP-M5)
        assert p["vf_used"] >= p["vf"] - 1e-9, n
        assert 0.0 <= p["cut_g"] <= p["design_mass_g"] * (1 - p["vf"]) + 1.0, n
        assert (OUT / "topo" / f"{n}.png").exists() and (OUT / "topo" / f"{n}_density.npz").exists(), n
        assert p["cases"] > 0 and p["joints"], n
        for o in p["objects"]:
            assert abs(o["mid_surface_mass_g"] / o["mass_g"] - 1) < 0.05, (n, o["name"])   # mesh = the CAD part


def test_inputs_labelled():
    for k, v in R["inputs"].items():
        assert v["source"].split(":")[0] in ("Design", "Assumption", "Calculated"), k
    assert R["_label"].startswith("Calculated")
