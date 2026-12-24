"""Explorer 6 FEA harness (CP-M3, D-033): CalculiX static checks of the structural parts under the CP-M1 load cases.

Run with FreeCAD's python (it has FreeCAD, numpy, scipy, matplotlib; gmsh.exe and ccx.exe sit next to it):

    "C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/fea.py            # every part (about 30 min)
    ... fea.py --parts bogie,rocker      # some parts
    ... fea.py --hand                    # the hand-sum plate check only
    ... fea.py --converge                # the mesh-convergence check (bogie) only

Reads out/rover2.FCStd (the robot at rest) and sim/out/rover2_loads.json; writes out/rover2_fea.json and one picture
per part in out/fea/. Scratch files (meshes, CalculiX decks and results) go to <temp>/rover2_fea.

Method (Calculated, first order, linear elastic, small deflection):
- The part is fused with the parts bonded to it (doublers), meshed by gmsh in 10-node tetrahedra and solved by
  CalculiX, one step per load case.
- The support is held rigidly on its holes and on the faces the mating part touches (bolt bores, bearing bores,
  clamped faces). Each load is spread over its holes and touching faces as a rigid joint would spread it: the same
  force and moment, shared out in proportion to each node's lever (`distribute`). Own weight is gravity on the mesh.
- Von Mises stress is judged away from the held and loaded patches (more than one plate thickness from them):
  the peak right at a rigid patch is a modelling artefact (a real bolt or bearing is not rigid). The peak is reported
  as well.
- Rule (Owner, D-033): stress at most yield / 2, each part bends at most 1 mm.
- CP-M3c (D-035): the tube arms are judged as bolted assemblies: the arm plate, its doublers, tubes, sandwich plates
  and the corner head bolted on its pad (the head stiffens the pad; its own weight is then counted twice, a few
  newtons at 3 g). A tube is bonded to the plate only at its bolts (`unbond`); the 6061 tube is judged at the 5052
  limit (conservative).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / "out"
PICS = OUT / "fea"
LOADS = ROOT / "sim" / "out" / "rover2_loads.json"
RESULT = Path(os.environ.get("ROVER2_FEA_RESULT", OUT / "rover2_fea.json"))   # another file: run parts side by side
FCSTD = OUT / "rover2.FCStd"
WORK = Path(os.environ.get("ROVER2_FEA_WORK", Path(tempfile.gettempdir()) / "rover2_fea"))
BIN = Path(os.environ.get("FREECAD_BIN", Path(sys.executable).parent))   # gmsh and ccx sit beside FreeCAD's python
GMSH = BIN / "gmsh.exe"
CCX = BIN / "ccx.exe"

NM = 1000.0  # N.m -> N.mm
HEALED = set()  # CAD solids that needed shape healing before meshing

# Mesh and judging inputs (labelled). Mid-side nodes sit on straight edges (no inverted curved elements);
# a hole is then a many-sided polygon, which changes its stiffness very little.
MESH = {
    "size_mm": (3.0, "Assumption: 10-node tetrahedra up to 3 mm on 4 mm plate, down to 1 mm at holes and bends "
                     "(the convergence check shows the result settles)"),
    "min_size_mm": (1.0, "Assumption: smallest element"),
    "body_size_mm": (10.0, "Assumption: the large 2 mm body is meshed up to 10 mm across the sheet, 2 mm smallest, "
                           "about 3 elements round a hole (CP-P2: none before, gmsh failed on the new blocks; one quadratic element through 2 mm reads bending a little "
                           "stiff and hole edges coarse: read the body's numbers as an estimate)"),
    "curvature_per_turn": (8, "Assumption: about 8 elements around a hole (fewer on the smallest holes, limited by "
                              "the smallest element)"),
    "tube_allowable_mpa": (120.0, "Design (D-035): 6061-T6 extruded tube, 240 MPa minimum yield (ASTM B221) / 2; "
                                  "the tube's nodes are judged at this, the 5052 plates at theirs (one modulus, "
                                  "68.9 vs 70.3 GPa, 2 % apart)"),
    "clear_after_defl_mm": (3.0, "Owner (D-036): arms keep at least 3 mm of every running gap under the 3 g "
                                 "deflection (sweep minimum gap minus the peak 3 g deflection of each arm moving in it)"),
    "away_from_patch": (1.0, "Assumption: stress judged more than 1 plate thickness from a held or loaded patch "
                             "(Saint-Venant)"),
    "low_stress_share": (0.25, "Calculated: share of the part's volume below a quarter of the allowable in every case: "
                               "where the topology study (CP-M4) can take metal"),
}


# --------------------------------------------------------------------------------------------- pure helpers (tested)
def distribute(X, force_n, moment_nm, point_mm):
    """Spread a force (N) and moment (N.m) acting at point_mm over the nodes X (n, 3) as a rigid joint would.

    Each node gets F/n plus w x r (r from the node set's centroid), with w chosen so the moments add up exactly.
    Returns (n, 3) nodal forces in N. The sum of forces is F and the sum of moments about point_mm is M.
    """
    X = np.asarray(X, float)
    F = np.asarray(force_n, float)
    c = X.mean(axis=0)
    r = X - c
    Mc = np.asarray(moment_nm, float) * NM + np.cross(np.asarray(point_mm, float) - c, F)
    I = np.einsum("ni,ni->", r, r) * np.eye(3) - r.T @ r
    w = np.linalg.pinv(I) @ Mc
    return F / len(X) + np.cross(w, r)


def von_mises(S):
    """S (n, 6) = sxx, syy, szz, sxy, syz, szx -> (n,) von Mises stress."""
    S = np.asarray(S, float)
    sx, sy, sz, txy, tyz, tzx = S.T
    return np.sqrt(0.5 * ((sx - sy) ** 2 + (sy - sz) ** 2 + (sz - sx) ** 2) + 3 * (txy ** 2 + tyz ** 2 + tzx ** 2))


def tet10_order(corners, mids):
    """Permutation that puts gmsh's 6 mid-side nodes in CalculiX (Abaqus) order.

    corners (4, 3), mids (6, 3) -> list of 6 indices into mids for the edges 01, 12, 20, 03, 13, 23.
    """
    edges = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)]
    out = []
    for a, b in edges:
        m = 0.5 * (corners[a] + corners[b])
        out.append(int(np.argmin(np.linalg.norm(mids - m, axis=1))))
    if sorted(out) != list(range(6)):
        raise ValueError("tet10 mid-side nodes do not match the edges")
    return out


def read_msh22(path):
    """gmsh ASCII 2.2 -> (node ids (n,), coords (n, 3), tet10 connectivity (m, 10) in gmsh order, as node ids)."""
    lines = Path(path).read_text().splitlines()
    i = lines.index("$Nodes")
    n = int(lines[i + 1])
    nd = np.array([l.split() for l in lines[i + 2:i + 2 + n]], float)
    j = lines.index("$Elements")
    m = int(lines[j + 1])
    tets = []
    for l in lines[j + 2:j + 2 + m]:
        p = l.split()
        if p[1] == "11":
            nt = int(p[2])
            tets.append([int(v) for v in p[3 + nt:3 + nt + 10]])
    return nd[:, 0].astype(int), nd[:, 1:4], np.array(tets, int)


def read_frd(path):
    """CalculiX .frd -> list of steps, each {"U": {node: (3,)}, "S": {node: (6,)}} (in the order they were written)."""
    steps, cur, block, want = [], None, None, None
    with open(path, "r") as fh:
        for line in fh:
            key = line[:5]
            if line.startswith(" -4  DISP"):
                cur = {"U": {}, "S": {}}
                steps.append(cur)
                block, want = "U", 3
            elif line.startswith(" -4  STRESS"):
                if cur is None or cur["S"]:
                    cur = {"U": {}, "S": {}}
                    steps.append(cur)
                block, want = "S", 6
            elif line.startswith(" -4"):
                block = None
            elif key.startswith(" -3"):
                block = None
            elif block and line.startswith(" -1"):
                node = int(line[3:13])
                vals = [float(line[13 + 12 * k:25 + 12 * k]) for k in range(want)]
                cur[block][node] = vals
    return steps


# --------------------------------------------------------------------------------------------- parts and their joints
def _h(x, y, z, d):
    return ((x, y, z), d)


# Each part: the CAD objects fused into it, material, plate thickness, the support and the load joints (by the
# 'at' label in rover2_loads.json; matched by the first key that appears in the label).
PARTS = {
    "knuckle": {
        "objs": ["knuckle_R_L"], "mat": "5052-H32", "t": 6.0, "source": ("corner", "R", "knuckle"),
        "support": {"holes": [_h(-240, 250, 144, 6.0), _h(-257, 250, 144, 3.2), _h(-223, 250, 144, 3.2)],
                    "mates": ["kingpin_R_L", "kingpin_nut_R_L", "spacer_kingpin_R_L"]},
        "joints": {
            "motor boss": {"holes": [_h(-253.4, 218, 64.2, 3.4), _h(-253.4, 218, 79.8, 3.4), _h(-240, 218, 56.5, 3.4),
                                     _h(-240, 218, 87.5, 3.4), _h(-226.6, 218, 64.2, 3.4), _h(-226.6, 218, 79.8, 3.4)]},
            # the motor face covers the whole drop plate: the 6 screws carry the load (no face patch, else no metal
            # would be left to judge)
            "servo torque into the kingpin": "support",
        },
    },
    "head_rear": {
        "objs": ["head_R_L", "head_doubler_R_L", "head_pad_R_L"], "mat": "5052-H32", "t": 3.0, "source": ("corner", "R", "head"),
        "support": {"holes": [_h(-256, 118, 178, 3.4), _h(-224, 118, 178, 3.4), _h(-256, 118, 202, 3.4),
                              _h(-224, 118, 202, 3.4), _h(-256, 118, 190, 3.0)],
                    "mates": ["rocker_L"]},
        "joints": {
            "kingpin bearing seat": {"holes": [_h(-240, 250, 156, 22.0)],
                                     "mates": ["bearing_head_a_R_L", "bearing_head_b_R_L"]},
            "servo reaction": {"holes": [_h(-258, 234, 152, 3.4), _h(-258, 266, 152, 3.4), _h(-222, 234, 152, 3.4),
                                         _h(-222, 266, 152, 3.4)], "mates": ["standoffs_R_L"]},
        },
    },
    "head_bogie": {
        "objs": ["head_F_L", "head_doubler_F_L", "head_pad_F_L"], "mat": "5052-H32", "t": 3.0, "source": ("corner", "F", "head"),
        "support": {"holes": [_h(234, 169, 174, 3.4), _h(266, 169, 174, 3.4), _h(234, 169, 198, 3.4),
                              _h(266, 169, 198, 3.4), _h(234, 169, 186, 3.0)],
                    "mates": ["bogie_L"]},
        "joints": {
            "kingpin bearing seat": {"holes": [_h(250, 250, 156, 22.0)],
                                     "mates": ["bearing_head_a_F_L", "bearing_head_b_F_L"]},
            "servo reaction": {"holes": [_h(232, 234, 152, 3.4), _h(232, 266, 152, 3.4), _h(268, 234, 152, 3.4),
                                         _h(268, 266, 152, 3.4)], "mates": ["standoffs_F_L"]},
        },
    },
    "servo_plate": {
        "objs": ["servo_plate_R_L"], "mat": "5052-H32", "t": 4.0, "source": ("corner", "R", "servo_plate"),
        "support": {"holes": [_h(-258, 234, 178, 4.3), _h(-258, 266, 178, 4.3), _h(-222, 234, 178, 4.3),
                              _h(-222, 266, 178, 4.3)], "mates": ["standoffs_R_L"]},
        "joints": {
            "servo ear screws": {"holes": [_h(-254.4, 245, 178, 3.3), _h(-254.4, 255, 178, 3.3),
                                           _h(-204.9, 245, 178, 3.3), _h(-204.9, 255, 178, 3.3)]},
        },
    },
    "rocker": {
        "objs": ["rocker_L", "rocker_ring_L", "rocker_doubler_L", "rocker_root_L", "rocker_tube_L", "rocker_sw_a_L", "rocker_sw_b_L",
                 "rocker_tsp_L", "head_R_L"],
        "unbond": [("rocker_tube_L", 116.0, 1)],   # CP-M3c (D-035): 40 x 15 x 2 6061-T6 tube
        "tube": ["rocker_tube_L"], "defl": "clearance",
        "mat": "5052-H32", "t": 4.0, "source": ("arm", "rocker"),
        "support": {"holes": [_h(0, 111, 195, 42.0)], "mates": ["bearing_rocker_a_L", "bearing_rocker_b_L"]},
        "joints": {
            "head bolts": {"holes": [_h(-256, 114, 178, 3.4), _h(-224, 114, 178, 3.4), _h(-256, 114, 202, 3.4),
                                     _h(-224, 114, 202, 3.4), _h(-256, 114, 190, 3.0), _h(-224, 114, 190, 3.0)],
                           "mates": ["head_R_L"]},
            "knee actuator pin": {"holes": [_h(-170, 114, 183, 8.0), _h(-170, 130, 183, 8.0)],
                                  "mates": ["pin_knee_rear_L", "spacer_knee_rear_L"]},
            "differential link": {"holes": [_h(0, 114, 264, 3.2)], "mates": ["horn_ball_L"]},
        },
    },
    "front_arm": {
        "objs": ["front_arm_L", "front_ring_L", "front_doubler_L", "front_arm_tube_L", "front_sw_a_L", "front_sw_b_L", "front_arm_tsp_L",
                 "front_dbl_b_L"],
        "tube": ["front_arm_tube_L"], "defl": "clearance",
        "unbond": [("front_arm_tube_L", 123.0, -1)],
        "mat": "5052-H32", "t": 4.0, "source": ("arm", "front_arm"),
        "support": {"holes": [_h(0, 130, 195, 42.0)]},
        "joints": {
            "bogie pivot": {"holes": [_h(120, 133, 145, 10.0), _h(120, 137, 145, 10.0)], "mates": ["bogie_bolt_L", "bogie_nut_L"]},
            "knee actuator pin": {"holes": [_h(-41.8, 133, 244.8, 8.0)], "mates": ["pin_knee_front_L"]},
        },
    },
    "bogie": {
        "objs": ["bogie_L", "bogie_ring_in_L", "bogie_ring_out_L", "bogie_tube_m_L", "bogie_tube_f_L", "bogie_sw_ma_L", "bogie_sw_mb_L",
                 "bogie_sw_fa_L", "bogie_sw_fb_L", "bogie_tsp_m_L", "bogie_tsp_f_L", "head_M_L",
                 "head_F_L"],
        "unbond": [("bogie_tube_m_L", 159.0, 1), ("bogie_tube_f_L", 159.0, 1)],
        "tube": ["bogie_tube_m_L", "bogie_tube_f_L"], "defl": "clearance",
        "mat": "5052-H32", "t": 4.0, "source": ("arm", "bogie"),
        "support": {"holes": [_h(120, 172, 145, 32.0), _h(120, 182, 145, 32.0)], "mates": ["bearing_bogie_a_L", "bearing_bogie_b_L"]},
        "joints": {
            "corner M head bolts": {"holes": [_h(-26, 165, 174, 3.4), _h(6, 165, 174, 3.4), _h(-26, 165, 198, 3.4),
                                              _h(6, 165, 198, 3.4), _h(-26, 165, 186, 3.0), _h(6, 165, 186, 3.0)],
                                    "mates": ["head_M_L"]},
            "corner F head bolts": {"holes": [_h(234, 165, 174, 3.4), _h(266, 165, 174, 3.4), _h(234, 165, 198, 3.4),
                                              _h(266, 165, 198, 3.4), _h(234, 165, 186, 3.0), _h(266, 165, 186, 3.0)],
                                    "mates": ["head_F_L"]},
        },
    },
    "rocker_block": {
        "objs": ["rocker_block_L"], "mat": "6061-T6", "t": 20.0, "source": ("block",), "push_rule": True,
        "support": {"holes": [_h(19, 86, 183, 2.5), _h(19, 86, 212, 2.5), _h(-14, 86, 228, 2.5),
                              _h(19, 86, 228, 2.5), _h(3, 86, 228, 3.0), _h(19, 86, 197, 3.0)], "mates": ["tray"]},
        "joints": {
            "stub shaft": {"holes": [_h(0, 86, 195, 24.98)], "mates": ["rocker_shaft_L"]},
        },
    },
    "diff_bar": {
        "objs": ["diff_bar"], "mat": "5052-H32", "t": 4.0, "source": ("bar",),
        "support": {"holes": [_h(60, 0, 255.5, 4.2)]},
        "joints": {
            "right link on the bar end": {"holes": [_h(60, -108, 255.5, 3.2)]},
            "link on the bar end": {"holes": [_h(60, 108, 255.5, 3.2)]},
        },
    },
    "body": {
        "objs": ["tray", "deck", "wall_doubler_L", "wall_doubler_Rt", "rocker_block_L", "rocker_block_Rt",
                 "diff_bracket"],
        "mat": "5052-H32", "t": 2.0, "source": ("body",), "size_key": "body_size_mm",   # deck 1.5 (CP-M11)
        "support": {"holes": [_h(0, 86, 195, 24.98), _h(0, -86, 195, 24.98)],
                    "mates": ["rocker_shaft_L", "rocker_shaft_Rt"]},
        "joints": {
            "contents": {"plane": [(2, 167.0)]},
            "link": {"near": [((60.0, 0.0, 252.0), 14.0)]},
        },
    },
    # CP-P2: the same body free, with the arms' own forces and moments in the clamp blocks. "body" above holds both
    # bores rigidly, so the moments the arms put into the walls never load it.
    "body_arms": {
        "objs": ["tray", "deck", "wall_doubler_L", "wall_doubler_Rt", "rocker_block_L", "rocker_block_Rt",
                 "diff_bracket"],
        "mat": "5052-H32", "t": 2.0, "source": ("body_arms",), "size_key": "body_size_mm", "push_rule": True,
        "support": {"near": [((0.0, 0.0, 165.0), 20.0)]},
        "joints": {
            "(right) on the stub": {"holes": [_h(0, -86, 195, 24.98)], "mates": ["rocker_shaft_Rt"]},
            "on the stub": {"holes": [_h(0, 86, 195, 24.98)], "mates": ["rocker_shaft_L"]},
            "contents": {"plane": [(2, 167.0)]},
            "link": {"near": [((60.0, 0.0, 252.0), 14.0)]},
        },
    },
}


def balanced(loads, point_mm):
    """CP-P2: the loads plus what closes them, put on the contents at point_mm, so the small held patch carries nothing.
    -> (the closing load, residual force N, residual moment N.m). Not closed by itself: the bar's share of the rocker
    torque (the 'distributed' mass model, reported in rover2_loads.json) and the links' offset."""
    c = np.asarray(point_mm, float)
    F = sum((np.asarray(l["force_n"], float) for l in loads), np.zeros(3))
    M = sum((np.asarray(l.get("moment_nm", [0, 0, 0]), float)
             + np.cross(np.asarray(l["point_mm"], float) - c, np.asarray(l["force_n"], float)) / NM for l in loads),
            np.zeros(3))
    return {"at": "contents (closing)", "point_mm": list(point_mm), "force_n": (-F).tolist(),
            "moment_nm": (-M).tolist()}, F, M


def cases_for(name, L):
    """-> list of (case name, [load dicts {at, point_mm, force_n, moment_nm, gravity?}]) for one part."""
    src = PARTS[name]["source"]
    out = []
    if src[0] == "corner":
        _, c, part = src
        for case, parts in L["corner_cases"]["corners"][c].items():
            if part in parts and "loads" in parts[part]:
                out.append((case, parts[part]["loads"]))
        return out
    for model, key in (("masses where they are", "arm_cases"), ("masses at the body", "arm_cases_lumped")):
        for case, v in L[key].items():
            if src[0] == "arm":
                for side in ("left", "right"):
                    loads = v["sides"][side][src[1]]["loads"]
                    out.append((f"{case} / {side} / {model}", loads))
            elif src[0] == "block":
                for side in ("left", "right"):
                    bi = v["sides"][side]["body_in"]
                    out.append((f"{case} / {side} / {model}", [bi["stub_shaft_rear"], bi["stub_shaft_front"]]))
            elif src[0] == "bar":
                loads = [l for l in v["body"]["loads"] if "link" in l["at"]]
                out.append((f"{case} / {model}", loads))
            elif src[0] == "body":
                links = [l for l in v["body"]["loads"] if "link" in l["at"]]
                cw = {"at": "contents", "point_mm": [0.0, 0.0, 167.0], "force_n": v["body"]["contents_weight_n"],
                      "moment_nm": [0, 0, 0]}
                # the links act on the bar; the bar's pivot passes their sum to the deck bracket
                out.append((f"{case} / {model}", [cw] + [dict(l, at="link " + l["at"]) for l in links]))
            elif src[0] == "body_arms":
                cw = {"at": "contents", "point_mm": [0.0, 0.0, 167.0], "force_n": v["body"]["contents_weight_n"],
                      "moment_nm": [0, 0, 0]}
                ls = [cw] + [dict(l, at="link " + l["at"]) if "link" in l["at"] else l for l in v["body"]["loads"]]
                out.append((f"{case} / {model}", ls + [balanced(ls, (0.0, 0.0, 167.0))[0]]))
    return out


_PUSH = {}


def push_loads():
    """CP-P2 run 3 (D-039 full rule): the arm cases again with one wheel, or all three of a side, pushed sideways.
    -> {mass model: {push name: (side, cases)}}, worked once per run from sim/rover2_loads.py (not stored there)."""
    if not _PUSH:
        import importlib.util
        sp = importlib.util.spec_from_file_location("rover2_loads", ROOT / "sim" / "rover2_loads.py")
        LD = importlib.util.module_from_spec(sp)
        sp.loader.exec_module(LD)
        sets = {}
        for sg, w in ((1.0, "out"), (-1.0, "in")):
            for c in "RMF":
                sets[f"wheel {c} pushed {w}"] = {c: sg}
            sets[f"all three pushed {w}"] = {c: sg for c in "RMF"}
        for model, lumped in (("masses where they are", False), ("masses at the body", True)):
            LD.LUMPED["on"] = lumped
            _PUSH[model] = {f"{s} {n}": (s, LD.arm_cases(push={s: d})) for s in ("left", "right")
                            for n, d in sets.items()}
        LD.LUMPED["on"] = False
    return _PUSH


def push_cases_for(name):
    """The side-push cases of one part (same form as cases_for); corner parts have their own side cases already."""
    src = PARTS[name]["source"]
    out = []
    if src[0] not in ("arm", "block", "body_arms"):
        return out
    for model, sets in push_loads().items():
        for pn, (s, cases) in sets.items():
            for c, loads in cases_for(name, {"arm_cases": cases, "arm_cases_lumped": {}}):
                case, *rest = c.split(" / ")
                if src[0] != "body_arms" and rest[0] != s:     # the side that is not pushed is as listed
                    continue
                out.append((f"{case} / {pn} / {model}", loads))
    return out


def joint_for(name, at):
    if "own weight" in at:
        return "gravity"
    for key, spec in PARTS[name]["joints"].items():
        if key in at:
            return PARTS[name]["support"] if spec == "support" else spec
    raise KeyError(f"{name}: no joint for load '{at}'")


# --------------------------------------------------------------------------------------------- FreeCAD side
def unbond(sh, y0, sgn, r_keep=4.5):
    """CP-M3c: a tube lying on an arm plate is bolted to it only at its joints. Cut a 0.3 mm layer off the tube's
    contact face (at y0, the tube on the sgn side) except a washer-sized disc around each small y-axis hole (the bolts
    and the knee pin), so the fused model bonds the two only there."""
    import Part
    import FreeCAD as App
    bb = sh.BoundBox
    ys = y0 if sgn > 0 else y0 - 0.3
    slab = Part.makeBox(bb.XLength + 2, 0.3, bb.ZLength + 2, App.Vector(bb.XMin - 1, ys, bb.ZMin - 1))
    keep = []
    for f in sh.Faces:
        su = f.Surface
        if isinstance(su, Part.Cylinder) and su.Radius < 3.0 and abs(abs(su.Axis.y) - 1) < 1e-6:
            keep.append(Part.makeCylinder(r_keep, 0.3, App.Vector(su.Center.x, ys, su.Center.z), App.Vector(0, 1, 0)))
    uniq = {}
    for k in keep:
        c = k.BoundBox.Center
        uniq[(round(c.x, 1), round(c.z, 1))] = k
    if uniq:
        slab = slab.cut(Part.makeCompound(list(uniq.values())))
    return sh.cut(slab), len(uniq)


def tube_mask(doc, tubes, objs, X):
    """CP-M3c: True for the mesh nodes in a 6061 tube (a node shared with a 5052 plate counts as plate)."""
    import FreeCAD as App

    def shp(n):
        return (doc.getObject(n) or doc.getObjectsByLabel(n)[0]).Shape

    m = np.zeros(len(X), bool)
    others = [shp(n) for n in objs if n not in tubes]
    for n in tubes:
        sh = shp(n)
        bb = sh.BoundBox
        lo = np.array([bb.XMin, bb.YMin, bb.ZMin]) - 0.1
        hi = np.array([bb.XMax, bb.YMax, bb.ZMax]) + 0.1
        for i in np.where(np.all((X >= lo) & (X <= hi), axis=1))[0]:
            v = App.Vector(*X[i])
            if sh.isInside(v, 0.05, True) and not any(o.BoundBox.isInside(v) and o.isInside(v, 0.05, True)
                                                       for o in others):
                m[i] = True
    return m


def part_shape(doc, objs, unbonds=()):
    import Part  # noqa: F401
    ub = {n: (y0, sg) for n, y0, sg in unbonds}
    shapes = []
    for n in objs:
        o = doc.getObject(n) or (doc.getObjectsByLabel(n) or [None])[0]
        if o is None:
            raise KeyError(n)
        sh = o.Shape.copy()
        if not sh.isValid():  # e.g. the knuckle's bend leaves a reversed face flag; healing keeps the volume
            v0 = sh.Volume
            sh.fix(1e-4, 1e-4, 1e-3)
            if not sh.isValid() or abs(sh.Volume / v0 - 1) > 1e-4:
                raise RuntimeError(f"{n}: invalid solid that healing cannot repair")
            HEALED.add(n)
        if n in ub:
            sh, _nk = unbond(sh, *ub[n])
        shapes.append(sh)
    s = shapes[0]
    for t in shapes[1:]:
        s = s.fuse(t)
    s = s.removeSplitter()
    if len(s.Solids) != 1:
        raise RuntimeError(f"{objs}: fused into {len(s.Solids)} solids (parts must touch to be bonded)")
    return s.Solids[0]


def cylinders(shape):
    import Part
    out = []
    for f in shape.Faces:
        su = f.Surface
        if not isinstance(su, Part.Cylinder) or (su.Radius > 19 and abs(su.Radius - 21.0) > 0.1):   # 42 mm pivot seats (CP-P1c)
            continue
        a = np.array([su.Axis.x, su.Axis.y, su.Axis.z])
        a /= np.linalg.norm(a)
        p0 = np.array([su.Center.x, su.Center.y, su.Center.z])
        pts = np.array([[v.X, v.Y, v.Z] for v in f.Vertexes] or [[p0[0], p0[1], p0[2]]])
        u0, u1, v0, v1 = f.ParameterRange
        q = f.valueAt((u0 + u1) / 2, (v0 + v1) / 2)
        pts = np.vstack([pts, [q.x, q.y, q.z]])
        ax = (pts - p0) @ a
        out.append({"r": su.Radius, "a": a, "p0": p0, "lo": ax.min(), "hi": ax.max()})
    return out


def select(spec, X, bnd, cyl, doc):
    """Node indices (into X) for a joint spec: holes, faces touching mates, a plane, or nodes near a point."""
    idx = set()
    missing = []
    for (pt, d) in spec.get("holes", []):
        pt = np.asarray(pt, float)
        hit = 0
        for c in cyl:
            if abs(c["r"] - d / 2) > 0.1:
                continue
            v = pt - c["p0"]
            s = v @ c["a"]
            if np.linalg.norm(v - s * c["a"]) > 0.6 or not (c["lo"] - 6 <= s <= c["hi"] + 6):
                continue
            w = X - c["p0"]
            sa = w @ c["a"]
            rad = np.linalg.norm(w - np.outer(sa, c["a"]), axis=1)
            sel = np.where((np.abs(rad - c["r"]) < 0.04 * c["r"] + 0.01) & (sa > c["lo"] - 0.01) & (sa < c["hi"] + 0.01))[0]
            idx.update(sel.tolist())
            hit += len(sel)
        if hit == 0:
            raise RuntimeError(f"hole {tuple(pt)} d{d} not found")
    for n in spec.get("mates", []):
        o = doc.getObject(n)
        if o is None:
            missing.append(n)
            continue
        import FreeCAD as App
        sh = o.Shape
        bb = sh.BoundBox
        cand = [i for i in bnd if bb.XMin - 0.2 <= X[i, 0] <= bb.XMax + 0.2 and bb.YMin - 0.2 <= X[i, 1] <= bb.YMax + 0.2
                and bb.ZMin - 0.2 <= X[i, 2] <= bb.ZMax + 0.2]
        for i in cand:
            if sh.isInside(App.Vector(*X[i]), 0.02, True):
                idx.add(i)
    for (axis, val) in spec.get("plane", []):
        idx.update(np.where(np.abs(X[:, axis] - val) < 0.01)[0].tolist())
    for (pt, rad) in spec.get("near", []):
        b = np.array(sorted(bnd))
        dd = np.linalg.norm(X[b] - np.asarray(pt), axis=1)
        idx.update(b[dd < rad].tolist())
    if not idx:
        raise RuntimeError(f"joint {spec} selects no nodes")
    return np.array(sorted(idx)), missing


def bond_edges(doc, objs, X, bnd):
    """Boundary nodes lying on the surfaces of two of the fused parts at once: the edge of a bonded interface."""
    if len(objs) < 2:
        return set()
    import FreeCAD as App
    shapes = [doc.getObject(n).Shape for n in objs]
    bl = np.array(sorted(bnd))
    on = []
    for sh in shapes:
        bb = sh.BoundBox
        m = ((X[bl, 0] > bb.XMin - 0.1) & (X[bl, 0] < bb.XMax + 0.1) & (X[bl, 1] > bb.YMin - 0.1)
             & (X[bl, 1] < bb.YMax + 0.1) & (X[bl, 2] > bb.ZMin - 0.1) & (X[bl, 2] < bb.ZMax + 0.1))
        hit = set()
        for i in bl[m]:
            if sh.isInside(App.Vector(*X[i]), 0.02, True):
                hit.add(int(i))
        on.append(hit)
    out = set()
    for a in range(len(on)):
        for b in range(a + 1, len(on)):
            out |= on[a] & on[b]
    return out


# --------------------------------------------------------------------------------------------- mesh, solve, read
def mesh(shape, tag, size, min_size=None, curvature=None, adapt_first=False):
    WORK.mkdir(parents=True, exist_ok=True)
    brep = WORK / f"{tag}.brep"
    msh = WORK / f"{tag}.msh"
    shape.exportBrep(str(brep))
    base = [str(GMSH), str(brep), "-3", "-order", "2", "-format", "msh22", "-o", str(msh),
            "-clmax", str(size), "-clmin", str(min_size or min(MESH["min_size_mm"][0], size / 2)),
            "-setnumber", "Mesh.MeshSizeFromCurvature",
            str(MESH["curvature_per_turn"][0] if curvature is None else curvature),
            "-setnumber", "Mesh.SecondOrderLinear", "1", "-v", "2"]
    # gmsh settings tried in turn: Delaunay; then the MeshAdapt surface mesher; then with OCC healing of tiny edges
    tries = [["-setnumber", "Mesh.Algorithm3D", "1"],
             ["-setnumber", "Mesh.Algorithm3D", "1", "-setnumber", "Mesh.Algorithm", "1"],
             ["-setnumber", "Mesh.Algorithm3D", "1", "-setnumber", "Geometry.OCCFixSmallEdges", "1",
              "-setnumber", "Geometry.OCCFixSmallFaces", "1"]]
    if adapt_first:  # the body: Delaunay gives 388,853 nodes, where ccx's direct solver crashes (0xC0000005) with
        tries = [tries[1], tries[0], tries[2]]  # memory to spare; MeshAdapt gives 329,948 at the same element sizes
    for k, extra in enumerate(tries):
        with open(WORK / f"{tag}.gmsh.log", "w") as log:
            r = subprocess.run(base + extra, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                               timeout=900)
        if r.returncode == 0:
            break
        if k == len(tries) - 1:
            raise RuntimeError(f"gmsh could not mesh {tag}: see {WORK / (tag + '.gmsh.log')}")
    ids, X, tets = read_msh22(msh)
    pos = {nid: k for k, nid in enumerate(ids)}
    T = np.vectorize(pos.get)(tets)
    perm = tet10_order(X[T[0, :4]], X[T[0, 4:]])
    T = np.hstack([T[:, :4], T[:, 4:][:, perm]])
    # check the order on a sample
    for e in T[:: max(1, len(T) // 50)]:
        if tet10_order(X[e[:4]], X[e[4:]]) != list(range(6)):
            raise RuntimeError("mixed tet10 node orders")
    return X, T


def boundary(T):
    """Boundary faces (corner triples, as indices) and boundary node set (corner and mid-side)."""
    fc = [(0, 1, 2, 4, 5, 6), (0, 1, 3, 4, 8, 7), (0, 2, 3, 6, 9, 7), (1, 2, 3, 5, 9, 8)]
    F = np.vstack([T[:, list(f)] for f in fc])
    key = np.sort(F[:, :3], axis=1)
    _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    B = F[cnt[inv.ravel()] == 1]
    return B[:, :3], set(np.unique(B).tolist())


def volumes(X, T):
    a, b, c, d = (X[T[:, k]] for k in range(4))
    return np.abs(np.einsum("ij,ij->i", np.cross(b - a, c - a), d - a)) / 6.0


def write_deck(path, X, T, fixed, steps, mat):
    E = mat["e_gpa"] * 1000.0
    rho = mat["density_g_cm3"] * 1e-9
    with open(path, "w") as f:
        f.write("*HEADING\nExplorer 6 FEA (cad/rover/fea.py)\n*NODE, NSET=NALL\n")
        for i, p in enumerate(X):
            f.write(f"{i + 1},{p[0]:.6f},{p[1]:.6f},{p[2]:.6f}\n")
        f.write("*ELEMENT, TYPE=C3D10, ELSET=EALL\n")
        for k, e in enumerate(T):
            f.write(f"{k + 1}," + ",".join(str(v + 1) for v in e) + "\n")
        f.write("*NSET, NSET=FIX\n")
        for k in range(0, len(fixed), 12):
            f.write(",".join(str(v + 1) for v in fixed[k:k + 12]) + "\n")
        f.write("*BOUNDARY\nFIX,1,3\n")
        f.write(f"*MATERIAL, NAME=M\n*ELASTIC\n{E:.1f},{mat['nu']}\n*DENSITY\n{rho:.4e}\n")
        f.write("*SOLID SECTION, ELSET=EALL, MATERIAL=M\n")
        for st in steps:
            f.write("*STEP\n*STATIC\n*CLOAD, OP=NEW\n")
            for i, fv in st["cload"].items():
                for d in range(3):
                    if abs(fv[d]) > 1e-12:
                        f.write(f"{i + 1},{d + 1},{fv[d]:.6e}\n")
            g, gdir = st["grav"]
            f.write(f"*DLOAD, OP=NEW\nEALL,GRAV,{g:.6e},{gdir[0]:.6f},{gdir[1]:.6f},{gdir[2]:.6f}\n")
            f.write("*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n")


def solve(tag, X, T, fixed, steps, mat):
    """Write the CalculiX deck, run it, return [(U (n, 3), S (n, 6))] per step."""
    deck = WORK / f"{tag}.inp"
    write_deck(deck, X, T, fixed, steps, mat)
    env = dict(os.environ, OMP_NUM_THREADS="8", CCX_NPROC_EQUATION_SOLVER="8")
    logp = WORK / f"{tag}.ccx.log"
    with open(logp, "w") as log:
        r = subprocess.run([str(CCX), "-i", tag], cwd=str(WORK), stdout=log, stderr=subprocess.STDOUT,
                           stdin=subprocess.DEVNULL, env=env, timeout=10800)
    txt = logp.read_text(errors="replace")
    if r.returncode != 0 or "*ERROR" in txt:
        raise RuntimeError(f"ccx failed for {tag} (exit {r.returncode & 0xFFFFFFFF:#x}):\n{txt[-2000:]}")
    res = read_frd(WORK / f"{tag}.frd")
    if len(res) != len(steps):
        raise RuntimeError(f"{tag}: {len(res)} result steps for {len(steps)} load steps")
    n = len(X)
    out = []
    for s in res:
        U = np.zeros((n, 3))
        S = np.zeros((n, 6))
        for k, v in s["U"].items():
            U[k - 1] = v
        for k, v in s["S"].items():
            S[k - 1] = v
        out.append((U, S))
    (WORK / f"{tag}.frd").unlink(missing_ok=True)  # large; the numbers are kept in the JSON
    return out


# --------------------------------------------------------------------------------------------- one part
def build_units(name, X, bnd, cyl, doc, case_loads, only=None):
    """Unit load steps and, per case, the factors that combine them (linear superposition).

    Each joint gets 6 unit steps (1 N along x, y, z and 1 N.mm about x, y, z at the joint's centroid, spread by
    `distribute`); own weight gets 3 (unit gravity along x, y, z). A case is then sum(factor x unit result), which is
    exact for a linear model and needs far fewer solves than one per case.
    -> fixed nodes, unit steps, cases [(name, {unit index: factor}, applied force)], patch nodes, notes.
    """
    sup, miss = select(PARTS[name]["support"], X, bnd, cyl, doc)
    patch = set(sup.tolist())
    notes = [f"mate {m} not in the CAD (skipped)" for m in miss]
    joints = {}
    units = []
    cases = []
    E = np.eye(3)

    def unit_index(key, comp):
        return joints[key]["first"] + comp

    for case, loads in case_loads:
        if only and case not in only:
            continue
        f = {}
        for ld in loads:
            F = np.asarray(ld["force_n"], float)
            M = np.asarray(ld.get("moment_nm", [0, 0, 0]), float)
            j = joint_for(name, ld["at"])
            if j is PARTS[name]["support"]:
                notes.append(f"'{ld['at']}' acts on the support itself (goes straight to the support)")
                continue
            key = "gravity" if j == "gravity" else json.dumps(j, sort_keys=True, default=str)
            if key not in joints:
                if key == "gravity":
                    joints[key] = {"first": len(units)}
                    for k in range(3):
                        units.append({"case": f"unit gravity {k}", "cload": {}, "grav": (1.0, tuple(E[k]))})
                else:
                    nodes, m2 = select(j, X, bnd, cyl, doc)
                    notes += [f"mate {m} not in the CAD (skipped)" for m in m2]
                    c = X[nodes].mean(axis=0)
                    joints[key] = {"first": len(units), "nodes": nodes, "c": c}
                    patch.update(nodes.tolist())
                    for k in range(6):
                        Fu = E[k] if k < 3 else np.zeros(3)
                        Mu = np.zeros(3) if k < 3 else E[k - 3] / NM
                        fv = distribute(X[nodes], Fu, Mu, c)
                        units.append({"case": f"unit {k} {ld['at']}", "cload": dict(zip(nodes.tolist(), fv)),
                                      "grav": (0.0, (0.0, 0.0, -1.0))})
            if key == "gravity":
                for k in range(3):
                    f[unit_index(key, k)] = f.get(unit_index(key, k), 0.0) + F[k]  # divided by the mass later
            else:
                c = joints[key]["c"]
                Mc = M * NM + np.cross(np.asarray(ld["point_mm"], float) - c, F)
                for k in range(3):
                    f[unit_index(key, k)] = f.get(unit_index(key, k), 0.0) + F[k]
                    f[unit_index(key, 3 + k)] = f.get(unit_index(key, 3 + k), 0.0) + Mc[k]
        applied = sum((np.asarray(l["force_n"], float) for l in loads), np.zeros(3))
        cases.append((case, f, [round(float(x), 2) for x in applied]))
    grav_units = set(range(joints["gravity"]["first"], joints["gravity"]["first"] + 3)) if "gravity" in joints else set()
    return sup, units, cases, patch, sorted(set(notes)), grav_units


def run_part(name, doc, L, size=None, only=None, picture=True, tag=None):
    from scipy.spatial import cKDTree
    t0 = time.time()
    spec = PARTS[name]
    mat = L["materials"][spec["mat"]]
    size = size or MESH[spec.get("size_key", "size_mm")][0]
    tag = tag or name
    shape = part_shape(doc, spec["objs"], spec.get("unbond", ()))
    cyl = cylinders(shape)
    coarse = spec.get("size_key") == "body_size_mm" and size == MESH["body_size_mm"][0]
    X, T = mesh(shape, tag, size, *((2.0, 3, True) if coarse else ()))
    tri, bnd = boundary(T)
    vol = volumes(X, T)
    mass_t = vol.sum() * mat["density_g_cm3"] * 1e-9
    pushes = [] if only else push_cases_for(name)
    fixed, units, case_list, patch, notes, grav_units = build_units(name, X, bnd, cyl, doc, cases_for(name, L) + pushes,
                                                                    only)
    push_names = {c for c, _ in pushes}
    notes += [f"{n}: the CAD solid was invalid (a bend face flag) and was healed, same volume" for n in spec["objs"]
              if n in HEALED]
    res = solve(tag, X, T, fixed, units, mat)
    excl = MESH["away_from_patch"][0] * spec["t"]
    bond = bond_edges(doc, spec["objs"], X, bnd)
    if bond:
        notes.append(f"{len(bond)} nodes on the edges where the fused parts meet are not judged: the model bonds "
                     "them, so it has a sharp re-entrant corner there that the real bolted parts do not")
    pidx = np.array(sorted(patch | bond))
    dist = cKDTree(X[pidx]).query(X)[0]
    away = dist > excl
    if away.sum() < 0.05 * len(X):  # joints cover most of a small part: judge closer in (labelled in the notes)
        excl = 0.5 * excl
        away = dist > excl
        notes.append(f"stress judged beyond {excl} mm of the joints (the joints cover most of the part)")
    allow = mat["allowable_mpa"]
    is_tube = tube_mask(doc, spec["tube"], spec["objs"], X) if spec.get("tube") else np.zeros(len(X), bool)
    allow_n = np.where(is_tube, MESH["tube_allowable_mpa"][0], allow)
    if is_tube.any():
        notes.append(f"{int(is_tube.sum())} tube nodes judged at {MESH['tube_allowable_mpa'][0]} MPa (6061-T6), "
                     f"the rest at {allow} MPa")
    cases, pcases = {}, {}
    env_el = np.zeros(len(T))
    env_u = np.zeros(len(X))
    worst = None
    for case, fac, applied in case_list:
        U = np.zeros_like(res[0][0])
        S = np.zeros_like(res[0][1])
        for k, v in fac.items():
            if v == 0.0:
                continue
            w = v / mass_t if k in grav_units else v
            U += w * res[k][0]
            S += w * res[k][1]
        vm = von_mises(S)
        umag = np.linalg.norm(U, axis=1)
        c = {"vm_away_mpa": round(float(vm[away].max()), 1), "vm_peak_mpa": round(float(vm.max()), 1),
             "u_max_mm": round(float(umag.max()), 3), "applied_n": applied}
        k_at = int(np.argmax(np.where(away, vm, -1)))
        c["vm_away_at_mm"] = [round(float(v), 1) for v in X[k_at]]
        ratio = np.where(away, vm / allow_n, -1.0)
        k_r = int(np.argmax(ratio))
        c["stress_ratio"] = round(float(ratio[k_r]), 3)
        c["stress_ratio_at_mm"] = [round(float(v), 1) for v in X[k_r]]
        c["stress_ratio_in"] = "tube" if is_tube[k_r] else "plate"
        c["plate_vm_away_mpa"] = round(float(vm[away & ~is_tube].max()), 1)
        if is_tube.any():
            c["tube_vm_away_mpa"] = round(float(vm[away & is_tube].max()), 1)
        k_u = int(np.argmax(umag))
        c["u_max_at_mm"] = [round(float(v), 1) for v in X[k_u]]
        c["u_max_vector_mm"] = [round(float(v), 3) for v in U[k_u]]
        score = max(c["stress_ratio"], c["u_max_mm"] / 1.0)
        if case in push_names:
            pcases[case] = c
            if not spec.get("push_rule"):                      # reported, not part of this part's own rule (D-034 / D-036)
                continue
        else:
            cases[case] = c
        env_el = np.maximum(env_el, vm[T[:, :4]].mean(axis=1))
        env_u = np.maximum(env_u, umag)
        if worst is None or score > worst[0]:
            worst = (score, case, vm, U)
    wc = worst[1]
    low = float(vol[env_el < MESH["low_stress_share"][0] * allow].sum() / vol.sum())
    judged = {**cases, **pcases} if spec.get("push_rule") else cases
    vmax = max(c["vm_away_mpa"] for c in judged.values())
    umax = max(c["u_max_mm"] for c in judged.values())
    rmax = max(c["stress_ratio"] for c in judged.values())
    clear_rule = spec.get("defl") == "clearance"
    out = {
        "objects": spec["objs"], "material": spec["mat"], "allowable_mpa": allow, "plate_t_mm": spec["t"],
        "mesh": {"size_mm": size, "nodes": int(len(X)), "elements": int(len(T)), "unit_solves": len(units)},
        "fe_mass_g": round(mass_t * 1e6, 1),
        "support": PARTS[name]["support"], "n_cases": len(cases),
        "worst_case": wc, "vm_away_max_mpa": vmax, "vm_peak_max_mpa": max(c["vm_peak_mpa"] for c in judged.values()),
        "u_max_mm": umax,
        "stress_ratio_max": rmax, "plate_vm_away_max_mpa": max(c["plate_vm_away_mpa"] for c in judged.values()),
        "tube_vm_away_max_mpa": max((c.get("tube_vm_away_mpa", 0.0) for c in judged.values()), default=0.0),
        "stress_margin": round(1.0 / rmax, 2) if rmax > 0 else None,
        "deflection_rule": "clearance (D-036, judged in main)" if clear_rule else "flat 1 mm",
        "deflection_margin": round(1.0 / umax, 2) if umax > 0 else None,
        "low_stress_volume_share": round(low, 3),
        "stress_ok": bool(rmax <= 1.0),
        "ok": bool(rmax <= 1.0 and (clear_rule or umax <= 1.0)),
        "notes": notes, "run_s": round(time.time() - t0, 1), "cases": cases,
    }
    if pcases:
        by_r = max(pcases, key=lambda k: pcases[k]["stress_ratio"])
        by_u = max(pcases, key=lambda k: pcases[k]["u_max_mm"])
        groups = {}
        for g, t in (("one wheel", " wheel "), ("all three", " all three ")):
            for m in ("masses where they are", "masses at the body"):
                cs = [c for k, c in pcases.items() if t in k and m in k]
                groups[f"{g} / {m}"] = {"stress_ratio_max": max(c["stress_ratio"] for c in cs),
                                        "u_max_mm": max(c["u_max_mm"] for c in cs)}
        out["side_push"] = {
            "n_cases": len(pcases), "in_rule": bool(spec.get("push_rule")),
            "stress_ratio_max": pcases[by_r]["stress_ratio"],
            "vm_away_max_mpa": max(c["vm_away_mpa"] for c in pcases.values()),
            "u_max_mm": pcases[by_u]["u_max_mm"], "stress_ok": bool(pcases[by_r]["stress_ratio"] <= 1.0),
            "groups": groups,
            "n_over_stress": sum(c["stress_ratio"] > 1.0 for c in pcases.values()),
            "n_over_1mm": sum(c["u_max_mm"] > 1.0 for c in pcases.values()),
            "worst_stress": {by_r: pcases[by_r]}, "worst_deflection": {by_u: pcases[by_u]},
            "_label": "Calculated: D-039 full rule, half of a wheel's 3 g load sideways (Assumption) on one wheel or "
                      "all three of a side"}
    if clear_rule:                                            # D-036: deflection envelope per node for the local check
        WORK.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(WORK / f"{name}_env.npz", X=X, u=env_u)
    if picture:
        PICS.mkdir(parents=True, exist_ok=True)
        out["picture"] = str((PICS / f"{name}.png").relative_to(HERE)).replace("\\", "/")
        draw(PICS / f"{name}.png", X, tri, worst[2], allow, f"{name}, colours for the governing case: {wc}", vmax, umax)
    return out


def draw(path, X, tri, vm, allow, title, vmax, umax):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(9, 6.5), dpi=110)
    ax = fig.add_subplot(111, projection="3d")
    P = X[tri]
    val = vm[tri].mean(axis=1)
    cmap = plt.get_cmap("turbo")
    norm = matplotlib.colors.Normalize(0, allow)
    pc = Poly3DCollection(P, facecolors=cmap(norm(np.clip(val, 0, allow))), edgecolors="none")
    ax.add_collection3d(pc)
    lo, hi = X.min(axis=0), X.max(axis=0)
    span = np.maximum(hi - lo, 0.15 * (hi - lo).max())
    c = (lo + hi) / 2
    ax.set_xlim(c[0] - span[0] / 2, c[0] + span[0] / 2)
    ax.set_ylim(c[1] - span[1] / 2, c[1] + span[1] / 2)
    ax.set_zlim(c[2] - span[2] / 2, c[2] + span[2] / 2)
    ax.set_box_aspect(tuple(span))
    thin = int(np.argmin(hi - lo))  # look at the plate face on (thinnest direction), a little from above
    ax.view_init(*{0: (20, 0), 1: (20, -90), 2: (70, -90)}[thin])
    ax.set_axis_off()
    sm = matplotlib.cm.ScalarMappable(norm=norm, cmap=cmap)
    fig.colorbar(sm, ax=ax, shrink=0.6, label=f"von Mises stress, MPa (scale ends at the allowable {allow} MPa)")
    ax.set_title(f"{title}\nworst of all cases: {vmax} MPa away from the joints, {umax} mm deflection (Calculated)",
                 fontsize=9)
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)


# --------------------------------------------------------------------------------------------- checks
def hand_check(L):
    """Cantilever plate 100 x 20 x 4 mm, 5052, held on one end, 50 N down on the other: beam theory vs FEA."""
    import Part
    mat = L["materials"]["5052-H32"]
    Lb, b, t, F = 100.0, 20.0, 4.0, 50.0
    shape = Part.makeBox(Lb, b, t)
    X, T = mesh(shape, "hand_plate", 2.0)
    fixed = np.where(np.abs(X[:, 0]) < 1e-6)[0]
    endn = np.where(np.abs(X[:, 0] - Lb) < 1e-6)[0]
    fv = distribute(X[endn], [0, 0, -F], [0, 0, 0], X[endn].mean(axis=0))
    steps = [{"case": "end load", "cload": dict(zip(endn, fv)), "grav": (0.0, (0, 0, -1))}]
    (U, S), = solve("hand_plate", X, T, fixed, steps, mat)
    E = mat["e_gpa"] * 1000
    I = b * t ** 3 / 12
    x = Lb / 2
    s_hand = F * (Lb - x) * (t / 2) / I
    mid = np.where((np.abs(X[:, 0] - x) < 0.6) & (np.abs(X[:, 2] - t) < 1e-6) & (np.abs(X[:, 1] - b / 2) < 6))[0]
    s_fea = float(np.abs(S[mid, 0]).mean())
    d_hand = F * Lb ** 3 / (3 * E * I)
    d_fea = float(-U[endn, 2].mean())
    return {
        "_label": "Calculated: a cantilever plate (beam theory: stress = M c / I at mid length, tip deflection = "
                  "F L^3 / 3 E I) against the same harness",
        "plate_mm": [Lb, b, t], "force_n": F, "material": "5052-H32",
        "stress_mid_hand_mpa": round(s_hand, 2), "stress_mid_fea_mpa": round(s_fea, 2),
        "stress_error": round(s_fea / s_hand - 1, 3),
        "tip_deflection_hand_mm": round(d_hand, 3), "tip_deflection_fea_mm": round(d_fea, 3),
        "deflection_error": round(d_fea / d_hand - 1, 3),
        "ok": bool(abs(s_fea / s_hand - 1) <= 0.15 and abs(d_fea / d_hand - 1) <= 0.15),
    }


def convergence(doc, L, part="bogie", sizes=(4.0, 3.0, 2.0), prev=None):
    only = None
    if prev and part in prev.get("parts", {}):
        pc = prev["parts"][part]["cases"]
        only = sorted(pc, key=lambda k: -pc[k]["vm_away_mpa"])[:2]
    rows = []
    for s in sizes:
        r = run_part(part, doc, L, size=s, only=only, picture=False, tag=f"conv_{part}_{s}")
        rows.append({"size_mm": s, "nodes": r["mesh"]["nodes"], "vm_away_max_mpa": r["vm_away_max_mpa"],
                     "vm_peak_max_mpa": r["vm_peak_max_mpa"], "u_max_mm": r["u_max_mm"]})
    a, b = rows[-2], rows[-1]
    ch_s = abs(a["vm_away_max_mpa"] / b["vm_away_max_mpa"] - 1)
    ch_u = abs(a["u_max_mm"] / b["u_max_mm"] - 1)
    return {"_label": "Calculated: the same part and worst cases at three element sizes",
            "part": part, "cases": only, "rows": rows,
            "change_last_step_stress": round(ch_s, 3), "change_last_step_deflection": round(ch_u, 3),
            "ok": bool(ch_s <= 0.10 and ch_u <= 0.05)}


# D-036: each running gap of the pose sweep and the arms whose 3 g deflection can close it (the actuator and the
# damper ride on the arms they are pinned to, so the arms they ride on count too)
ARM_GAPS = {
    "middle_motor_to_rocker": ("rocker", "bogie"), "rocker_to_body": ("rocker",),
    "actuator_to_rear_head": ("rocker",), "rocker_tube_to_front_arm": ("rocker", "front_arm"),
    "front_arm_tube_to_rocker": ("front_arm", "rocker"), "rocker_to_bogie": ("rocker", "bogie"),
    "middle_motor_to_front_arm": ("front_arm", "bogie"), "front_arm_to_body": ("front_arm",),
    "front_arm_tube_to_bogie": ("front_arm", "bogie"), "bogie_tube_to_front_arm": ("bogie", "front_arm"),
    "bogie_to_body": ("bogie",), "actuator_to_bogie": ("bogie", "rocker", "front_arm"),
    "damper_to_bogie": ("bogie", "front_arm"), "middle_motor_to_actuator": ("bogie", "rocker", "front_arm"),
    "steer R": ("rocker",), "steer F": ("bogie",),
}
CHECKS = HERE / "out" / "rover2_checks.json"


LOCAL_R = (10.0, "Assumption: an arm's local deflection at a gap = the largest 3 g deflection (envelope of all "
                  "cases) of its nodes within 10 mm of its node nearest each of the gap's two closest points")


def local_u(env, pts):
    from scipy.spatial import cKDTree
    X, u = env
    tr = cKDTree(X)
    out = 0.0
    for q in pts:
        _d, i = tr.query(q)
        out = max(out, float(u[tr.query_ball_point(X[i], LOCAL_R[0])].max()))
    return out


# CP-P2 run 3: how far each gap closes on top of the bending: every hub's bearing play lets the arm tilt, and the tube
# bends under the arms. The hubs: rest centre (x, y, z) and the arms carried through each one.
CARRIED = {"rocker": ("rocker",), "front_arm": ("front_arm",), "bogie": ("front_arm", "bogie")}
STEER_LEVER = (150.0, "Design: a steered wheel's far edge from its kingpin bearings, for their play")


def play_tilts(pv):
    """-> {hub: (centre, tilt mrad)} from sim/out/rover2_pivot.json: 2 x half the radial play over the bearing centres."""
    play, b = pv["rules"]["pivot_play_mm"]["value"], pv["bearing_spacing_mm"]
    y = pv["hub_centres_y_mm"]
    bolt = pv["rules"]["bogie_spacing_mm"]["value"]
    return {"rocker": ((0.0, y["rocker"], 195.0), play / b * 1000), "front_arm": ((0.0, y["front_arm"], 195.0), play / b * 1000),
            "bogie": ((120.0, y["bogie"], 145.0), play / bolt * 1000),
            "kingpin": (None, play / pv["rules"]["kingpin_spacing_mm"]["value"] * 1000),
            "tube": ((0.0, 96.0, 195.0), max(v["tube_tilt_mrad"] for v in pv["tube_and_clamp"].values()))}


def play_at(who, pts, tilts, steer):
    """The most a gap can close by play and tube tilt (mm), every arm in it at its worst together, direction ignored.
    The tube counts once a gap: both arms ride on the same tube."""
    if steer:
        return tilts["kingpin"][1] * STEER_LEVER[0] / 1000.0
    out, lever = 0.0, 0.0
    for w in who:
        for q in pts[w]:
            lever = max(lever, float(np.linalg.norm(np.subtract(q, tilts["tube"][0]))))
        out += max(sum(tilts[h][1] / 1000.0 * float(np.linalg.norm(np.subtract(q, tilts[h][0]))) for h in CARRIED[w])
                   for q in pts[w])
    return out + tilts["tube"][1] / 1000.0 * lever


def arm_clearance(parts, chk):
    """Gap left = sweep gap - the 3 g deflections of the arms moving in it, >= the D-036 rule. With the arm's node
    envelope (WORK/<arm>_env.npz) and the sweep's closest points, every pose near the minimum is judged with the
    deflection at the gap itself; otherwise (and for the steering gaps) each arm's peak deflection anywhere."""
    gaps = dict(chk["sweep"]["min_gaps_mm"])
    gaps.update({f"steer {k}": v for k, v in chk["steer_sweep_min_gap_mm"].items()})
    gp = chk["sweep"].get("gap_points", {})
    envs = {}
    for w in ("rocker", "front_arm", "bogie"):
        fp = WORK / f"{w}_env.npz"
        if fp.exists():
            z = np.load(fp)
            envs[w] = (z["X"], z["u"])
    rule = MESH["clear_after_defl_mm"][0]
    fp = ROOT / "sim" / "out" / "rover2_pivot.json"
    tilts = play_tilts(json.loads(fp.read_text(encoding="utf-8"))) if fp.exists() else None
    rows, arms = [], {}
    for k, who in ARM_GAPS.items():
        if k not in gaps or not all(w in parts for w in who):
            continue
        peak = gaps[k] - sum(parts[w]["u_max_mm"] for w in who)
        left, how, at = peak, "peak deflection", None
        with_play = None
        if tilts and k.startswith("steer"):
            with_play = peak - play_at(who, None, tilts, True)
        if gp.get(k) and all(w in envs for w in who):
            left = 1e9
            for r in gp[k]:
                us = {w: local_u(envs[w], r["rest_pts_mm"][w]) for w in who}
                lv = r["gap_mm"] - sum(us.values())
                if tilts:
                    wp = lv - play_at(who, r["rest_pts_mm"], tilts, False)
                    with_play = wp if with_play is None else min(with_play, wp)
                if lv < left:
                    left, at = lv, {"pose_deg": r["pose_deg"], "gap_mm": r["gap_mm"],
                                    "local_u_mm": {w: round(v, 3) for w, v in us.items()}}
            how = "local deflection"
        rows.append({"gap": k, "sweep_min_mm": gaps[k], "arms": list(who), "left_mm": round(left, 2),
                     "left_peak_method_mm": round(peak, 2), "method": how,
                     "left_with_play_mm": None if with_play is None else round(with_play, 2), "governing_pose": at})
        for w in who:
            a = arms.setdefault(w, {"min_left_mm": 1e9, "governing": None})
            if left < a["min_left_mm"]:
                a["min_left_mm"], a["governing"] = round(left, 2), k
            if with_play is not None and with_play < a.get("min_with_play_mm", 1e9):
                a["min_with_play_mm"], a["governing_with_play"] = round(with_play, 2), k
    for a in arms.values():
        a["ok"] = a["min_left_mm"] >= rule
        a["ok_with_play"] = a.get("min_with_play_mm", a["min_left_mm"]) >= rule
    return {"rule_mm": rule, "source": MESH["clear_after_defl_mm"][1], "rows": rows, "arms": arms,
            "local_rule": LOCAL_R[1],
            "play": {"tilts_mrad": {k: round(v[1], 2) for k, v in (tilts or {}).items()}, "steer_lever_mm": list(STEER_LEVER),
                     "_label": "Calculated from the bearing play (Assumption, 20 um a bearing, rover2_pivot.json): all hubs "
                               "in a gap tilted to their stops the worst way at once, the tube bent by its worst case"},
            "_label": "Calculated: sweep gaps (rover2_checks.json) less the FEA 3 g deflections of the arms in each "
                      "gap, taken as closing it fully (direction ignored, every case's worst together)"}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--parts", default="")
    ap.add_argument("--hand", action="store_true")
    ap.add_argument("--converge", action="store_true")
    a = ap.parse_args(argv)
    import FreeCAD as App
    L = json.loads(LOADS.read_text(encoding="utf-8"))
    prev = json.loads(RESULT.read_text(encoding="utf-8")) if RESULT.exists() else {}
    res = dict(prev)
    res.setdefault("parts", {})
    res["rule"] = {k: L["rule"][k] for k in ("g_factor", "safety_factor", "max_deflection_mm")}
    res["mesh_inputs"] = {k: {"value": v[0], "source": v[1]} for k, v in MESH.items()}
    res["_note"] = ("Calculated (CalculiX 2.22, gmsh 4.15, 10-node tetrahedra, linear elastic) under the CP-M1 3 g "
                    "load cases (sim/out/rover2_loads.json). Supports rigid on their holes and touching faces; loads "
                    "spread as rigid joints. Stress judged away from those patches; the peak at them is listed too.")
    only_aux = a.hand or a.converge
    doc = App.openDocument(str(FCSTD))
    if a.hand:
        res["hand_check"] = hand_check(L)
        print("hand", res["hand_check"])
    if a.converge:
        res["convergence"] = convergence(doc, L, prev=prev)
        print("converge", res["convergence"])
    if not only_aux:
        names = [n for n in a.parts.split(",") if n] or list(PARTS)
        for n in names:
            print("part", n, flush=True)
            r = run_part(n, doc, L)
            res["parts"][n] = r
            print(f"  {n}: vm {r['vm_away_max_mpa']} / {r['allowable_mpa']} MPa (peak {r['vm_peak_max_mpa']}), "
                  f"u {r['u_max_mm']} mm, low-stress {r['low_stress_volume_share']}, {r['run_s']} s, "
                  f"{r['mesh']['nodes']} nodes, worst '{r['worst_case']}'", flush=True)
            RESULT.write_text(json.dumps(res, indent=1), encoding="utf-8")
    parts = res.get("parts", {})
    if CHECKS.exists():
        res["arm_clearance"] = arm_clearance(parts, json.loads(CHECKS.read_text(encoding="utf-8")))
        for n, r in res["arm_clearance"]["arms"].items():
            if n in parts:
                parts[n]["ok"] = bool(parts[n].get("stress_ok", False) and r["ok"])
        print("arm clearance", json.dumps({n: (r["min_left_mm"], r["governing"]) for n, r in
                                           res["arm_clearance"]["arms"].items()}), flush=True)
    res["all_ok"] = bool(parts and all(p["ok"] for p in parts.values())
                         and res.get("hand_check", {}).get("ok", False) and res.get("convergence", {}).get("ok", False))
    RESULT.write_text(json.dumps(res, indent=1), encoding="utf-8")
    App.closeDocument(doc.Name)
    return 0


if __name__ == "__main__":
    sys.exit(main())
