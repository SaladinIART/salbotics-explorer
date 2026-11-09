"""Shared geometry for the rover's steel parts (plain Python, no FreeCAD), so the 3D CAD (build_rover.py) and the
steel-shop quote pack (quote_pack.py) always use the same holes, slots and bend lines.

Frame: x forward, y left, z up, origin at the body centre on the ground (same as build_rover.py).
Faces of the tray: floor (x, y), side_L / side_R (x, z), front / rear (y, z), lip_L / lip_R (x, y).
Each feature: {"face", "kind": circle | rect | slot, centre coordinates on that face, size}.
"""
import json
import math
from pathlib import Path

SPEC = json.loads((Path(__file__).resolve().parent / "rover.json").read_text(encoding="utf-8"))
M3 = 3.2
LIP_BOLT_Y = 70.0          # deck-to-lip bolt line, 6.4 mm from the lip bend
DECK_BOLT_X = (-80.0, -40.0, 0.0, 40.0, 80.0)
CABLE_HOLE_D = 24.0


def geometry(spec=SPEC) -> dict:
    s, b = spec["sheet"], spec["body"]
    t, ri = s["thickness_mm"], s["inner_bend_radius_mm"]
    ro = ri + t
    hx, hy = b["length_mm"] / 2, b["outer_width_mm"] / 2
    z0 = s["ground_clearance_mm"]
    ztop = z0 + b["wall_height_mm"]
    xf, yf = hx - ro, hy - ro
    return {"t": t, "ri": ri, "ro": ro, "hx": hx, "hy": hy, "z0": z0, "ztop": ztop, "xf": xf, "yf": yf,
            "zb": z0 + ro, "zl": ztop - ro, "ye": yf - s["corner_gap_mm"], "lip": s["lip_flange_mm"],
            "lip_inner_y": yf - (s["lip_flange_mm"] - ro), "pitch": spec["pack_interface"]["pitch_mm"],
            "axle_z": spec["drive"]["wheel_diameter_mm"] / 2, "axle_x": spec["motor_mount"]["axle_x_mm"]}


def tray_features(spec=SPEC) -> list[dict]:
    g, mm = geometry(spec), spec["motor_mount"]
    f = []
    for side in ("side_L", "side_R"):
        for sx in (1, -1):
            x = sx * g["axle_x"]
            f.append({"face": side, "kind": "circle", "x": x, "z": g["axle_z"],
                      "d": mm["output_boss_diameter_mm"] + 2.0, "what": "motor boss"})
            for dx in (-mm["face_hole_spacing_mm"] / 2, mm["face_hole_spacing_mm"] / 2):
                # Short slot along x, so motors with screw spacing 17 +/- 2.8 mm all fit (CP-4: spacing not
                # confirmed from a datasheet)
                f.append({"face": side, "kind": "slot", "x": x + dx, "z": g["axle_z"],
                          "len": M3 + mm["screw_slot_extra_mm"], "h": M3, "what": "motor screw M3 slot"})
        f.append({"face": side, "kind": "slot", "x": 0.0, "z": 40.0, "len": 100.0, "h": 22.0,
                  "what": "wire window"})
    for end in ("front", "rear"):
        for k in range(-3, 4):
            y = g["pitch"] * k
            for z in (30.0, 50.0):
                if end == "rear" and abs(y + 40.0) < 1:
                    continue
                f.append({"face": end, "kind": "circle", "y": y, "z": z, "d": M3, "what": "pack grid M3"})
    f.append({"face": "rear", "kind": "rect", "y": -40.0, "z": 40.0, "w": 19.0, "h": 13.0, "what": "power switch"})
    for kx in range(-2, 3):
        for ky in range(-3, 4):
            f.append({"face": "floor", "kind": "circle", "x": g["pitch"] * kx, "y": g["pitch"] * ky, "d": M3,
                      "what": "electronics grid M3"})
    for sx in (1, -1):
        f.append({"face": "floor", "kind": "rect", "x": sx * 50.0, "y": 0.0, "w": 12.0, "h": 60.0,
                  "what": "motor wire slot"})
    for lip, sy in (("lip_L", 1), ("lip_R", -1)):
        for x in DECK_BOLT_X:
            f.append({"face": lip, "kind": "circle", "x": x, "y": sy * LIP_BOLT_Y, "d": M3, "what": "deck bolt M3"})
    return f


def deck_features(spec=SPEC) -> list[dict]:
    g = geometry(spec)
    f = [{"face": "deck", "kind": "circle", "x": 0.0, "y": 0.0, "d": CABLE_HOLE_D, "what": "cable hole"}]
    for kx in range(-5, 6):
        for ky in range(-3, 4):
            x, y = g["pitch"] * kx, g["pitch"] * ky
            if math.hypot(x, y) < 15.0:
                continue
            f.append({"face": "deck", "kind": "circle", "x": x, "y": y, "d": M3, "what": "pack grid M3"})
    for sy in (1, -1):
        for x in DECK_BOLT_X:
            f.append({"face": "deck", "kind": "circle", "x": x, "y": sy * LIP_BOLT_Y, "d": M3, "what": "deck bolt M3"})
    return f


def half_extent(feat) -> tuple[float, float]:
    """Half size along the face's first and second axis."""
    if feat["kind"] == "circle":
        return feat["d"] / 2, feat["d"] / 2
    if feat["kind"] == "slot":
        return feat["len"] / 2, feat["h"] / 2
    return feat["w"] / 2, feat["h"] / 2


def edge_to_bend(feat, spec=SPEC) -> float:
    """Distance from the feature's edge to the nearest bend tangent line on its face (mm)."""
    g = geometry(spec)
    a, b = half_extent(feat)
    face = feat["face"]
    if face.startswith("side"):
        return min(feat["z"] - b - g["zb"], g["zl"] - (feat["z"] + b))
    if face in ("front", "rear"):
        return feat["z"] - b - g["zb"]
    if face == "floor":
        return min(g["xf"] - (abs(feat["x"]) + a), g["yf"] - (abs(feat["y"]) + b))
    if face.startswith("lip"):
        return g["yf"] - (abs(feat["y"]) + b)
    return math.inf
