"""Shared geometry for the rover's steel parts (plain Python, no FreeCAD), so the 3D CAD (build_rover.py) and the
steel-shop quote pack always use the same holes, slots and bend lines.

Two-deck body (D-022): bottom plate with front and rear bumper flanges, flat top deck, 4 identical L-brackets for the
motors, joined by M3 hex bolts, nuts and M3 brass standoffs.

Frame: x forward, y left, z up, origin at the body centre on the ground.
Faces:
    plate               bottom plate flat (x, y)
    flange_F, flange_R  bumper flanges (y, z)
    deck                top deck (x, y)
    upright, foot       motor bracket, local coordinates: u along the bracket width (global x offset from the
                        bracket centre), z height (upright), w distance inward from the upright's outer face (foot)
Each feature: {"face", "kind": circle | rect | slot, centre on that face, size, "what"}.
"""
import json
import math
from pathlib import Path

SPEC = json.loads((Path(__file__).resolve().parent / "rover.json").read_text(encoding="utf-8"))
M3 = 3.2
CABLE_HOLE_D = 24.0


def geometry(spec=SPEC) -> dict:
    s, b, td, d, mm = spec["sheet"], spec["body"], spec["two_deck"], spec["drive"], spec["motor_mount"]
    t, ri = s["thickness_mm"], s["inner_bend_radius_mm"]
    ro = ri + t
    hx, hy = b["length_mm"] / 2, b["outer_width_mm"] / 2
    z0 = s["ground_clearance_mm"]                        # bottom plate underside
    zp = z0 + t                                          # bottom plate top
    br = td["bracket"]
    y_up_out = spec["frame"]["track_mm"] / 2 - d["wheel_width_mm"] / 2 - mm["hub_gap_mm"]
    return {
        "t": t, "ri": ri, "ro": ro, "hx": hx, "hy": hy, "z0": z0, "zp": zp,
        "xf": hx - ro,                                   # plate flat ends at the flange bend tangent
        "zb": z0 + ro,                                   # flange flat starts here
        "flange_top": z0 + td["bumper_flange_height_mm"],
        "zd": zp + td["column_length_mm"],               # deck underside
        "pitch": spec["pack_interface"]["pitch_mm"],
        "axle_z": d["wheel_diameter_mm"] / 2, "axle_x": mm["axle_x_mm"],
        "br_w": br["width_mm"], "br_foot": br["foot_mm"], "br_up": br["upright_mm"],
        "y_up_out": y_up_out, "y_up_in": y_up_out - t,
        "up_flat_z0": zp + ro,                           # upright flat starts above the bracket bend
        "up_top": zp + br["upright_mm"],
        "foot_flat_w0": ro,                              # foot flat starts this far in from the upright's outer face
    }


def plate_features(spec=SPEC) -> list[dict]:
    g, td = geometry(spec), spec["two_deck"]
    f = []
    grid = {(g["pitch"] * kx, g["pitch"] * ky) for kx in range(-4, 5) for ky in range(-3, 4)}
    for x, y in sorted(grid):
        f.append({"face": "plate", "kind": "circle", "x": x, "y": y, "d": M3, "what": "grid M3"})
    for x, y in td["columns_xy"]:
        if (x, y) not in grid:
            f.append({"face": "plate", "kind": "circle", "x": float(x), "y": float(y), "d": M3,
                      "what": "column M3"})
    br = td["bracket"]
    for cx in (g["axle_x"], -g["axle_x"]):
        for sy in (1, -1):
            for du in (-br["foot_bolt_dx_mm"], br["foot_bolt_dx_mm"]):
                f.append({"face": "plate", "kind": "circle", "x": cx + du,
                          "y": sy * (g["y_up_out"] - br["foot_bolt_w_mm"]), "d": M3, "what": "motor bracket M3"})
    for face in ("flange_F", "flange_R"):
        for k in range(-3, 4):
            y = g["pitch"] * k
            for z in (28.0, 46.0):
                if face == "flange_R" and abs(abs(y) - 40.0) < 1:     # the two switches (D-025)
                    continue
                f.append({"face": face, "kind": "circle", "y": y, "z": z, "d": M3, "what": "pack grid M3"})
    f.append({"face": "flange_R", "kind": "rect", "y": -40.0, "z": 37.0, "w": 19.0, "h": 13.0, "what": "motor switch"})
    f.append({"face": "flange_R", "kind": "rect", "y": 40.0, "z": 37.0, "w": 19.0, "h": 13.0,
              "what": "control switch"})                                     # D-025: second pack
    imu = spec.get("imu_mount")
    if imu:                                  # CP-P5: first IMU hole is a grid hole, the second a slot along x
        x0, x1 = imu["holes_x_mm"]
        assert (x0, imu["holes_y_mm"]) in grid, "first IMU hole must be a plate grid hole"
        f.append({"face": "plate", "kind": "rect", "x": x1, "y": imu["holes_y_mm"], "w": imu["slot_mm"][0],
                  "h": imu["slot_mm"][1], "what": "IMU M3 slot"})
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
    return f


def bracket_features(spec=SPEC) -> list[dict]:
    g, mm, br = geometry(spec), spec["motor_mount"], spec["two_deck"]["bracket"]
    f = [{"face": "upright", "kind": "circle", "u": 0.0, "z": g["axle_z"],
          "d": mm["output_boss_diameter_mm"] + 2.0, "what": "motor boss"}]
    for du in (-mm["face_hole_spacing_mm"] / 2, mm["face_hole_spacing_mm"] / 2):
        f.append({"face": "upright", "kind": "slot", "u": du, "z": g["axle_z"],
                  "len": M3 + mm["screw_slot_extra_mm"], "h": M3, "what": "motor screw M3 slot"})
    for du in (-br["foot_bolt_dx_mm"], br["foot_bolt_dx_mm"]):
        f.append({"face": "foot", "kind": "circle", "u": du, "w": br["foot_bolt_w_mm"], "d": M3,
                  "what": "foot M3"})
    return f


def half_extent(feat) -> tuple[float, float]:
    """Half size along the face's first and second axis."""
    if feat["kind"] == "circle":
        return feat["d"] / 2, feat["d"] / 2
    if feat["kind"] == "slot":
        return feat["len"] / 2, feat["h"] / 2
    return feat["w"] / 2, feat["h"] / 2


def edge_to_bend(feat, spec=SPEC) -> float:
    """Distance from the feature's edge to the nearest bend tangent line on its part (mm)."""
    g = geometry(spec)
    a, b = half_extent(feat)
    face = feat["face"]
    if face == "plate":
        return g["xf"] - (abs(feat["x"]) + a)
    if face.startswith("flange"):
        return feat["z"] - b - g["zb"]
    if face == "upright":
        return feat["z"] - b - g["up_flat_z0"]
    if face == "foot":
        return feat["w"] - b - g["foot_flat_w0"]
    return math.inf


def edge_to_free_edge(feat, spec=SPEC) -> float:
    """Distance from the feature's edge to the part's nearest cut edge (mm)."""
    g = geometry(spec)
    a, b = half_extent(feat)
    face = feat["face"]
    if face == "plate":
        return g["hy"] - (abs(feat["y"]) + b)
    if face == "deck":
        return min(g["hx"] - (abs(feat["x"]) + a), g["hy"] - (abs(feat["y"]) + b))
    if face.startswith("flange"):
        return min(g["flange_top"] - (feat["z"] + b), g["hy"] - (abs(feat["y"]) + a))
    if face == "upright":
        return min(g["up_top"] - (feat["z"] + b), g["br_w"] / 2 - (abs(feat["u"]) + a))
    if face == "foot":
        return min(g["br_foot"] - (feat["w"] + b), g["br_w"] / 2 - (abs(feat["u"]) + a))
    return math.inf
