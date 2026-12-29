"""Rover 2A main CAD (CP-R6, D-027 / D-028; CP-M2, D-033): the 2 mm 5052 aluminium body, the aluminium rockers and bogies on ball
bearings, the differential bar over the deck and the 4 steered corners (the 2 middle wheels on the same parts, locked).

    "C:/Tools/FreeCAD 1.1/bin/python.exe" cad/rover/build_rover2.py
Reads sim/out/rover2_check.json (CP-R1 layout, re-run with D-028). Writes cad/rover/out/:
    rover2.FCStd / rover2.step       the rover at rest (left and right), every part named
    rover2_checks.json               inputs with labels, clash sweeps (rocker, bogie, steering), clearances, masses,
                                     centre of mass, flat-pattern rules
    quote2/*.dxf                     flat patterns (layer CUT = laser or waterjet, layer BEND = bend lines)

Frame: X forward, Y left, Z up; origin on the ground under the rocker pivots. Concept CAD: bends are modelled square
(the flat patterns use the bend allowance); bolts, nuts and washers are not drawn (their holes are, and their mass is
CP-R1's fastener allowance). Bought-part sizes (motor, wheel, servo, bearings, rod ends) are Assumptions from the
listings in rover2_bom.csv: measure them before cutting metal.

Each side is one rocker (rear corner on its end, the bogie pivot on its front arm, a horn up to the differential link)
and one bogie (middle and front corners). A corner is a bent head on the arm (2 flanged bearings) and a bent knuckle
on a vertical 8 mm kingpin through the tyre's centre (no scrub) that carries the motor and wheel; on the steered
corners an MG996R above the head turns the kingpin; the middle corners use the same head and knuckle locked by 2 M3
bolts. The differential bar turns about a vertical bolt on the deck; links run from the rocker horns to its ends, so
the body sits at the average of the two rockers' angles.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import FreeCAD as App
import Part

import bought_parts as BP  # noqa: E402  (same folder)
import electronics_layout as ELY
import fasteners as FS  # noqa: E402  (same folder)
import flats_e5 as FE  # noqa: E402  (same folder)

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / "out"
QOUT = OUT / "quote2"
sys.path.insert(0, str(HERE))
import quote_pack as QP  # noqa: E402

V = App.Vector
CHK = json.loads((ROOT / "sim" / "out" / "rover2_check.json").read_text(encoding="utf-8"))
GEO = CHK["geometry"]
SA = {k: v["value"] for k, v in CHK["assumptions"].items()}
CON = json.loads((ROOT / "sim" / "out" / "rover2_contact.json").read_text(encoding="utf-8"))
CA = {k: v["value"] for k, v in CON["assumptions"].items()}

# ---------------------------------------------------------------- inputs (every number labelled)
_DECK_T = 1.5                                                 # CP-M11 (D-037): the deck sheet, see "deck_t_mm"
# CP-V2b (D-041): the lasers' height, view and range set their upward tilt: the bottom edge of the view may reach the
# floor only beyond the range (measured along that edge, as the sensor reads it), at rest on flat ground; + 1 deg for
# build and tyre error (Design), rounded up to the next whole degree
_TOF_Z, _TOF_FOV, _TOF_RANGE, _TOF_SPARE = 220.0, 25.0, 1200.0, 1.0
_TOF_TILT = float(math.ceil(_TOF_FOV / 2 - math.degrees(math.asin(_TOF_Z / _TOF_RANGE)) + _TOF_SPARE))
IN = {
    "wheel_d_mm": (GEO["wheel_d_mm"], "Calculated (CP-R1 layout)"),
    "wheel_w_mm": (SA["tyre_width_mm"], "Assumption (CP-R1): 130 mm crawler tyre about 50 mm wide"),
    "rear_to_middle_mm": (GEO["rear_to_middle_mm"], "Calculated (CP-R1 layout)"),
    "middle_to_front_mm": (GEO["middle_to_front_mm"], "Calculated (CP-R1 layout)"),
    "bogie_pivot_z_mm": (GEO["bogie_pivot_z_mm"], "Calculated (CP-R1 layout)"),
    "tray_floor_z_mm": (GEO["tray_floor_z_mm"], "Calculated (CP-R1 layout)"),
    "rocker_pivot_above_floor_mm": (CA["pivot_above_floor_mm"], "Design (CP-R1 / CP-R2)"),
    "track_mm": (SA["track_mm"], "Owner (D-039, full rule 2026-11-30): 500 mm (484 in D-029)"),
    "body_len_frac": (SA["body_len_frac"], "Design (CP-R1): body 75 % of the axle length, centred"),
    "body_w_mm": (SA["body_width_mm"], "Design (CP-R1)"),
    "body_h_mm": (SA["body_height_mm"], "Design (CP-R1)"),
    "body_t_mm": (SA["body_t_mm"], "Owner (D-033, CP-M2): 2 mm 5052-H32 aluminium body: tray, hatch and wall "
                                   "doublers (was 1.5 mm mild steel, D-028); the deck is 1.5 mm since CP-M11"),
    "deck_t_mm": (_DECK_T, "Owner (D-037, CP-M11): 1.5 mm 5052-H32 deck; the tray, hatch and wall doublers stay 2 mm"),
    "alu_t_mm": (SA["link_t_mm"], "Owner (D-027): 4 mm aluminium rockers and bogies"),
    "steel_density": (SA["steel_density"], "Supplier-published: 7.85 g/cm3"),
    "alu_density": (SA["alu_density"], "Supplier-published: 2.70 g/cm3"),
    "body_bend_r_mm": (2.0, "Assumption: 2 mm 5052-H32 bends at an inner radius of 1 x thickness (as the 4 mm "
                            "parts; the shop confirms)"),
    "body_k": (0.40, "Assumption: K factor for air-bent 5052 at r = t (as the 4 mm parts)"),
    "alu_bend_r_mm": (4.0, "Assumption: 5052-H32 aluminium bends at an inner radius of 1 x thickness; 6061-T6 must not "
                            "be bent: bent parts are 5052, flat parts may be either"),
    "alu_k": (0.40, "Assumption: K factor for air-bent 4 mm 5052"),
    "hole_to_bend_rule": ("2 t + r", "Design (rover.json rule): hole edge at least 2 x thickness + bend radius from the "
                                      "bend tangent"),
    "hole_to_edge_rule": ("1 t cut, 2 t body", "Design: hole edge at least 1 x thickness from a free edge on cut "
                                               "plates, 2 x on the thin bent body sheet (rover.json)"),
    "motor": ({"d": 36.8, "len": 24.0 + 30.7 + 15.4, "gear_d": 36.8, "gear_len": 24.0, "can_d": 34.0, "can_len": 30.7,
               "enc_d": 34.8, "enc_len": 15.4, "shaft_offset": 7.0, "shaft_d": 6.0, "shaft_flat": 5.4, "shaft_len": 22.0,
               "boss_d": 12.0, "boss_h": 6.0, "face_holes": 6, "face_circle_d": 31.0, "hole_depth": 3.0,
               "mass_g": SA["motor_g"]},
              "Supplier-published: Pololu 37D with 64 CPR encoder dimension drawing (2019-08-09): gearbox 36.8 dia x "
              "24.0 (50:1, 70:1), can 34.0 x 30.7, encoder cap 34.8 x 15.4, 12 mm boss 6.0 proud, 6 mm D-shaft (5.4 "
              "flat) 22.0 from the face, output 7.0 off the gearbox axis, 6 x M3 3.0 deep on a 31.0 circle; mass "
              "Assumption (CP-R1)"),
    "wheel_mass_g": (SA["wheel_g"], "Assumption (CP-R1)"),
    "hub_len_mm": (30.0, "Assumption: 6 mm D to 12 mm hex hub adapter, motor face to wheel centre"),
    "hub": ({"collar_d": 14.0, "hex_af": 12.0, "boss_gap": 0.5},
            "Assumption: 6 mm D-bore to 12 mm hex adapter, 14 mm set-screw collar, 0.5 mm off the motor's boss"),
    "wheel_shape": ({"d": GEO["wheel_d_mm"], "w": SA["tyre_width_mm"], "shoulder_r": 10.0, "grooves": 24,
                     "groove_w": 4.0, "groove_d": 3.0, "dish_d": 52.0, "dish_depth": 12.0, "hex_af": 12.0},
                    "Assumption: 130 mm crawler tyre on a 1.9 in rim, 12 mm hex socket; tread drawn as 24 shallow "
                    "grooves (the real lug pattern is the seller's)"),
    "servo": ({"l": 40.7, "w": 19.7, "h": 42.9, "ear_l": 54.0, "ear_t": 2.5, "ear_from_spline_face": 9.0,
               "case_from_spline_face": 6.0, "spline_d": 5.8, "spline_h": 4.0, "boss_d": 13.0,
               "spline_off": 10.35, "ear_hole_pitch": 49.5, "ear_hole_dy": 10.0, "ear_hole_d": 4.5,
               "mass_g": SA["servo_g"]},
              "Supplier-published (retail listings): MG996R 40.7 x 19.7 x 42.9 mm incl. the spline, ears 54 mm, 55 g; "
              "Assumption (no maker's drawing found): spline 5.8 x 4, boss 13 dia, case 6 mm above the spline face, "
              "ear holes 49.5 x 10 mm, spline 10.35 mm off the case centre: measure before cutting the servo plate"),
    "bearing": ({"d": 8.0, "D": 22.0, "B": 7.0, "ir_od": 12.1, "mass_g": 12.0, "c0_n": 1370.0},
                "Supplier-published: 608 ball bearing 8 x 22 x 7, static rating 1.37 kN (catalogue value; check the maker's "
                "sheet); Assumption: 12 g, inner ring OD 12.1: measure. Owner (D-039, full rule 2026-11-30): two a kingpin"),
    "pivot_bearing": ({"d": 25.0, "D": 42.0, "B": 9.0, "ir_od": 30.5, "or_id": 37.0, "mass_g": 45.0, "c0_n": 4600.0},
                      "Supplier-published: 61905 ball bearing 25 x 42 x 9, static rating 4.3 to 4.6 kN (distributor "
                      "listings); Owner (D-043): bought only from a maker whose own sheet gives C0 >= 4.6 kN (check "
                      "that sheet before buying); Assumption: 45 g, ring lands (inner ring OD "
                      "30.5, outer ring ID 37): measure. Owner (D-039, full rule 2026-11-30): two a hub on the 25 mm "
                      "hollow shaft, centres 9 mm apart"),
    "bogie_bearing": ({"d": 12.0, "D": 32.0, "B": 10.0, "ir_od": 18.3, "or_id": 27.0, "mass_g": 37.0, "c0_n": 3100.0},
                      "Supplier-published: 6201-2Z ball bearing 12 x 32 x 10, static rating 3.1 kN (SKF, Schaeffler); "
                      "Assumption: 37 g, ring lands (inner ring OD 18.3, outer ring ID 27): measure. Owner (D-039, full "
                      "rule 2026-11-30): two a bogie pivot, centres 10 mm apart"),
    "pivot_gaps": ({"wall": 2.0, "hub": 1.0, "clip": 1.0, "front_mid": 1.0, "rear_ring": 10.0, "front_ring": 10.0},
                   "Owner (D-039, reopened 2026-11-30): wall to rear hub 2 mm, hub to hub 1 mm, set by the inner-ring "
                   "spacers; hubs 18 mm (10 mm ring, arm, 4 mm doubler; full rule 2026-11-30); Design: 1 mm spacer under the circlip; "
                   "Owner (2026-12-01): 1 mm between the front hub's two bearings (inner rings)"),
    "pivot_shaft": ({"od": 25.0, "wall": 2.0, "circlip_d2": 23.9, "circlip_s": 1.2, "circlip_od": 32.0},
                    "Design (D-039): 25 x 2 mm 6061-T6 tube (21 mm bore for the cables), clamped in the body block, "
                    "both arms turn on it; Supplier-published: DIN 471 25 x 1.2 circlip, groove 23.9; Assumption: the "
                    "circlip's lugs drawn as a 32 mm ring"),
    "rod_end": ({"ball_d": 5.8, "shoulder_d": 4.0, "cup_d": 10.0, "cup_t": 6.0, "mass_g": 4.0},
                "Assumption: M3 RC ball link: 5.8 mm ball stud with a shoulder, plastic cup 10 dia x 6 on an M3 rod"),
    "diff_stop_deg": (CA["diff_stop_deg"], "Design (CP-R2): each rocker +/-20 deg relative to the body"),
    "bogie_stop_deg": (CA["bogie_stop_deg"], "Design (CP-R1 / CP-R2): bogie +/-55 deg relative to the rocker"),
    "steer_lock_deg": (60.0, "Owner (D-028): +/-60 deg, turn on the spot"),
    "clear_min_mm": (3.0, "Design: at least 3 mm between parts that move against each other"),
    "electronics": ({"drive_board": (170, 110, 17, 80.0), "brain": (160, 107, 30, SA["brain_g"]),
                     "motor_pack": (123, 77, 25, SA["motor_pack_g"]), "control_pack": (41, 77, 21, SA["control_pack_g"])},
                    "Design (CP-E2): outlines of the KiCad boards (drive 170 x 110, carrier 160 x 107) and the 18650 holders; "
                    "masses CP-R1 Assumptions. Drawn by electronics_layout.py from IN['elec']"),
    "elec": ({
        "drive": {"x": 65.0, "standoff": 8.0, "holes": (160.0, 80.0), "step_hole_centre": (150.0, -100.0)},
        "shelf": {"x": (-15.0, 145.0), "hy": 66.0, "t": 2.0, "standoff": 35.0, "leg_x": (18.0, 138.0), "leg_y": 59.0,
                  "notch": (11.0, 46.0),                        # CP-P1d: corners cut for the cables out of the pivot tubes
                  "windows": [(-45.0, 0.0, 40.0, 70.0), (45.0, 0.0, 40.0, 70.0)]},
        "carrier": {"x": 65.0, "standoff": 10.0, "holes": (140.0, 80.0), "step_hole_centre": (120.0, -100.0),
                    "devkit": {"dx": -2.0, "dy": 0.0, "l": 28.0, "w": 69.0, "h": 13.3},
                    "lm2596": {"dx": 38.0, "dy": 40.0, "l": 43.0, "w": 21.0, "h": 14.0}},
        "mdd3a": {"x": (75.0, 125.0), "z": 205.0, "standoff": 6.0, "l": 41.66, "h": 48.26, "t": 1.6,
                  "holes": (36.58, 43.18), "parts": (38.0, 40.0, 12.0)},
        "bec": {"x": 169.0, "y": -25.0, "size": (26.0, 50.0, 12.0)},
        "tray": {"x": (-165.0, -38.0), "hy": 41.5, "t": 1.5, "wall_h": 26.0, "pin_x": (-150.0, -53.0), "pin_r": 1.5},
        "holder": {"w": 41.0, "l": 77.0, "h": 21.0},
        "bms3s": (56.0, 21.0, 4.0), "bms2s": (45.0, 16.0, 4.0),
        "handle": {"w": 16.0, "t": 4.0, "gap": 6.0, "leg_down": 14.0},
        "hatch": {"opening_x": (-170.0, -33.0), "opening_hy": 50.0, "overlap": 8.0, "t": 2.0, "deck_t": _DECK_T,
                  "screw_x": -101.5, "screw_y": 54.0, "post_y": 20.0},
        "switches": {"motor": (-65.0, 225.0, (16.0, 26.0), 26.0), "control": (65.0, 225.0, (15.0, 21.0), 20.0)},   # CP-E5b: 230 -> 225, 7 mm off the wall top
        # CP-V2b (D-041): IMU on the floor beside the drive board, under the shelf's edge; lasers on the front wall
        "imu": {"x": 38.0, "y": 66.0, "board": (21.0, 16.0, 1.6), "holes_dx": 15.0, "holes_y": -5.5, "standoff": 5.0,
                "chip": (4.0, 4.0, 1.0), "plug": (11.0, 16.0, 4.0)},
        "tof": {"z": _TOF_Z, "fov": _TOF_FOV, "range": _TOF_RANGE, "tilt": _TOF_TILT, "x_mid": 180.0, "x_side": 174.0,
                "y_side": 34.0, "yaw_side": 30.0, "board": (25.0, 10.7, 1.6), "m2_dx": 20.0, "aperture_r": 2.0,
                "margin_deg": 2.0, "window_margin": 1.0, "seat_border": 3.0, "pocket_d": 1.5, "plate_t": 3.0,
                "plate_z": (204.0, 238.0), "plate_hy": 56.0, "screws": [(21.0, 232.0), (-21.0, 232.0)],
                "boss_r": 4.0, "boss_l": 8.0, "insert_r": 2.0, "insert_l": 6.0},
        # CP-N6 (D-048): the four floor sensors outside the end walls. x, y, z, yaw_out and tilt are sim/e6_grid.py's FRONT
        # and REAR (a test keeps them the same); the front pair stands between the lasers' windows
        "grid": {"fov": 45.0, "own_y": 180.0, "board": (13.0, 18.0, 1.6), "seat_t": 3.0, "pocket_d": 1.5, "plate_t": 3.0, "web_d": 5.0,
                 "screw_d": 3.4, "cable_d": 8.0,
                 "hub": {"x": 48.0, "y": -66.0, "board": (31.0, 18.0, 1.6), "holes": (26.0, 13.0), "standoff": 5.0},
                 "front": {"x": 200.0, "y": 20.0, "z": 225.0, "yaw_out": 27.0, "tilt": 30.0, "plate_z": (189.0, 203.0),
                           "plate_hy": 40.0, "hole_z": 196.0, "screw_y": 8.0, "cable_y": 33.0},
                 "rear": {"x": -190.0, "y": 30.0, "z": 195.0, "yaw_out": 25.0, "tilt": 35.0, "plate_z": (173.0, 187.0),
                          "plate_hy": 50.0, "hole_z": 180.0, "screw_y": 12.0, "cable_y": 44.0}},
        # CP-V3a (D-042, E6_SAFETY.md): e-stop on the fixed deck's right strip (the hatch covers y +-58: a 30 mm head
        # clears it by 2 mm, a 40 mm one would stop the hatch lifting off), between the lip bolts at x -148.75 and
        # -87.25; RESET on the rear wall beside the motor switch; K1 and K2 on the floor in the rear right corner
        "estop": {"x": -118.0, "y": -75.0, "head_d": 30.0, "head_h": 32.0, "hole_d": 22.3, "thread_d": 22.0,
                  "ring_d": 32.0, "ring_t": 4.0, "block": (30.0, 30.0, 40.0), "lip_notch": 36.0,
                  "reach_d": 60.0, "reach_h": 80.0},
        "reset": {"y": -83.0, "z": 225.0,   # 6 mm from the side bend line in the flat (sheet rule)
                  "hole_d": 12.2, "thread_d": 12.0, "cap_d": 16.0, "proud": 4.0,
                  "nut_d": 16.0, "depth": 25.0},
        "relays": {"K1": {"x": -158.0, "y": -78.0, "size": (28.0, 28.0, 42.0)},
                   "K2": {"x": -127.0, "y": -80.0, "size": (30.0, 22.0, 28.0)}},
    }, "Supplier-published: Cytron MDD3A 48.26 x 41.66 mm, 4 x 3 mm holes on 43.18 x 36.58 (datasheet rev 1.0, as the "
       "carrier footprint); the drive and carrier outlines and holes from their KiCad layouts. Assumption: MDD3A parts "
       "12 mm tall; ESP32-S3-DevKitC-1 69 x 28 x 13.3 on its sockets; LM2596 module 43 x 21 x 14; 6 V 5 A BEC 50 x 26 x "
       "12; 2-cell 18650 holder 77 x 41 x 21; CP-V3a: 22 mm e-stop with a 30 mm head 32 tall, 1 NC block 30 x 30 x 40 "
       "under a 32 mm ring nut, 12 mm RESET (16 mm cap and nut, 25 deep), ISO mini relay on its socket 28 x 28 x 42, cube "
       "relay on its socket 30 x 22 x 28 (all typical, confirm on the bought parts); 3S BMS 56 x 21 x 4, 2S BMS 45 x 16 x 4; 20 A toggle (motor) 26 x 16 "
       "body 26 deep, mini rocker (control) 21 x 15, 20 deep. Design (CP-E2, owner: removable tray): the rest; hatch 2 mm 5052 (1.5 mm steel weighed 209 g), battery tray 1.5 mm 5052, 3 mm locating dowels. "
       "CP-V2b (D-041): Supplier-published: VL53L0X view 25 deg (ST datasheet), about 1.2 m range (I/O list); Assumption: "
       "GY-521 21 x 16 x 1.6 with 2 x 3 mm holes on 15 mm, 2.5 mm in from the edge opposite its header; VL53L0X board 25 x "
       "10.7 x 1.6 (GY-530 type, as the FYP bracket) with 2 M2 holes on 20 mm: measure both before printing; Design: IMU "
       "and laser places, 220 mm laser height, 30 deg side yaw, a 2 deg margin round each view through the bracket and "
       "the 1 mm-margin windows; Calculated: the tilt (see _TOF_TILT). CP-N6 (D-048): Assumption: a 13 x 18 x 1.6 VL53L5CX "
       "carrier with the chip in its middle (measure before printing); Simulated: the floor sensors' places and angles (CP-N5)"),
    "allowances_g": ({"wiring": SA["wiring_g"], "fasteners_not_drawn": 60.0},
                     "Assumption (CP-R1): not drawn (CP-R7 drew the dampers, knee lift and angle sensors; CP-E4 drew "
                     "the bolts, nuts, washers, dowels and e-clips: 60 g left for rivnuts, hub and wheel screws, M2 "
                     "sensor-cap screws, cable clips)"),
    # CP-R7 (D-029): rocker knees, bogie dampers, angle sensors
    "actuator": ({"closed": 118.0, "stroke": 50.0, "w_plane": 20.0, "w_y": 18.0, "house_l": 53.0, "tube_d": 12.0,
                  "rod_d": 9.0, "eye_w": 10.0, "eye_t": 8.0, "hole_d": 4.25, "rear_hole_to_housing": 4.2,
                  "clevis_hole_to_tube": 8.0, "mass_g": 56.0, "force_n": 200.0},
                 "Supplier-published (RS / Digi-Key listings of Actuonix L16-50-150-12-P: 118 mm closed hole to hole, "
                 "50 mm stroke, 200 N dynamic, 56 g, 12 V, feedback pot; Actuonix 'L16 DIMENSIONS' rev E: closed = 68 + "
                 "stroke, housing 53 x 20 x 18, tube 12 dia, rod 9 dia, eyes 10 wide x 8 thick with 4.25 holes); "
                 "rear hole 4.2 mm behind the housing scaled off the drawing (Assumption)"),
    "bogie_stop_down_deg": (38.0, "Design (CP-H3): the bogie's front-down stop as checked; at 55 the middle motor swept the "
                                  "cables at the pivot tube's end (front-up stays 55, the kerb climb needs 35.2)"),
    "damper_spacer_mm": (4.5, "Design (CP-H3): a spacer on the rod inside the damper stops its extension at 95.5 mm, the bogie "
                              "at about 37 deg front down"),
    "knee_lever": ({"angle_deg": 130.0, "r": 65.0, "a_x": -170.0},
                   "Design (CP-R7 search): actuator pin on the front arm 65 mm from the pivot at 130 deg (up and back), "
                   "on the rear arm at x -170; at rest the actuator is near mid-stroke, it never passes dead centre "
                   "and stays more than 186 mm from the bogie pivot (clear of the middle motor's swing)"),
    "actuator_margin_mm": (1.0, "Design: the knee range stops 1 mm short of each end of the stroke"),
    "damper": ({"ext": 100.0, "comp": 70.0, "body_d": 16.0, "body_len": 45.0, "rod_d": 4.0, "mass_g": 30.0,
                "cap_d": 18.0, "cap_l": 5.0, "eye_d": 9.0, "eye_t": 6.0, "eye_hole_d": 4.2, "rod_end_d": 7.0,
                "rod_end_l": 6.0},
               "Assumption: 1/10 crawler oil damper, 100 mm eye to eye extended, 30 mm stroke, springs removed "
               "(D-029); the listing (rover2_bom.csv) gives no length: measure before cutting"),
    "damper_arm_mm": (17.5, "Calculated: the damper's 30 mm stroke covers the bogie's +/-55 deg at a 17.5 mm arm"),
    "damper_rate_nms_rad": (CON["dampers"]["chosen_nms_rad"],
                            "Calculated (CP-R2): the soft-landing rate, owner choice D-029"),
    "shoulder_bolt": ({"d": 8.0, "thread": 6.0, "thread_l": 11.0, "dk": 13.0, "k": 5.5, "s": 4.0,
                       "kingpin_l": 20.0, "nut_m": 5.2, "nut_thin_m": 3.2, "nut_s": 10.0, "washer6": (12.0, 1.6)},
                      "Supplier-published: ISO 7379 shoulder bolt d 8 (shoulder f9, thread M6 x 11, head 13 x 5.5, 4 mm "
                      "socket), ISO 4032 M6 nut 10 AF x 5.2, ISO 7089 6 washer 12 x 1.6; Owner (CP-E5): shoulder bolts "
                      "for the kingpins (8 x 20 since CP-P1f)"),
    "servo_disc": ({"d": 24.5, "t": 2.5, "h": 4.5, "hub_d": 9.0, "web": 0.5, "bore": 5.9, "hole_r": 8.25, "mass_g": 4.0},
                   "Supplier-published (retail listings, no maker's drawing): 25-tooth aluminium servo disc, 24.5 dia, holes "
                   "16.5 mm apart across, disc 2.5, 4.5 tall (other listings: 5.5 tall), hub 9; Assumption: web 0.5, 4 g. "
                   "Buy it and measure it before the clamp is made (D-051)"),
    "steer_clamp": ({"d": 26.0, "bore": 13.3, "z0": 1.0, "grip_h": 5.2, "kerf": 1.0, "slot": 1.0, "screw_x": 9.6,
                     "screw_z": 3.6, "face_y": 4.5, "pocket_d": 6.4, "access_d": 7.0},
                    "Design (D-051): 6061 clamp, screwed to the disc, slit so one M3 closes it on the kingpin's 13 mm head; z0 "
                    "and screw_z from the head's underside; bore: measure the bolt's head (ISO 7379 allows a knurl), + 0.2 to 0.3"),
    "inner_stack": ({"spacer_od": 12.0, "bottom": 2.0, "pair": 4.0, "knee_spacer": 0.8, "kingpin_top": 0.0},
                    "Design (CP-E5, CP-P1f): kingpin inner-ring spacers (8.1 bore, 12 OD: the inner rings only) set every "
                    "running gap; the shim under the kingpin head is chosen on assembly "
                    "(DIN 988 8 x 14 shims), see E6_FITS.md. D-043 (CP-V3c): the pair spacer 3 -> 4 mm (centres 11 mm, the static "
                    "margin 1.63 -> 1.65 or more); the head shim's nominal 1 -> 0 so the ISO 7379 8 x 20 still fits"),
    "as5600": ({"board_l": 20.0, "board_w": 13.5, "board_t": 1.6, "wall": 1.5, "board_y": 10.5},
               "Supplier-published (listing): small AS5600 breakout 20 x 13.5 mm, 2 x M3 on 15 mm; Design: 1.5 mm walls, "
               "board 10.5 mm in from the cap's open face (magnet 2.5 mm on the bolt end 6 mm out, about 1 mm air gap); "
               "the common 22-23 mm square boards do not fit"),
    "sensor_cap_g": (12.0, "Assumption: printed PETG cap 8 g + AS5600 board 3 g + 6 x 2.5 mm diametric magnet 1 g"),
    "ridge_mm": (150.0, "Owner (D-027): the belly lift frees the body from a 150 mm ridge"),
    "ridge_sink_mm": (15.0, "Design: the case: wheels sunk 15 mm so the 165 mm floor rests on the 150 mm ridge"),
    "ridge_clear_mm": (10.0, "Design: the lift must raise the floor at least 10 mm off the ridge"),
}
P = {k: v[0] for k, v in IN.items()}

ST, AT = P["body_t_mm"], P["alu_t_mm"]                       # ST: the body sheet (2 mm 5052 since CP-M2)
DKT = P["deck_t_mm"]                                          # CP-M11: the 1.5 mm deck
RW, WW = P["wheel_d_mm"] / 2, P["wheel_w_mm"]
MOT, SRV, BRG = P["motor"], P["servo"], P["bearing"]
BBRG = P["bogie_bearing"]                                     # CP-P1e: the bogie pivot (two 6201 on a turned 12 mm bolt)
PBRG, PSH = P["pivot_bearing"], P["pivot_shaft"]              # D-039: the arm pivot (61905 on a 25 x 2 tube)
STEEL, ALU = P["steel_density"] / 1000.0, P["alu_density"] / 1000.0           # g/mm3
M3, M8 = 3.2, 8.0
M4_TAP = 3.3
M3_TAP = 2.5                                                  # CP-E5b: tapped M3 holes drawn at the tap drill

# ---------------------------------------------------------------- layout (robot frame, mm)
Z_AX = RW                                                     # axle height at rest
_xb = GEO["rear_to_middle_mm"] + GEO["middle_to_front_mm"] / 2
X0 = -2 * _xb / 3                                             # rear axle relative to the rocker pivot (CP-R2 CoM rule)
X_AX = {"R": X0, "M": X0 + GEO["rear_to_middle_mm"], "F": X0 + GEO["rear_to_middle_mm"] + GEO["middle_to_front_mm"]}
X_BOG, Z_BOG = X_AX["M"] + GEO["middle_to_front_mm"] / 2, P["bogie_pivot_z_mm"]
Z_FLOOR = P["tray_floor_z_mm"]
Z_ROCK = Z_FLOOR + P["rocker_pivot_above_floor_mm"]           # 195
Y_W = P["track_mm"] / 2                                       # wheel centre plane
L_BODY = P["body_len_frac"] * (X_AX["F"] - X_AX["R"])
XB0 = (X_AX["F"] + X_AX["R"]) / 2 - L_BODY / 2
XB1 = XB0 + L_BODY
HW_B = P["body_w_mm"] / 2                                     # tray outer half width (100)
Z_TOP = Z_FLOOR + P["body_h_mm"]                              # tray top (245)
LIP = 18.0                                                    # tray lips bent inward (Design: room for the deck bolt)
DECK_FL = 12.0                                                # deck side flanges, down (Design: stiffness, D-028)
DECK_GAP = 0.5
HW_D = HW_B + DECK_GAP + DKT                                  # deck outer half width

# D-039 (full rule, CP-P1d): the clamp block is a 20 mm post from the floor to the lip, inside the tray. Seen from the
# left: a column on +x (screwed to wall and floor), a cap on top (screwed to wall and lip) and, on -x, a jaw that hangs
# from the 10 mm hinge over the bore: free of every screw, so the two M4 pinch bolts can close it on the tube.
BLOCK = {"x": 50.0, "y": 20.0, "z0": Z_FLOOR + ST - Z_ROCK, "z1": Z_TOP - ST - Z_ROCK, "cap_x": -20.0, "jaw_gap": 2.0,
         "slit_top": (22.5, 24.0, 2.0)}                       # cap clear of the deck rivnut at x -25.75; top slit z, end x
BLOCK_PTS = [(19.0, -12.0), (19.0, 17.0), (-14.0, 33.0), (19.0, 33.0)]   # wall screws (x, z - Z_ROCK), M3 csk from outside
BLOCK_SCREW_Y = HW_B - 12.0                                   # floor and lip screws (88): 2 t from the lip's edge, 2 t + r
BLOCK_FLOOR_X, BLOCK_LIP_X = (8.0, 19.0), (-12.0, 18.0)       # from the bends; M3 countersunk flush both ends
PG = P["pivot_gaps"]
Y_BLOCK = HW_B - 2 * ST - BLOCK["y"]                          # its inner face (76): against the wall doubler
Y_RHUB = HW_B + PG["wall"]                                    # rear hub's inner face (102)
Y_ROCK = Y_RHUB + PG["rear_ring"]                             # rear arm plate inner face (112)
Y_FHUB = Y_ROCK + 2 * AT + PG["hub"]                          # front hub's inner face (121)
Y_FRONT = Y_FHUB + PG["front_ring"]                           # front arm plate inner face (131)
ACT, DMP = P["actuator"], P["damper"]
BAND_W = max(DMP["body_d"], ACT["w_y"])                       # CP-E1: the L16 housing is 18 thick (the damper 16)
Y_BAND0 = Y_FRONT + 2 * AT + 2.0                              # actuator and damper band (141 .. 159)
Y_BAND_C = Y_BAND0 + BAND_W / 2                               # band centre (150)
Y_BOGIE = Y_BAND0 + BAND_W + 4.0                              # bogie plate inner face (163)
# CP-P1e (D-039): the bogie hub. The 4 mm plate is the bearings' shoulder (22.5 bore: the damper pin, 17.5 mm out, stays in
# it, inside the 32 mm seat's edge); two 10 mm rings outside it hold the seat. The bolt is turned: a flange and an M10 nut
# on the front arm, 12 mm, an 11 mm neck past the damper's rod (3 mm rule), a 16 mm collar through the plate, the seat.
BH = {"bore": 22.5, "ring_t": 10.0, "hub_r": 27.5, "bolt_r": 21.75, "ang": (30, 150, 270), "fl_r": 14.0, "fl_t": 4.4, "fl_rim": (12.0, 3.0), "root_r": 7.0,
      "d": 12.0, "neck_d": 11.0, "neck": (144.9, 156.0), "collar_d": 16.0, "collar_y0": 160.0, "thread": 10.0,
      "nut_s": 16.0, "nut_m": 8.4, "thin_m": 5.0, "washer": (20.0, 2.0),
      "gap": 1.0}   # D-043 (CP-V3c): the 6201 pair 1 mm apart (an inner-ring spacer); the outer one 1 mm proud of its ring
Y_BSEAT = Y_BOGIE + AT                                        # the seat's shoulder (167)
Y_BHUB = Y_BSEAT + 2 * BH["ring_t"]                           # hub's outer face (187)
Y_BFL = Y_FRONT + 2 * AT                                      # the bolt's flange on the front arm's doubler (139)
Y_PB0 = Y_BAND_C - DMP["rod_end_d"] / 2 - 1.4                 # damper bottom pin's inner end (145.1), its clip by the eye
Y_BOUT = Y_BHUB + BH["gap"]                                   # D-043: the outer bearing's outer face (188), the nut on it
Y_BEND = Y_BOUT + BH["thin_m"] + 2.0                          # the bolt's outer end, under the magnet (195)
HUB_R = 20.0                                                  # hub and arm half width (Design: 40 mm deep arms)
DOUBLER_D = 40.0                                              # 4 mm doubler discs at the bearing hubs (Design)
PIV = {"hub_r": 32.5, "bolt_r": 26.75, "ring_od": 28.0, "slit": 1.0, "pinch_z": -19.0, "pinch_dy": 5.0, "grommet_t": 1.0,
       "grommet_d": 18.0, "tube_in": 1.0}                     # D-039 (Design): pivot hubs 65 mm (42 mm seat, M3 on
                                                              # r 26.75: hole 4.05 from the seat and from the edge),
                                                              # inner-ring spacers 25.1 / 28, block slit and pinch
                                                              # bolt 19 below the axis, rubber grommets at both bore
                                                              # ends (18 mm hole), tube 1 mm past the block's inner
                                                              # face
RING_ANG = {"rocker": (200, 270, 340), "front": (60, 180, 300)}   # the hubs' M3 bolts
Y_TUBE0 = Y_BLOCK - PIV["tube_in"]                            # D-039: tube inner end (75)
Y_FBRG1 = Y_FRONT + 2 * AT + PG["front_mid"]                  # front bearings' outer face (140): 1 mm proud of the hub
Y_CLIP = Y_FBRG1 + PG["clip"]                             # circlip face: 1 mm spacer on the outer inner ring
PIVOT_SPACERS = [(Y_BLOCK + BLOCK["y"], Y_RHUB), (Y_ROCK + 2 * AT, Y_FHUB), (Y_FBRG1, Y_CLIP),
                 (Y_FHUB + PBRG["B"], Y_FHUB + PBRG["B"] + PG["front_mid"])]   # inner-ring
                                                              # spacers (y from, to): block, hub to hub, circlip
Y_TUBE1 = Y_CLIP + PSH["circlip_s"] + 1.3                     # tube outer end
HORN_TOP = Z_TOP + ST + 25.0                                  # rocker horn tip, above the deck (CP-M11: kept, so the
                                                              # rockers do not change with the 1.5 mm deck)
Z_LINK = HORN_TOP - 8.0                                       # rod-end ball centres (horn and bar ends)
Y_LINK = Y_ROCK - 4.0                                         # the links run inside the horns
X_DIFF = 60.0                                                 # differential bar pivot on the deck (Design)
DIFF_BRK_H = 5.0                                              # CP-E1: bracket 5 tall (was 8), 2 mm washer, bar on top:
Z_BAR = Z_TOP + DKT + DIFF_BRK_H + 2.0                        # the ball studs stand 6 mm off the bar, cups clear it
M4 = 4.2
KL = P["knee_lever"]
K_PT = (KL["r"] * math.cos(math.radians(KL["angle_deg"])), Z_ROCK + KL["r"] * math.sin(math.radians(KL["angle_deg"])))

# corner stack (z): knuckle top 138-142, washer, head doubler 143-147, head 147-151, standoffs 151-171, servo plate
KT = 7.0                                                      # CP-V3c (D-043): knuckle from 7 mm 5052 (6 mm bent 0.999 of
                                                              # the 1 mm rule; CP-M3b, D-035: no flanges)
KR = KT                                                       # its inner bend radius (Assumption: 1 x thickness)
Z_KN_TOP = RW * 2 + 12.0 + AT - KT                            # knuckle top plate underside (top face kept at 142) (CP-E5: 12 over the tyre,
                                                              # room for the kingpin's M6 thread and nut, was 8)
HT = 3.0                                                      # CP-M10 (D-037): heads from 3 mm 5052 (was 4 mm)
HR = 3.0                                                      # their inner bend radius (Assumption: 1 x thickness)
DT = 6.0                                                      # CP-M10: head doubler from 6 mm plate (D-043: kept 6, the knuckle went 7) (was
                                                              # 4 mm): the two 3.9 mm bearing rings need a 7.8 mm seat
PT = 6.0                                                      # CP-P1f: the pad over the head, 6 mm plate (D-043: kept 6)
SEAT = DT + HT + PT                                           # the kingpin seat: doubler, head, pad (15 mm)
Z_KN_FACE = Z_KN_TOP + KT                                     # knuckle top face (146): 2 spacer, 608, 3 spacer, 608, 1 spacer
Z_HD_DBL = Z_KN_FACE + 3.0                                    # the bearings stand 1 mm out of the seat both ends
Z_KB0 = Z_KN_FACE + P["inner_stack"]["bottom"]                # lower 608's underside (148)
Z_KB1 = Z_KB0 + BRG["B"] + P["inner_stack"]["pair"]           # upper 608's underside (159): centres 11 mm apart (D-043)
Z_HEAD = Z_HD_DBL + DT                                        # head horizontal leg underside (149)
STANDOFF = 20.0
Z_SPLATE = Z_HEAD + HT + PT + STANDOFF                             # servo plate underside (172)
HEAD_HW = 40.0                                                # head half width in x (CP-M3b, D-034: the side walls'
                                                              # bends 12 mm (2 t + r) past the standoff holes; was 28)
HEAD_Y1 = Y_W + 30.0                                          # head's outer end
HEAD_ROW2 = 24.0                                              # CP-M3b: second row of head bolts, 24 mm above the first
HEAD_BOLT_DX = 16.0                                           # CP-M3b: head bolts at x +/-16 (12 mm from the tab bends)
HEAD_TAB = {"z0": 161.0, "x_in": 10.0}                        # CP-M3b: the wall tabs: bottom z, inner edge |x|
HEAD_WALL_LOW = 20.0                                          # CP-M3b: wall height over the bearing end (4 mm under
                                                              # the servo plate)
HEAD_WALL_TAPER = 60.0                                        # CP-M3b: the wall top falls over 60 mm from the root
HD = {"hx": 28.0, "hy": 26.0, "so_x": 18.0, "so_y": 16.0, "lock_x": 17.0, "pad_hx": 26.0, "pad_hy": 24.0}   # doubler, standoff, lock holes (Design; CP-E4: lock 10 -> 13; CP-P1b:
                                                              # 13.5, the nut socket clear of the bearing flange)
KN = {"hw": 30.0, "y_out": Y_W + 15.0, "z_bot": Z_AX - 30.0}  # CP-M3b: 60 wide (was 40 / 50), 6 mm, no flanges
Y_DROP = Y_W - WW / 2 - 4.0 - KT                              # knuckle drop plate inner face = motor face (203)
ARM_BOLT_Z = {"R": 178.0, "M": 174.0, "F": 174.0}             # head-to-arm bolts (z), 2 per head at x +/-12 (CP-E5: M, F 170 -> 174, 12 mm off the raised bend)
SPLATE = {"hx": 38.0, "hy": 26.0, "cut_hx": 21.0, "cut_hy": 10.5}
# CP-M5 (D-033): pockets drawn from the CP-M4 density maps (cad/rover/out/topo). Rules (Design): the web round a
# pocket is at least max(1.5 t, 4 mm) to any hole, edge or other pocket and at least 2 t + r to a bend; inside
# corner radius at least 3 mm.
POCKET_R = 4.0                                                # pocket corner radius (slots: half their width, 3 mm)
POCKETED = ("head_rocker", "head_bogie", "knuckle", "rocker", "bogie", "diff_bar")   # flats whose
                                                              # pockets the web rule checks (CP-M5, CP-M6)
PK = {"head_y0": 20.0, "head_y1": 27.0, "head_hx": 19.5,       # head web window: y_face + 20 .. Y_W - 27, x +/-19.5
      "dbl_y": 17.0, "dbl_w": 6.0, "dbl_x": 7.0,               # doubler slots: centre y +/-17, 6 wide, ends x +/-7
      "kn_up": (33.5, 45.0), "kn_rib": 5.5, "kn_hx": 11.0,   # D-043: top 51 -> 45; rib 9 -> 11; lower slots closed (no room for a 1.5 t web at 7 mm)     # knuckle drop: windows over the motor (z - Z_AX), out to
      "kn_up_hx": 14.0,                                        # x 14 (D-043: 8.5 wide for the 4 mm corners; CP-P2 run 3, was 21: 1.11 mm at 11.3 kg, rule 1),
      "kn_lo": (-21.0, -12.0), "kn_lo_x0": 11.0,               # a 9 mm rib between; slots under it, x 11..21
      # CP-M6: arm windows (s along the arm from its pivot, half width across): rear arm between the tube's root bolts
      # (s 90) and the knee pin (s 170); each bogie leg between its tube joints' bolts (s 40, 76); the differential
      # bar's two slots (centres y 12.1 .. 96.4 each side, 8 wide), clear of its 3 holes
      "rocker_win": (99.0, 160.0, 18.0), "bogie_win": (49.0, 67.0, 14.0), "bar_slot": (12.1, 96.4, 4.0)}


def pocket_web(t):
    return max(1.5 * t, 4.0)


def rbox(u0, u1, v0, v1, w0, h, r=POCKET_R):
    """CP-M5: a pocket cutter: rounded rectangle u0..u1 x v0..v1 (local), from w0, h thick along w."""
    b = Part.makeBox(u1 - u0, v1 - v0, h, V(u0, v0, w0))
    return b.makeFillet(r, [e for e in b.Edges if abs(e.Vertexes[0].Point.z - e.Vertexes[1].Point.z) > 1e-6])


def arm_window(p, q, s0, s1, hw, t=AT):
    """CP-M6: a rounded window s0..s1 along the bar p -> q (local plate frame), hw either side of its line."""
    d, _n = ln_frame(p, q)
    c = rbox(0.0, s1 - s0, -hw, hw, -1.0, t + 2.0)
    c.rotate(V(0, 0, 0), V(0, 0, 1), math.degrees(math.atan2(d[1], d[0])))
    c.translate(V(p[0] + s0 * d[0], p[1] + s0 * d[1], 0))
    return c


def head_up(c):
    """Top of the head's tabs and walls at the root (z): 6 mm over the second bolt row."""
    return ARM_BOLT_Z[c] + HEAD_ROW2 + 6.0


HEAD_ROWS = lambda c: (ARM_BOLT_Z[c], ARM_BOLT_Z[c] + HEAD_ROW2)   # noqa: E731
ROCKER_HW = 24.0                                              # CP-M3b: rear arm 48 deep (was 40): its flange bend
                                                              # 12 mm (2 t + r) from the knee pin hole
ARM_PAD = {"hx": 38.0}                                        # CP-M3b: the arm's pad under each head (x half width)
# CP-M3b (D-034): bent flanges along the arms' lower edges, outboard: (start, end) along the bar from the pivot, height
ARM_FL = {"rocker": (15.0, 192.0, 20.0), "front_arm": (15.0, 105.0, 18.0), "bogie": (22.0, 88.0, 20.0)}
ARM_FL_TOP = {"rocker": (70.0, 192.0, 16.0), "bogie": (30.0, 88.0, 16.0)}   # upper-edge flanges (16: 3 mm clear of the
                                                              # actuator band on the rear arm)
ARM_EDGE_FL = False  # D-035: the run-1 arm edge flanges are off
ARM_FLANGES = {}    # plate name -> [(p, q, h, s0, s1, H)] (x-z), for the laser files
# knee actuator pin on the rear arm: on the arm's centreline (pivot to the rear head bolts) at x = a_x
A_PT = (KL["a_x"], Z_ROCK + (ARM_BOLT_Z["R"] - Z_ROCK) * KL["a_x"] / X_AX["R"])


# ---------------------------------------------------------------- CP-M3c (D-035): box tube arms
# 6061-T6 rectangular tube (Assumption: 40 x 15 x 2 is a stock metric size, to be confirmed by a supplier quote;
# 40 x 20 x 2 is common) bolted on the arm plate's face with a 4 mm 5052 sandwich plate on the tube's far face at each
# joint, M4 bolts through all three and 7 mm spacers inside the tube. Positions (s along the arm from its pivot, w
# across it, + up) are set by the knee lever's swing (rear arm), the damper pin and the bogie bolt's nut (front arm),
# the sensor cap and the corner heads (bogie), and the actuator band above and the body wall inboard.
# CP-M3d: tube bolt centres at least 9 mm from a tube end (hole edge 1.5 x d, tube_cutlist rule).
TUBE_SPC = {"od": 7.0, "id": 4.5}
TUBE_ARMS = {
    "rocker": {"group": "rocker", "p": (0.0, Z_ROCK), "q": (X_AX["R"], ARM_BOLT_Z["R"]), "s": (64.5, 196.0),
               "sec": (40.0, 15.0, 2.0), "y0": Y_ROCK + AT, "side": 1, "plate": "rocker",
               "joints": [{"name": "rocker_sw_a", "s": (64.5, 98.0), "w": (-20.0, 0.0),
                           "bolts": [(73.5, -10.0), (90.0, -10.0)], "head_y": Y_ROCK - AT, "extra": ("rocker_root",)},
                          {"name": "rocker_sw_b", "s": (179.0, 195.0), "w": (-20.0, 20.0),
                           "bolts": [(186.0, -10.0), (186.0, 10.0)], "head_y": Y_ROCK, "extra": ()}]},
    "front_arm": {"group": "front", "p": (0.0, Z_ROCK), "q": (X_BOG, Z_BOG), "s": (40.0, 118.0), "off": -9.0,
                  "sec": (40.0, 15.0, 2.0), "y0": Y_FRONT, "side": -1, "plate": "front_arm",
                  "joints": [{"name": "front_sw_a", "s": (40.0, 66.0), "w": (-29.0, 11.0),
                              "bolts": [(49.0, -13.0), (59.0, -2.0)], "head_y": None, "extra": ("front_doubler",)},
                             {"name": "front_sw_b", "s": (94.0, 118.0), "w": (-29.0, 11.0),
                              "bolts": [(100.5, -13.0), (109.0, -2.0)], "head_y": None, "extra": ("front_dbl_b",)}]},
}
for _k, _c in (("m", "M"), ("f", "F")):
    TUBE_ARMS[f"bogie_{_k}"] = {
        "group": "bogie", "p": (X_BOG, Z_BOG), "q": (X_AX[_c], ARM_BOLT_Z[_c]), "s": (30.0, 86.0),
        "sec": (40.0, 20.0, 2.0), "y0": Y_BOGIE + AT, "side": 1, "plate": "bogie",
        "joints": [{"name": f"bogie_sw_{_k}a", "s": (30.0, 50.0), "w": (-20.0, 20.0),
                    "bolts": [(40.0, -10.0), (40.0, 10.0)], "head_y": Y_BOGIE, "extra": ()},
                   {"name": f"bogie_sw_{_k}b", "s": (66.0, 86.0), "w": (-20.0, 20.0),
                    "bolts": [(76.0, -10.0), (76.0, 10.0)], "head_y": Y_BOGIE, "extra": ()}]}
ROCKER_ROOT = {"s": (25.0, 98.0), "cut_r": 33.0, "hw": 24.0, "bolts": [(46.0, -12.0), (56.0, -12.0)]}   # inboard root doubler
ROCKER_DBL_EXT = 62.5                                         # the outboard doubler runs out to s 62.5 (tube at 64.5)
FRONT_DBL_EXT = 66.0                                          # the front arm's outboard doubler runs out to s 66
# CP-M3c run 2: outboard doubler under the bogie-end joint's nuts (the plate bent round that joint's bolts)
FRONT_DBL_B = {"s": (84.0, 116.0), "w": (-29.0, 11.0), "end_w": (-20.0, 11.0)}   # CP-P1e: on round the bogie bolt (R 20)
# inboard tail doublers under the corner heads' pads, from s0 along the arm to the pad (the pads carry the heads' loads)
TAILS = {}   # CP-M3c run 1, iteration 3 tried inboard tail doublers under the pads (+570 g); the bolted corner
             # head stiffens the pad instead (the FEA now fuses it with the arm)


def tube_name(key):
    return {"bogie_m": "bogie_tube_m", "bogie_f": "bogie_tube_f"}.get(key, f"{key}_tube")


def ln_frame(p, q):
    """Unit vector along p -> q and the in-plane normal pointing up (+z), x-z plane."""
    L = math.dist(p, q)
    d = ((q[0] - p[0]) / L, (q[1] - p[1]) / L)
    n = (-d[1], d[0]) if d[0] >= 0 else (d[1], -d[0])
    return d, n


def sw_pt(p, q, s, w):
    d, n = ln_frame(p, q)
    return (p[0] + s * d[0] + w * n[0], p[1] + s * d[1] + w * n[1])


def strip2d(p, q, s0, s1, w0, w1, t):
    """A rectangle (s0..s1 along p -> q, w0..w1 across it) t thick along local w (local plate frame)."""
    pts = [sw_pt(p, q, a, b) for a, b in ((s0, w0), (s1, w0), (s1, w1), (s0, w1))]
    face = Part.Face(Part.makePolygon([V(u, v, 0) for u, v in pts + pts[:1]]))
    return face.extrude(V(0, 0, t))


def tube_bolt_holes(plate):
    """(x, z, d) clearance holes for the tube-joint bolts through a plate (an arm plate or a sandwich plate)."""
    out = []
    for ta in TUBE_ARMS.values():
        for j in ta["joints"]:
            if plate in (ta["plate"], j["name"]) or plate in j["extra"]:
                out += [(*sw_pt(ta["p"], ta["q"], a, b), 4.5) for a, b in j["bolts"]]
    if plate in ("rocker", "rocker_root", "rocker_doubler"):
        ta = TUBE_ARMS["rocker"]
        out += [(*sw_pt(ta["p"], ta["q"], a, b), 4.5) for a, b in ROCKER_ROOT["bolts"]]
    return out
# bogie damper: its bogie pin 17.5 mm from the bogie pivot, square to the front arm; the front-arm pin along the arm
_u = ((0.0 - X_BOG), (Z_ROCK - Z_BOG))
_ul = math.hypot(*_u)
_u = (_u[0] / _ul, _u[1] / _ul)                                # bogie pivot -> rocker pivot
_n = (-_u[1], _u[0]) if -_u[1] > 0 else (_u[1], -_u[0])          # square to the arm, pointing forward and up
PB_PT = (X_BOG + P["damper_arm_mm"] * _n[0], Z_BOG + P["damper_arm_mm"] * _n[1])
_dmid = (DMP["ext"] + DMP["comp"]) / 2
PA_PT = (PB_PT[0] + _dmid * _u[0], PB_PT[1] + _dmid * _u[1])


def rot2(p, c, deg):
    """Turn point p about c by deg, counter-clockwise in the x-z plane seen from -y (x right, z up)."""
    a = math.radians(deg)
    x, z = p[0] - c[0], p[1] - c[1]
    return (c[0] + x * math.cos(a) - z * math.sin(a), c[1] + x * math.sin(a) + z * math.cos(a))


def knee_len(d):
    return math.dist(rot2(K_PT, (0.0, Z_ROCK), d), A_PT)


def knee_range():
    """Knee angles (deg, front arm turned counter-clockwise against the rear arm) that keep the actuator inside its
    stroke less the margin; also checks that the length changes one way only (no dead centre)."""
    lo_l, hi_l = ACT["closed"] + P["actuator_margin_mm"], ACT["closed"] + ACT["stroke"] - P["actuator_margin_mm"]
    ds = [d / 10 for d in range(-450, 451) if lo_l <= knee_len(d / 10) <= hi_l]
    lo, hi = min(ds), max(ds)
    seg = [knee_len(d / 10) for d in range(int(lo * 10), int(hi * 10) + 1)]
    mono = all(b > a for a, b in zip(seg, seg[1:])) or all(b < a for a, b in zip(seg, seg[1:]))
    return lo, hi, mono


KNEE_LO, KNEE_HI, KNEE_MONO = knee_range()


def knee_pl(d):
    """FreeCAD placement of the front arm against the rear arm (FreeCAD turns +y the other way: angle -d)."""
    return App.Placement(V(0, 0, 0), App.Rotation(V(0, 1, 0), -d), V(0, 0, Z_ROCK))


# ---------------------------------------------------------------- primitives
def box(x0, y0, z0, dx, dy, dz):
    return Part.makeBox(dx, dy, dz, V(x0, y0, z0))


def cyl(p, axis, r, h):
    return Part.makeCylinder(r, h, V(*p), V(*axis))


def bar2d(p, q, h, t):
    """A bar with round ends from p to q (u, v), half width h, t thick along w (local plate frame)."""
    (u0, v0), (u1, v1) = p, q
    L = math.hypot(u1 - u0, v1 - v0)
    a = math.degrees(math.atan2(v1 - v0, u1 - u0))
    b = Part.makeBox(L, 2 * h, t, V(0, -h, 0))
    b.rotate(V(0, 0, 0), V(0, 0, 1), a)
    b.translate(V(u0, v0, 0))
    return b.fuse([cyl((u0, v0, 0), (0, 0, 1), h, t), cyl((u1, v1, 0), (0, 0, 1), h, t)])


def holes2d(solid, holes, t):
    for u, v, d in holes:
        solid = solid.cut(cyl((u, v, -1), (0, 0, 1), d / 2, t + 2))
    return solid.removeSplitter()


def to_xz(local, y0, t):
    """Local plate (u = x, v = z, w = thickness) to the robot: occupies y0 .. y0 + t."""
    s = local.copy()
    s.rotate(V(0, 0, 0), V(1, 0, 0), 90)                      # (u, v, w) -> (u, -w, v)
    s.translate(V(0, y0 + t, 0))
    return s


def mirror_y(s):
    return s.mirror(V(0, 0, 0), V(0, 1, 0))


BENDS_OK = {}       # CP-E5b: each bent part's real bends drawn (a failed fillet keeps the square corner)


# ---------------------------------------------------------------- flat plates (one source for the CAD and the DXF)
FLATS = {}          # name -> dict(local solid, t, material, qty, holes)


def flat_plate(name, local, t, mat, qty, holes):
    FLATS[name] = {"local": local, "t": t, "mat": mat, "qty": qty, "holes": holes}
    return local


def edge_flange(name, p, q, h, s0, s1, H, upper=False):
    """CP-M3b (D-034): a bent flange on the lower edge of the bar p -> q (half width h), from s0 to s1 mm along it,
    H tall outboard (local w < 0 is outboard, see to_xz), square corner; 3 mm bend-relief notches at its ends.
    Returns (flange solid, relief cuts) in the local plate frame and records the flat strip for the laser file."""
    L = math.hypot(q[0] - p[0], q[1] - p[1])
    d = ((q[0] - p[0]) / L, (q[1] - p[1]) / L)
    n = (-d[1], d[0])
    sg = 1.0 if n[1] < 0 else -1.0                             # across-bar sign of the lower edge
    if upper:
        sg = -sg
    a = math.degrees(math.atan2(d[1], d[0]))
    ro = P["alu_bend_r_mm"] + AT

    def place(sh):
        sh.rotate(V(0, 0, 0), V(0, 0, 1), a)
        sh.translate(V(p[0], p[1], 0))
        return sh
    y0 = h - AT if sg > 0 else -h
    fl = place(Part.makeBox(s1 - s0, AT, H, V(s0, y0, AT - H)))
    cuts = []                                                 # 4 mm reliefs with round ends (no sharp notch root)
    for sc in (s0 - 2.0, s1 + 2.0):
        a_ = h - ro + 1.0                                     # the round end's centre, across the bar
        r_ = Part.makeBox(4.0, ro + 1.0, AT + 2, V(sc - 2.0, a_, -1)).fuse(cyl((sc, a_, -1), (0, 0, 1), 2.0, AT + 2))
        if sg < 0:
            r_ = r_.mirror(V(0, 0, 0), V(0, 1, 0))
        cuts.append(place(r_))
    b = ba(P["alu_bend_r_mm"], P["alu_k"], AT)

    def pt(s, c):
        return (p[0] + s * d[0] + sg * c * n[0], p[1] + s * d[1] + sg * c * n[1])
    flat = [pt(s0, h - ro), pt(s1, h - ro), pt(s1, h - 2 * ro + b + H), pt(s0, h - 2 * ro + b + H)]
    bend = [pt(s0, h - ro), pt(s1, h - ro), pt(s1, h - ro + b), pt(s0, h - ro + b)]
    ARM_FLANGES.setdefault(name, []).append({"flat": flat, "bend": bend})
    return fl, cuts


def arm_pad(c):
    """CP-M3b: the arm's pad under a corner head: x +/-38, from the tabs' bottom to their top; two rows of bolts."""
    kx = X_AX[c]
    pad = box(kx - ARM_PAD["hx"], HEAD_TAB["z0"], 0, 2 * ARM_PAD["hx"], head_up(c) - HEAD_TAB["z0"], AT)
    holes = [(kx + dx, z, M3) for dx in (-HEAD_BOLT_DX, HEAD_BOLT_DX) for z in HEAD_ROWS(c)]
    return pad, holes


def flanged(name, s, holes, flanges):
    """Plate s (local) with its holes, then the lower-edge flanges [(p, q, h, s0, s1, H)] and their reliefs."""
    s = holes2d(s.removeSplitter(), holes, AT)
    ARM_FLANGES.pop(name, None)
    if not ARM_EDGE_FL:                                       # D-035: the arms become box tubes (CP-M3c)
        return s
    fls, cuts = [], []
    for f in flanges:
        a, c = edge_flange(name, *f)
        fls.append(a)
        cuts += c
    return s.cut(cuts).fuse(fls).removeSplitter()


def ring_holes(hub, d):
    """(x, z, d) holes on the pivot hub's bolt circle."""
    return [(PIV["bolt_r"] * math.cos(math.radians(a)), Z_ROCK + PIV["bolt_r"] * math.sin(math.radians(a)), d)
            for a in RING_ANG[hub]]


def ring_local(name, hub, t):
    """D-039 (reopened): a pivot hub ring from t mm plate: 65 mm disc, 42 mm seat (bored with its arm), tapped M3."""
    holes = [(0.0, Z_ROCK, PBRG["D"])] + ring_holes(hub, M3_TAP)
    return flat_plate(name, holes2d(cyl((0.0, Z_ROCK, 0), (0, 0, 1), PIV["hub_r"], t), holes, t), t, "alu", 2, holes)


def rocker_local():
    """Rear arm (D-029): pivot hub, the arm to the rear corner, the horn up to the differential link, the knee
    actuator's pin hole. The front arm is a separate plate on the same shaft. CP-M3b: a pad for the head's two bolt
    rows and a flange along the lower edge (D-034)."""
    p, rear = (0.0, Z_ROCK), (X_AX["R"], ARM_BOLT_Z["R"])
    pad, ph = arm_pad("R")
    s = bar2d(p, rear, ROCKER_HW, AT).fuse([bar2d(p, (0.0, HORN_TOP), 10.0, AT), pad,
                                            cyl((0.0, Z_ROCK, 0), (0, 0, 1), PIV["hub_r"], AT)])   # D-039 hub
    holes = [(0.0, Z_ROCK, PBRG["D"]), (0.0, Z_LINK, M3), (A_PT[0], A_PT[1], M8)] + ph   # CP-P1d: 8H7
    holes += ring_holes("rocker", M3)                        # the hub ring's bolts (countersunk here, tapped in the ring)
    holes += tube_bolt_holes("rocker")                       # CP-M3c: the tube joints and the root doubler
    s0, s1, H = ARM_FL["rocker"]
    t0, t1, Ht = ARM_FL_TOP["rocker"]
    s = flanged("rocker", s, holes, [(p, rear, ROCKER_HW, s0, s1, H), (p, rear, ROCKER_HW, t0, t1, Ht, True)])
    s = s.cut(arm_window(p, rear, *PK["rocker_win"])).removeSplitter()   # CP-M6 (CP-M4 map), behind the tube
    return flat_plate("rocker", s, AT, "alu", 2, holes)


FRONT_DBL_ANG = RING_ANG["front"]


def front_arm_local():
    """Front arm (D-029): pivot hub on the rocker shaft, the arm to the bogie pivot, a lever up and back to the knee
    actuator, and a lug for the damper's upper pin."""
    p, b = (0.0, Z_ROCK), (X_BOG, Z_BOG)
    lug_root = (PA_PT[0] - 18.0 * _n[0], PA_PT[1] - 18.0 * _n[1])
    s = bar2d(p, b, HUB_R, AT).fuse([bar2d(p, K_PT, 11.0, AT), bar2d(lug_root, PA_PT, 9.0, AT),
                                     cyl((0.0, Z_ROCK, 0), (0, 0, 1), PIV["hub_r"], AT)])   # D-039 hub
    holes = [(0.0, Z_ROCK, PBRG["D"]), (X_BOG, Z_BOG, 10.0), (K_PT[0], K_PT[1], M8), (PA_PT[0], PA_PT[1], M4)]   # 10H7 (CP-P1e), 8H7 (CP-P1d)
    holes += ring_holes("front", M3)
    holes += tube_bolt_holes("front_arm")                    # CP-M3c
    s0, s1, H = ARM_FL["front_arm"]
    s = flanged("front_arm", s, holes, [(p, b, HUB_R, s0, s1, H)])
    return flat_plate("front_arm", s, AT, "alu", 2, holes)


def bogie_ring_holes(d):
    return [(X_BOG + BH["bolt_r"] * math.cos(math.radians(a)), Z_BOG + BH["bolt_r"] * math.sin(math.radians(a)), d)
            for a in BH["ang"]]


def bogie_ring_local(name, d):
    """CP-P1e: one of the bogie hub's two 10 mm rings: 55 mm disc, 32 mm seat (bored with the other, doweled)."""
    holes = [(X_BOG, Z_BOG, BBRG["D"])] + bogie_ring_holes(d)
    s = holes2d(cyl((X_BOG, Z_BOG, 0), (0, 0, 1), BH["hub_r"], BH["ring_t"]), holes, BH["ring_t"])
    return flat_plate(name, s, BH["ring_t"], "alu", 2, holes)


def bogie_local():
    b = (X_BOG, Z_BOG)
    m, f = (X_AX["M"], ARM_BOLT_Z["M"]), (X_AX["F"], ARM_BOLT_Z["F"])
    pm, hm = arm_pad("M")
    pf, hf = arm_pad("F")
    s = bar2d(b, m, HUB_R, AT).fuse([bar2d(b, f, HUB_R, AT), bar2d(b, PB_PT, 9.0, AT), pm, pf,
                                         cyl((*b, 0), (0, 0, 1), BH["hub_r"], AT)])   # CP-P1e hub
    holes = [(X_BOG, Z_BOG, BH["bore"]), (PB_PT[0], PB_PT[1], M4_TAP)] + hm + hf
    holes += bogie_ring_holes(M3)                             # CP-P1e: countersunk from inside, tapped in the outer ring
    holes += tube_bolt_holes("bogie")                        # CP-M3c
    s0, s1, H = ARM_FL["bogie"]
    t0, t1, Ht = ARM_FL_TOP["bogie"]
    s = flanged("bogie", s, holes, [(b, m, HUB_R, s0, s1, H), (b, f, HUB_R, s0, s1, H),
                                    (b, m, HUB_R, t0, t1, Ht, True), (b, f, HUB_R, t0, t1, Ht, True)])
    s = s.cut([arm_window(b, e, *PK["bogie_win"]) for e in (m, f)]).removeSplitter()   # CP-M6 (CP-M4 map)
    return flat_plate("bogie", s, AT, "alu", 2, holes)


def doubler_local(name, cx, cz, angles, qty, lug=None, ext=None, pivot=False):
    """pivot (D-039): a pivot hub's doubler: 65 mm disc, 42 mm seat for the 61905, bolts on r 26.75."""
    rd, seat, rb = (PIV["hub_r"], PBRG["D"], PIV["bolt_r"]) if pivot else (DOUBLER_D / 2, BRG["D"], 14.0)
    s = cyl((cx, cz, 0), (0, 0, 1), rd, AT)
    holes = [(cx, cz, seat)] + [(cx + rb * math.cos(math.radians(a)), cz + rb * math.sin(math.radians(a)), M3)
                                for a in angles]
    if ext:                                                   # CP-M3c: the doubler runs out along the arm
        key, s1, hw = ext
        ta = TUBE_ARMS[key]
        s = s.fuse(strip2d(ta["p"], ta["q"], 0.0, s1, -hw, hw, AT)).removeSplitter()
        holes += tube_bolt_holes(name)
        if key == "front_arm":                                # the damper's top pin runs through the extension
            holes.append((PA_PT[0], PA_PT[1], M4))
    if lug:                                                   # the damper pin goes through bogie and doubler
        s = s.fuse(bar2d((cx, cz), lug, 9.0, AT)).removeSplitter()
        holes.append((lug[0], lug[1], M4))
    return flat_plate(name, holes2d(s, holes, AT), AT, "alu", qty, holes)


def block_local():
    """D-039 (CP-P1d): the post, from 20 mm 6061 plate (u = x, v = z, w = 0 at the wall doubler)."""
    b, hx, hs = BLOCK, BLOCK["x"] / 2, PIV["slit"] / 2
    z0, z1, w = Z_ROCK + b["z0"], Z_ROCK + b["z1"], b["y"] + 2
    s = box(-hx, z0, 0, b["x"], z1 - z0, b["y"])
    holes = [(0.0, Z_ROCK, PSH["od"])] + [(bx, Z_ROCK + bz, M3_TAP) for bx, bz in BLOCK_PTS]
    s = holes2d(s, holes, b["y"])
    t0, t1, te = b["slit_top"]
    s = s.cut([box(-hs, z0 - 1, -1, 2 * hs, Z_ROCK - 12.0 - z0 + 1, w),               # slit, bore to the floor end
               box(-hx - 1, z0 - 1, -1, hx + 1, b["jaw_gap"] + 1, w),                  # the jaw clear of the floor
               box(-hx - 1, Z_ROCK + t0, -1, hx + 1 + te, t1 - t0, w),                 # the jaw clear of the cap
               cyl((te, Z_ROCK + (t0 + t1) / 2, -1), (0, 0, 1), 1.5, w),              # round slit end at the hinge
               box(-hx - 1, Z_ROCK + t0, -1, hx + 1 + b["cap_x"], z1 - Z_ROCK - t0 + 1, w)])   # cap clear of the rivnut
    s = flat_plate("rocker_block", s.removeSplitter(), b["y"], "alu", 2, holes)
    ws = HW_B - 2 * ST - BLOCK_SCREW_Y
    cuts = [cyl((0.0, Z_ROCK + PIV["pinch_z"], b["y"] / 2 + k * PIV["pinch_dy"]), (1, 0, 0), M4_TAP / 2, hx + 1)
            for k in (-1, 1)]                                 # pinch bolts: tapped in the column, 4.5 in the jaw
    cuts += [cyl((-hx - 1, Z_ROCK + PIV["pinch_z"], b["y"] / 2 + k * PIV["pinch_dy"]), (1, 0, 0), 2.25, hx + 1 + hs)
             for k in (-1, 1)]
    cuts += [cyl((x, z0 - 1, ws), (0, 1, 0), M3_TAP / 2, 8.0) for x in BLOCK_FLOOR_X]   # tapped 7 deep, clear of them
    cuts += [cyl((x, z1 + 1, ws), (0, -1, 0), M3_TAP / 2, 11.0) for x in BLOCK_LIP_X]
    return s.cut(cuts)


def wall_doubler_local():
    s = box(-25.0, Z_ROCK - 25.0, 0, 50.0, 69.0, ST)          # CP-P1d: up to the post's cap screws (2 mm under the bend)
    holes = [(0.0, Z_ROCK, PIV["ring_od"] + 1.0)] + [(bx, Z_ROCK + bz, M3) for bx, bz in BLOCK_PTS]
    return flat_plate("wall_doubler", holes2d(s, holes, ST), ST, "alu", 2, holes)


def head_doubler_local():
    s = box(-HD["hx"], -HD["hy"], 0, 2 * HD["hx"], 2 * HD["hy"], DT)
    holes = [(0.0, 0.0, BRG["D"])] + [(sx * HD["so_x"], sy * HD["so_y"], M3) for sx in (-1, 1) for sy in (-1, 1)]
    holes += [(sx * HD["lock_x"], 0.0, M3) for sx in (-1, 1)]
    s = holes2d(s, holes, DT)                                 # CP-M10: the CP-M5 slots dropped: at 6 mm the
                                                              # pocket web rule needs 9 mm, the doubler has 6
    return flat_plate("head_doubler", s.removeSplitter(), DT, "alu", 6, holes)


def head_pad_local():
    """CP-P1f: the pad over the head's web: the upper 608's seat, clamped by the standoff screws."""
    s = box(-HD["pad_hx"], -HD["pad_hy"], 0, 2 * HD["pad_hx"], 2 * HD["pad_hy"], PT)
    holes = [(0.0, 0.0, BRG["D"])] + [(sx * HD["so_x"], sy * HD["so_y"], M3) for sx in (-1, 1) for sy in (-1, 1)]
    holes += [(sx * HD["lock_x"], 0.0, M3) for sx in (-1, 1)]
    return flat_plate("head_pad", holes2d(s, holes, PT).removeSplitter(), PT, "alu", 6, holes)


def servo_plate_local():
    s = box(-SPLATE["hx"], -SPLATE["hy"], 0, 2 * SPLATE["hx"], 2 * SPLATE["hy"], AT)
    s = s.cut(box(-SPLATE["cut_hx"], -SPLATE["cut_hy"], -1, 2 * SPLATE["cut_hx"], 2 * SPLATE["cut_hy"], AT + 2))
    so = SRV["spline_off"]                                    # plate centred on the servo body; kingpin at u = -so
    holes = [(-so + sx * HD["so_x"], sy * HD["so_y"], 4.3) for sx in (-1, 1) for sy in (-1, 1)]   # CP-E3: set by a pin
    holes += [(sx * SRV["ear_hole_pitch"] / 2, sy * SRV["ear_hole_dy"] / 2, 3.3) for sx in (-1, 1)
              for sy in (-1, 1)]                              # CP-E4: the 4 ear holes, tapped M4 (3.3 drill)
    return flat_plate("servo_plate", holes2d(s, holes, AT), AT, "alu", 4, holes)


def diff_bar_local():
    hl = Y_LINK                                               # round ends centred on the link holes: clear of the bogies
    s = bar2d((0.0, -hl), (0.0, hl), 10.0, AT)               # u = x, v = y (horizontal plate)
    holes = [(0.0, 0.0, M3 + 1.0), (0.0, -Y_LINK, M3), (0.0, Y_LINK, M3)]
    s = holes2d(s.removeSplitter(), holes, AT)
    a, b, h = PK["bar_slot"]                                  # CP-M6: two slots (CP-M4 map)
    for sg in (-1, 1):
        sl = bar2d((0.0, sg * a), (0.0, sg * b), h, AT + 2)
        sl.translate(V(0, 0, -1))
        s = s.cut(sl)
    return flat_plate("diff_bar", s.removeSplitter(), AT, "alu", 1, holes)


# ---------------------------------------------------------------- bent parts (square bends in the CAD)
def tray():
    t = ST
    floor = box(XB0, -HW_B, Z_FLOOR, L_BODY, 2 * HW_B, t)
    side_l = box(XB0, HW_B - t, Z_FLOOR, L_BODY, t, P["body_h_mm"])
    lip_l = box(XB0 + LIP_NOTCH, HW_B - LIP, Z_TOP - t, L_BODY - 2 * LIP_NOTCH, LIP - t, t)   # CP-E5b: clear of the ends
    ends = [box(x, -END_HW, Z_FLOOR, t, 2 * END_HW, P["body_h_mm"]) for x in (XB0, XB1 - t)]
    s = floor.fuse([side_l, lip_l, mirror_y(side_l), mirror_y(lip_l)] + ends).removeSplitter()
    ro, r = P["body_bend_r_mm"] + t, P["body_bend_r_mm"]
    s = s.cut([box(x, sy * END_HW if sy > 0 else -(HW_B - ro), Z_FLOOR - 1, ro + 1, HW_B - ro - END_HW, t + 2)
               for x in (XB0 - 1, XB1 - ro) for sy in (1, -1)])   # CP-E5b: bend reliefs at the end-wall bends
    bl = []
    for sy in (1, -1):
        bl += [("x", (0, sy * HW_B, Z_FLOOR), (0, sy * (HW_B - t), Z_FLOOR + t), r, None),
               ("x", (0, sy * HW_B, Z_TOP), (0, sy * (HW_B - t), Z_TOP - t), r, None)]
    for x, xi in ((XB0, XB0 + t), (XB1, XB1 - t)):
        bl.append(("y", (x, 0, Z_FLOOR), (xi, 0, Z_FLOOR + t), r, lambda m: abs(m.y) <= END_HW + 1e-6))
    s, BENDS_OK["tray"] = FE.bend(s, bl, t)
    v0 = s.Volume                                             # M5 (E6_MANUFACTURING.md): the end walls' rounded corners
    s.fix(1e-4, 1e-4, 1e-3)                                   # left an invalid solid: healed, same volume
    assert s.isValid() and abs(s.Volume - v0) < 1.0, "tray: the bent solid is invalid"
    cuts = [box(x0, sy * HW_B - 2.0, Z_FLOOR + z0, x1 - x0, 4.0, z1 - z0) for x0, x1 in SIDE_WIN for sy in (1, -1)
            for z0, z1 in (SIDE_WIN_Z,)]
    for sy in (1, -1):                                        # rocker block bolts and the shaft clearance
        for bx, bz in BLOCK_PTS:
            cuts.append(cyl((bx, sy * (HW_B + 1), Z_ROCK + bz), (0, -sy, 0), M3 / 2, t + 2))
        cuts.append(cyl((0, sy * (HW_B + 1), Z_ROCK), (0, -sy, 0), (PIV["ring_od"] + 1) / 2, t + 2))   # D-039 spacer
        for x in LIP_X:
            cuts.append(cyl((x, sy * LIP_Y, Z_TOP - t - 1), (0, 0, 1), M3 / 2, t + 2))
    for x, y in FLOOR_HOLES:
        cuts.append(cyl((x, y, Z_FLOOR - 1), (0, 0, 1), M3 / 2, t + 2))
    for x, sy, z in EL_INFO["wall_holes"]:                    # MDD3A standoffs (CP-E2)
        cuts.append(cyl((x, sy * (HW_B + 1), z), (0, -sy, 0), M3 / 2, t + 2))
    for y, z, (w, h) in EL_INFO["rear_wall_cuts"]:            # switches in the rear end wall
        cuts.append(box(XB0 - 1, y - w / 2, z - h / 2, t + 2, w, h))
    for y, z, d in EL_INFO["rear_wall_round_holes"]:          # CP-V3a: the RESET button
        cuts.append(cyl((XB0 - 1, y, z), (1, 0, 0), d / 2, t + 2))
    n0, n1, sy = EL_INFO["lip_notch"]                         # CP-V3a: the lip cut back under the e-stop's ring nut
    cuts.append(box(n0, -HW_B + t + 4.0 if sy < 0 else HW_B - LIP - 1.0, Z_TOP - t - 1, n1 - n0, LIP - 3.0, t + 1.5))
                                                              # 2 t + r from the lip bend (sheet rule)
    for _, y0, y1, z0, z1 in EL_INFO["front_wall_windows"]:   # CP-V2b: a window in front of each laser
        cuts.append(box(XB1 - t - 1, y0, z0, t + 2, y1 - y0, z1 - z0))
    for y, z in EL_INFO["front_wall_screws"]:                 # and the laser bracket's 2 screws
        cuts.append(cyl((XB1 + 1, y, z), (-1, 0, 0), M3 / 2, t + 2))
    for end, x in (("front", XB1 - t - 1), ("rear", XB0 - 1)):  # CP-N6 (D-048): the floor sensors' screws and cables
        cuts += [cyl((x, y, z), (1, 0, 0), d / 2, t + 2) for y, z, d in EL_INFO["grid_wall_holes"][end]]
    return s.cut(cuts)


# CP-P3 (D-039): the inline-plug brackets and plug sites come from the harness list (product/rover/e6_harness.json)
_HARNESS = json.loads((HERE.parents[1] / "product" / "rover" / "e6_harness.json").read_text(encoding="utf-8"))
PLUG_BR = _HARNESS["bracket"]
PLUG_L_PARTS = ELY.plug_bracket(PLUG_BR, _HARNESS["plugs"]["L"], Z_FLOOR + ST)
PLUG_R_PLUGS = ELY.plug_bracket(PLUG_BR, _HARNESS["plugs"]["R"], Z_FLOOR + ST)[1]


LIP_NOTCH = ST + 0.5                                          # CP-E5b: the lips stop short of the end walls
END_HW = HW_B - (P["body_bend_r_mm"] + ST) - 1.5                # end walls clear the side bends (CP-E5b: the relief
                                                              # between them at least t = 1.5 wide, was 1.0)
LIP_X = [XB0 + 30.0 + i * (L_BODY - 60.0) / 5 for i in range(6)]
LIP_Y = HW_B - ST - P["body_bend_r_mm"] - (2 * ST + P["body_bend_r_mm"]) - M3 / 2   # lip bolt line: the hole-to-bend
                                                              # rule (2 t + r) past the bend tangent; 2 t from the lip's free
                                                              # edge (CP-M2: was a fixed 7 mm for 1.5 mm steel)
# CP-E2: boards, packs and the battery tray (electronics_layout.py); BOARD_AT kept for the hop study's overrides
BOARD_AT = {"drive_board": (65.0, 0.0, Z_FLOOR + ST + 8.0), "brain": (65.0, 0.0, Z_FLOOR + ST + 47.0),
            "motor_pack": (-101.5, 0.0, Z_FLOOR + ST), "control_pack": (-101.5, 0.0, Z_FLOOR + ST + 22.5)}
EL_PARTS, EL_INFO = ELY.build(P["elec"], Z_FLOOR + ST, Z_TOP, HW_B - ST, XB0 + ST, XB1 - ST, ST)
FLOOR_HOLES = list(EL_INFO["floor_holes"])                  # drive board, shelf legs, tray pins


def deck():
    t = DKT                                                   # CP-M11: 1.5 mm
    top = box(XB0, -HW_D, Z_TOP, L_BODY, 2 * HW_D, t)
    fl = box(XB0, HW_D - t, Z_TOP - DECK_FL + t, L_BODY, t, DECK_FL - t)
    s = top.fuse([fl, mirror_y(fl)]).removeSplitter()
    s, BENDS_OK["deck"] = FE.bend(s, [("x", (0, sy * HW_D, Z_TOP + t), (0, sy * (HW_D - t), Z_TOP), P["body_bend_r_mm"],
                                       None) for sy in (1, -1)], t)          # CP-E5b: real bends
    cuts = [cyl((x, sy * LIP_Y, Z_TOP - 1), (0, 0, 1), M3 / 2, t + 2) for x in LIP_X for sy in (1, -1)]
    cuts += [cyl((x, y, Z_TOP - 1), (0, 0, 1), d / 2, t + 2) for x, y, d in DECK_HOLES]
    cuts += [box(x0, y0, Z_TOP - 1, x1 - x0, y1 - y0, t + 2) for x0, x1, y0, y1 in DECK_WIN]
    return s.cut(cuts)


SIDE_WIN = [(-150.0, -50.0), (50.0, 150.0)]                   # tray side-wall windows in x (Design: lightening)
SIDE_WIN_Z = (24.0, 56.0)                                     # above the floor (CP-E2: MDD3A holes 4 mm clear)
_HT = P["elec"]["hatch"]                                     # CP-E2: the battery hatch opening replaces the rear window
DECK_WIN = [(_HT["opening_x"][0], _HT["opening_x"][1], -_HT["opening_hy"], _HT["opening_hy"]),
            (88.0, 128.0, -45.0, 45.0)]                       # deck windows: battery hatch; cables, access
DECK_HOLES = [(X_DIFF + sx * 12.0, sy * 12.0, M3) for sx in (-1, 1) for sy in (-1, 1)]   # differential bracket
DECK_HOLES += [(x, y, 6.0) for x, y in EL_INFO["hatch_screws"]]   # M4 rivnuts for the hatch's thumb screws
DECK_HOLES += [(x, y, M3) for x in (-160.0, -140.0, 140.0, 160.0) for y in (-60.0, -40.0, 40.0, 60.0)]  # sensor grid
DECK_HOLES += list(EL_INFO["deck_round_holes"])                # CP-V3a (D-042): the e-stop's 22.3 mm hole


def _yz_wall(x0, pts, t=AT):
    """A wall in a y-z plane: the polygon pts [(y, z)] extruded t along +x from x0."""
    w = Part.makePolygon([V(x0, y, z) for y, z in pts] + [V(x0, *pts[0])])
    return Part.Face(w).extrude(V(t, 0, 0))


def head(y_face, c):
    """CP-M3b (D-034): a U-channel head (5052, one blank): the web over the wheel (kingpin bearing seat), two side
    walls bent up along its edges, and on each wall's root a tab bent inward onto the arm's outer face (y_face),
    bolted through the arm in two rows. Replaces CP-E5's L head (its window and flat vertical leg failed the 3 g
    rule)."""
    kx = X_AX[c]
    r = HR
    ro = r + HT
    zt, z0, low = head_up(c), HEAD_TAB["z0"], Z_HEAD + HEAD_WALL_LOW
    y_w0 = y_face + 12.0                                      # the web starts past the tab bends
    web = box(kx - HEAD_HW, y_w0, Z_HEAD, 2 * HEAD_HW, HEAD_Y1 - y_w0, HT)
    prof = [(y_face, z0), (y_w0, z0), (y_w0, Z_HEAD), (HEAD_Y1, Z_HEAD), (HEAD_Y1, low),
            (y_face + ro + HEAD_WALL_TAPER, low), (y_face + ro, zt), (y_face, zt)]
    parts = []
    for sx in (-1, 1):
        x0 = kx + HEAD_HW - HT if sx > 0 else kx - HEAD_HW
        parts.append(_yz_wall(x0, prof, HT))
        xa, xb = sorted((kx + sx * HEAD_TAB["x_in"], kx + sx * HEAD_HW))
        parts.append(box(xa, y_face, z0, xb - xa, HT, zt - z0))
    s = web.fuse(parts).removeSplitter()
    bl = []
    for sx in (-1, 1):
        xo, xi = kx + sx * HEAD_HW, kx + sx * (HEAD_HW - HT)
        bl.append(("y", (xo, 0, Z_HEAD), (xi, 0, Z_HEAD + HT), r, None))
        bl.append(("z", (xo, y_face, 0), (xi, y_face + HT, 0), r, None))
    s, BENDS_OK[f"head_{kx:.0f}"] = FE.bend(s, bl, HT)
    cuts = [cyl((kx + dx, y_face - 1, z), (0, 1, 0), M3 / 2, HT + 2)
            for dx in (-HEAD_BOLT_DX, HEAD_BOLT_DX) for z in HEAD_ROWS(c)]
    cuts.append(cyl((kx, Y_W, Z_HEAD - 1), (0, 0, 1), BRG["D"] / 2, HT + 2))
    cuts += [cyl((kx + sx * HD["so_x"], Y_W + sy * HD["so_y"], Z_HEAD - 1), (0, 0, 1), M3 / 2, HT + 2)
             for sx in (-1, 1) for sy in (-1, 1)]
    cuts += [cyl((kx + sx * HD["lock_x"], Y_W, Z_HEAD - 1), (0, 0, 1), M3 / 2, HT + 2) for sx in (-1, 1)]
    cuts.append(rbox(kx - PK["head_hx"], kx + PK["head_hx"], y_face + PK["head_y0"], Y_W - PK["head_y1"],
                     Z_HEAD - 1, HT + 2))                     # CP-M5: the web window (CP-M4 map)
    return s.cut(cuts)


CB_MOT = KT - 6.0                                             # D-043: counterbore depth under the motor screws' heads


def knuckle(kx):
    """Bent part (5052): top plate over the tyre (kingpin), drop plate inboard of the wheel carrying the motor face.
    CP-M3b (D-035): 6 mm plate, 60 wide, one bend, no flanges (the 4 mm flanged knuckle failed at its reliefs)."""
    hw = KN["hw"]
    zb, zt = KN["z_bot"], Z_KN_TOP + KT
    top = box(kx - hw, Y_DROP, Z_KN_TOP, 2 * hw, KN["y_out"] - Y_DROP, KT)
    drop = box(kx - hw, Y_DROP, zb, 2 * hw, KT, zt - zb)
    s = top.fuse(drop).removeSplitter()
    s, BENDS_OK[f"knuckle_{kx:.0f}"] = FE.bend(s, [("x", (0, Y_DROP, zt), (0, Y_DROP + KT, Z_KN_TOP), KR, None)], KT)
    cuts = [cyl((kx, Y_W, Z_KN_TOP - 1), (0, 0, 1), 3.0, KT + 2)]   # CP-E5: 6H7 for the kingpin's M6 thread
    cuts += [cyl((kx + sx * HD["lock_x"], Y_W, Z_KN_TOP - 1), (0, 0, 1), M3 / 2, KT + 2) for sx in (-1, 1)]
    zc = Z_AX + MOT["shaft_offset"]
    cuts.append(cyl((kx, Y_DROP - 1, Z_AX), (0, 1, 0), MOT["boss_d"] / 2, KT + 2))   # 12H8 (CP-E3 J10, E5b)
    for i in range(MOT["face_holes"]):
        a = math.radians(30 + 60 * i)
        cuts.append(cyl((kx + MOT["face_circle_d"] / 2 * math.cos(a), Y_DROP - 1, zc + MOT["face_circle_d"] / 2 * math.sin(a)),
                        (0, 1, 0), M3 / 2, KT + 2))
        cuts.append(cyl((kx + MOT["face_circle_d"] / 2 * math.cos(a), Y_DROP + KT - CB_MOT, zc + MOT["face_circle_d"] / 2 *
                         math.sin(a)), (0, 1, 0), 3.25, CB_MOT + 1))   # D-043: 6.5 x 1 counterbore for the button head
    for z0, z1, xa, xb in ((*PK["kn_up"], PK["kn_rib"], PK["kn_up_hx"]), (*PK["kn_lo"], PK["kn_lo_x0"], PK["kn_hx"])):   # CP-M5 (CP-M4 map)
        if xb - xa < 0.5:
            continue                                         # D-043 (CP-V3c): that window closed
        for sx in (-1, 1):
            xs = sorted((kx + sx * xa, kx + sx * xb))
            c = Part.makeBox(xs[1] - xs[0], KT + 2, z1 - z0, V(xs[0], Y_DROP - 1, Z_AX + z0))
            c = c.makeFillet(POCKET_R, [e for e in c.Edges
                                        if abs(e.Vertexes[0].Point.y - e.Vertexes[1].Point.y) > 1e-6])
            cuts.append(c)
    return s.cut(cuts)


# ---------------------------------------------------------------- bought parts and the corner assembly
def motor(kx):
    return BP.motor(MOT, kx, Y_DROP, Z_AX)


def wheel(kx):
    return BP.wheel(P["wheel_shape"], kx, Y_W, Z_AX)


def hub(kx):
    # CP-M3b: the collar slides 2.2 mm further out on the shaft, clear of the motor screws' button heads (ISO 7380
    # M3 k 1.65) on the 6 mm knuckle's outer face
    h = dict(P["hub"], boss_gap=max(P["hub"]["boss_gap"], KT + 1.65 + 0.5 - MOT["boss_h"]))
    return BP.hub(h, MOT, kx, Y_DROP, Y_W - WW / 2, Y_W, Z_AX)


SB, IS = P["shoulder_bolt"], P["inner_stack"]


def shoulder_bolt(p, axis, l_sh):
    """ISO 7379: head, then the 8 mm shoulder (l_sh) from the head face, then the M6 thread. p = the head face."""
    ax = V(*axis)
    q = V(*p)
    head = Part.makeCylinder(SB["dk"] / 2, SB["k"], q - ax * SB["k"], ax)
    head = head.cut(Part.makeCylinder(SB["s"] * 0.577, 3.0, q - ax * SB["k"], ax))   # the socket (round here)
    sh = Part.makeCylinder(SB["d"] / 2, l_sh, q, ax)
    th = Part.makeCylinder(SB["thread"] / 2 * 0.95, SB["thread_l"], q + ax * l_sh, ax)
    return head.fuse([sh, th]).removeSplitter()


def inner_ring(c, axis, a, b):
    """An inner-ring spacer or shim (8.1 bore, 10 OD) from a to b along the axis through c."""
    i = {"y": 1, "z": 2}[axis]
    p, ax = list(c), [0, 0, 0]
    p[i], ax[i] = a, 1
    return cyl(tuple(p), tuple(ax), IS["spacer_od"] / 2, b - a).cut(cyl(tuple(p), tuple(ax), 4.05, b - a))


def kingpin(kx):
    """CP-E5 / CP-P1f: an ISO 7379 8 x 20 shoulder bolt, head up on the upper 608's inner ring (over a shim), down through
    both bearings and their 12 mm spacers onto the knuckle top, M6 through the knuckle's 6H7 hole, nut and washer below."""
    z_b_top = Z_KB1 + BRG["B"]                                # upper bearing's top face
    z_head = z_b_top + IS["kingpin_top"]
    pin = shoulder_bolt((kx, Y_W, z_head), (0, 0, -1), SB["kingpin_l"])
    wd, wt = SB["washer6"]
    z0 = Z_KN_TOP                                            # knuckle top plate underside
    nut = cyl((kx, Y_W, z0 - wt), (0, 0, 1), wd / 2, wt).fuse(
        FS._hex((kx, Y_W, z0 - wt), (0, 0, -1), SB["nut_s"], SB["nut_thin_m"])).removeSplitter()   # ISO 4035 thin nut (CP-M3b)
    rings = [inner_ring((kx, Y_W, 0), "z", Z_KN_FACE, Z_KB0), inner_ring((kx, Y_W, 0), "z", Z_KB0 + BRG["B"], Z_KB1)]
    if z_head - z_b_top > 0.05:                               # D-043: the head shim's nominal is 0 (chosen on assembly)
        rings.append(inner_ring((kx, Y_W, 0), "z", z_b_top, z_head))
    spacers = Part.makeCompound(rings)
    return pin, nut, spacers


def bogie_bolt():
    """CP-P1e: the turned bogie pivot bolt (A2), fixed in the front arm; returns it and its nuts and washer."""
    c, ax = (X_BOG, Z_BOG), (0, 1, 0)

    def seg(y0, y1, d):
        return cyl((c[0], y0, c[1]), ax, d / 2, y1 - y0)
    y_in = Y_FRONT - BH["washer"][1] - BH["nut_m"] - 2.0
    n0, n1 = BH["neck"]
    s = seg(y_in, Y_BFL, BH["thread"]).fuse([
        seg(Y_BFL, Y_BFL + BH["fl_rim"][1], 2 * BH["fl_r"]),   # the rim chamfered: 3 mm clear of the damper pin's end
        Part.makeCone(BH["fl_r"], BH["fl_rim"][0], BH["fl_t"] - BH["fl_rim"][1], V(c[0], Y_BFL + BH["fl_rim"][1], c[1]), V(*ax)),
        Part.makeCone(BH["root_r"], BH["neck_d"] / 2, n0 - Y_BFL - BH["fl_t"], V(c[0], Y_BFL + BH["fl_t"], c[1]), V(*ax)), seg(n0, n1, BH["neck_d"]),
        seg(n1, BH["collar_y0"], BH["d"]), seg(BH["collar_y0"], Y_BSEAT, BH["collar_d"]), seg(Y_BSEAT, Y_BHUB, BH["d"]),
        seg(Y_BHUB, Y_BOUT, BH["d"]), seg(Y_BOUT, Y_BEND, BH["thread"])])
    wd, wt = BH["washer"]
    bore = seg(0, 400, BH["thread"])
    nuts = Part.makeCompound([seg(Y_FRONT - wt, Y_FRONT, wd).cut(bore),
                              FS._hex((c[0], Y_FRONT - wt, c[1]), (0, -1, 0), BH["nut_s"], BH["nut_m"]).cut(bore),
                              FS._hex((c[0], Y_BOUT, c[1]), ax, BH["nut_s"], BH["thin_m"]).cut(bore)])
    return s, nuts


def bogie_bearings():
    """CP-P1e: two 6201 face to face in the rings, against the bogie plate (retaining compound)."""
    def ring(a):
        p = (X_BOG, a, Z_BOG)
        return cyl(p, (0, 1, 0), BBRG["D"] / 2, BBRG["B"]).cut(cyl(p, (0, 1, 0), BBRG["d"] / 2, BBRG["B"]))
    return ring(Y_BSEAT), ring(Y_BSEAT + BBRG["B"] + BH["gap"])       # D-043: 1 mm apart


def bearings(c, axis, face0, span):
    """CP-P1f: two 608 along the axis, undersides at face0 and span (retaining compound; inner rings on the spacers)."""
    i = {"y": 1, "z": 2}[axis]

    def seg(a, b, r):
        p, ax = list(c), [0, 0, 0]
        p[i], ax[i] = a, 1
        return cyl(tuple(p), tuple(ax), r, b - a)

    a, b = seg(face0, face0 + BRG["B"], BRG["D"] / 2), seg(span, span + BRG["B"], BRG["D"] / 2)
    bore = seg(face0 - 2, span + BRG["B"] + 2, BRG["d"] / 2)
    return a.cut(bore), b.cut(bore)


def pivot_bearings(y0, mid=0.0):
    """D-039 (reopened): two 61905 (no flange, no shoulder) face to face in the 18 mm hub from y0, outer rings flush
    with the hub's faces (retaining compound), inner rings clamped by the spacers on the tube."""
    def ring(a):
        return cyl((0, a, Z_ROCK), (0, 1, 0), PBRG["D"] / 2, PBRG["B"]).cut(
            cyl((0, a, Z_ROCK), (0, 1, 0), PBRG["d"] / 2, PBRG["B"]))
    return ring(y0), ring(y0 + PBRG["B"] + mid)               # mid: CP-P1f, a spacer between the inner rings


def pivot_ring(a, b):
    """D-039: an inner-ring spacer on the pivot tube (25.1 bore, 28 OD: the inner ring only) from y a to b."""
    return cyl((0, a, Z_ROCK), (0, 1, 0), PIV["ring_od"] / 2, b - a).cut(cyl((0, a, Z_ROCK), (0, 1, 0), 12.55, b - a))


def pivot_tube():
    r, ri = PSH["od"] / 2, PSH["od"] / 2 - PSH["wall"]
    t = cyl((0, Y_TUBE0, Z_ROCK), (0, 1, 0), r, Y_TUBE1 - Y_TUBE0).cut(
        cyl((0, Y_TUBE0 - 1, Z_ROCK), (0, 1, 0), ri, Y_TUBE1 - Y_TUBE0 + 2))
    groove = cyl((0, Y_CLIP, Z_ROCK), (0, 1, 0), r + 1, PSH["circlip_s"]).cut(
        cyl((0, Y_CLIP, Z_ROCK), (0, 1, 0), PSH["circlip_d2"] / 2, PSH["circlip_s"]))
    return t.cut(groove)


def pivot_grommets():
    """D-039: rubber edge grommets at both bore ends (18 mm hole, 1 mm lip over the tube end)."""
    r, ri, g = PSH["od"] / 2, PSH["od"] / 2 - PSH["wall"], PIV["grommet_t"]
    out = []
    for y_end, sg in ((Y_TUBE0, -1), (Y_TUBE1, 1)):
        lip = cyl((0, y_end if sg > 0 else y_end - g, Z_ROCK), (0, 1, 0), r, g)
        sleeve = cyl((0, y_end - 4.0 if sg > 0 else y_end, Z_ROCK), (0, 1, 0), ri, 4.0)
        out.append(lip.fuse(sleeve).cut(cyl((0, y_end - 6, Z_ROCK), (0, 1, 0), PIV["grommet_d"] / 2, 12)))
    return Part.makeCompound(out)


def servo_parts(kx, side_sign):
    """Servo turned over: spline down on the kingpin, body above the plate, offset toward the robot's centre."""
    cx = kx + side_sign * SRV["spline_off"]
    zs = Z_SPLATE + AT                                        # plate top
    z_face = zs - SRV["ear_from_spline_face"]                 # spline face (below the plate, through the cut-out)
    body = BP.servo(SRV, kx, cx, Y_W, z_face, side_sign)
    plate = servo_plate_local().copy()
    if side_sign < 0:
        plate = plate.mirror(V(0, 0, 0), V(1, 0, 0))
    plate.translate(V(cx, Y_W, Z_SPLATE))
    sos = [cyl((kx + sx * HD["so_x"], Y_W + sy * HD["so_y"], Z_HEAD + HT + PT), (0, 0, 1), 2.75, STANDOFF)
           for sx in (-1, 1) for sy in (-1, 1)]
    return {"servo": body, "servo_plate": plate, "standoffs": Part.makeCompound(sos)}


# D-051: how the servo turns the wheel. A bought 25-tooth disc on the spline (its centre screw from below), four flush M3 into
# a clamp, the clamp closed on the kingpin's round head by one M3. They steer with the knuckle.
SDISC, SCL = P["servo_disc"], P["steer_clamp"]
Z_SFACE = Z_SPLATE + AT - SRV["ear_from_spline_face"]         # the end of the servo's spline
Z_SDISC = Z_SFACE - SDISC["web"]                              # the disc's underside = the clamp's top face
Z_KHEAD = Z_KB1 + BRG["B"] + IS["kingpin_top"]                # the kingpin head's underside
Z_CL0 = Z_KHEAD + SCL["z0"]                                   # the clamp's lower end, clear of the bearing's outer ring
Z_CLK = Z_CL0 + SCL["grip_h"]                                 # the kerf between the clamp ring and its solid top
SDISC_XY = [(SDISC["hole_r"] * math.cos(math.radians(a)), SDISC["hole_r"] * math.sin(math.radians(a))) for a in (45, 135, 225, 315)]


def servo_disc(kx):
    c = (kx, Y_W)
    s = cyl((*c, Z_SDISC), (0, 0, 1), SDISC["d"] / 2, SDISC["t"]).fuse(
        cyl((*c, Z_SDISC), (0, 0, 1), SDISC["hub_d"] / 2, SDISC["h"]))
    cuts = [cyl((*c, Z_SFACE), (0, 0, 1), SDISC["bore"] / 2, SDISC["h"]), cyl((*c, Z_SDISC - 1), (0, 0, 1), M3 / 2, 3.0)]
    cuts += [cyl((kx + x, Y_W + y, Z_SDISC - 1), (0, 0, 1), M3 / 2, SDISC["t"] + 2) for x, y in SDISC_XY]
    return s.cut(cuts).removeSplitter()


def steer_clamp(kx):
    c, h = (kx, Y_W), Z_SDISC - Z_CL0
    r = SCL["d"] / 2
    s = cyl((*c, Z_CL0), (0, 0, 1), r, h)
    sx, zs = kx + SCL["screw_x"], Z_KHEAD + SCL["screw_z"]
    cuts = [cyl((*c, Z_CL0 - 1), (0, 0, 1), SCL["bore"] / 2, Z_CLK + SCL["kerf"] - Z_CL0 + 1),
            cyl((*c, Z_CL0 - 1), (0, 0, 1), SCL["access_d"] / 2, h + 2),                          # the centre screw's head and key
            box(kx, Y_W - SCL["slot"] / 2, Z_CL0 - 1, r + 1, SCL["slot"], Z_CLK - Z_CL0 + 1.5),   # the slit
            box(kx, Y_W - r - 1, Z_CLK, r + 1, 2 * r + 2, SCL["kerf"]),                           # the kerf: half the ring is free
            cyl((sx, Y_W, zs), (0, 1, 0), M3 / 2, r), cyl((sx, Y_W, zs), (0, -1, 0), M3_TAP / 2, r),
            cyl((sx, Y_W + SCL["face_y"], zs), (0, 1, 0), SCL["pocket_d"] / 2, r)]
    cuts += [cyl((kx + x, Y_W + y, Z_CLK + 0.5), (0, 0, 1), M3_TAP / 2, h) for x, y in SDISC_XY]
    return s.cut(cuts).removeSplitter()


def corner(c, y_face, steered):
    kx = X_AX[c]
    arm = {"head": head(y_face, c)}
    hd = head_doubler_local().copy()
    hd.translate(V(kx, Y_W, Z_HD_DBL))
    arm["head_doubler"] = hd
    pd = head_pad_local().copy()
    pd.translate(V(kx, Y_W, Z_HEAD + HT))
    arm["head_pad"] = pd
    b = bearings((kx, Y_W, 0), "z", Z_KB0, Z_KB1)
    arm["bearing_head_a"], arm["bearing_head_b"] = b
    if steered:
        arm.update(servo_parts(kx, 1 if c == "R" else -1))
    can, shaft = motor(kx)
    pin, nut, spc = kingpin(kx)
    knk = {"knuckle": knuckle(kx), "motor": can, "motor_shaft": shaft, "hub": hub(kx), "wheel": wheel(kx),
           "kingpin": pin, "kingpin_nut": nut, "spacer_kingpin": spc}
    if steered:
        knk.update(horn=servo_disc(kx), steer_clamp=steer_clamp(kx))
    return arm, knk


# ---------------------------------------------------------------- knee actuator, damper, sensor caps
def pin(pt, y0, y1, r=2.0):
    return cyl((pt[0], y0, pt[1]), (0, 1, 0), r, y1 - y0)


# CP-P1d: the knee actuator pins, turned steel (they are cantilevers): 8 mm in the arm, a 6 mm neck past the housing's
# inner face (the rear eye sits 4.2 mm off the housing), 4 mm only in the actuator's eye. Rear: through the arm plate
# and both tube walls; front: a flange and an M8 nut on the 4 mm lever, which is too thin to hold a plain pin square.
KP = {"d": 8.0, "neck_d": 6.0, "end_d": 4.0, "fl_d": 18.0, "fl_t": 3.0, "y_neck": Y_BAND_C - ACT["w_y"] / 2 - 0.5,
      "y_step": Y_BAND_C - ACT["eye_t"] / 2 - 0.5, "y_end": Y_BAND_C + ACT["w_y"] / 2 + 3.0, "rear_y0": Y_ROCK - 1.7,
      "front_y0": Y_FRONT - 9.9}


def knee_pin(pt, y0):
    return pin(pt, y0, KP["y_neck"], KP["d"] / 2).fuse([pin(pt, KP["y_neck"], KP["y_step"], KP["neck_d"] / 2),
                                                        pin(pt, KP["y_step"], KP["y_end"], KP["end_d"] / 2)])


def knee_end_spacer(pt):
    """7 mm tube on the 4 mm end: keeps the actuator's eye against the step, and the clip where pliers reach it."""
    a, b = Y_BAND_C + ACT["eye_t"] / 2 + 0.3, KP["y_end"] - 0.9
    return pin(pt, a, b, 3.5).cut(pin(pt, a - 1, b + 1, 2.1))


def along(p, q, s0, s1, w_plane, w_y, yc, rod_r=None):
    """A box (or a rod of radius rod_r) on the line p -> q (x-z points) from s0 to s1 mm along it, centred on y = yc."""
    dx, dz = q[0] - p[0], q[1] - p[1]
    ang = math.degrees(math.atan2(dz, dx))
    if rod_r:
        s = cyl((s0, yc, 0.0), (1, 0, 0), rod_r, s1 - s0)
    else:
        s = box(s0, yc - w_y / 2, -w_plane / 2, s1 - s0, w_y, w_plane)
    s.rotate(V(0, 0, 0), V(0, 1, 0), -ang)
    s.translate(V(p[0], 0, p[1]))
    return s


def tube_parts(key):
    """CP-M3c: one tube arm's parts (robot frame): the tube, its sandwich plates and the spacers inside it."""
    ta = TUBE_ARMS[key]
    p, q, (s0, s1), (D, W, t) = ta["p"], ta["q"], ta["s"], ta["sec"]
    y0, sd = ta["y0"], ta["side"]
    ya, yb = (y0, y0 + W) if sd > 0 else (y0 - W, y0)
    yc = (ya + yb) / 2
    off = ta.get("off", 0.0)
    pt, qt = sw_pt(p, q, 0.0, off), sw_pt(p, q, math.dist(p, q), off)
    tube = along(pt, qt, s0, s1, D, W, yc).cut(along(pt, qt, s0 - 1.0, s1 + 1.0, D - 2 * t, W - 2 * t, yc))
    out, spc = {}, []
    if key == "rocker":                                       # the knee pin runs through both tube walls
        tube = tube.cut(cyl((A_PT[0], ya - 1.0, A_PT[1]), (0, 1, 0), M8 / 2, W + 2.0))
    for j in ta["joints"]:
        js0, js1 = j["s"]
        w0, w1 = j["w"]
        holes = tube_bolt_holes(j["name"])
        loc = holes2d(strip2d(p, q, js0, js1, w0, w1, AT), holes, AT)
        flat_plate(j["name"], loc, AT, "alu", 2, holes)
        out[j["name"]] = to_xz(loc, yb if sd > 0 else ya - AT, AT)
        for a, b in j["bolts"]:
            x, z = sw_pt(p, q, a, b)
            spc.append(cyl((x, ya + t, z), (0, 1, 0), TUBE_SPC["od"] / 2, W - 2 * t).cut(
                cyl((x, ya + t - 1, z), (0, 1, 0), TUBE_SPC["id"] / 2, W - 2 * t + 2)))
    if key == "front_arm":                                    # CP-M3c run 2: outboard doubler at the bogie-end joint
        fb = FRONT_DBL_B
        holes = tube_bolt_holes("front_dbl_b")
        holes = holes + [(q[0], q[1], BH["thread"])]          # CP-P1e: on round the bogie bolt, under its flange
        loc = strip2d(p, q, fb["s"][0], fb["s"][1], fb["w"][0], fb["w"][1], AT).fuse([
            strip2d(p, q, fb["s"][1] - 1.0, math.dist(p, q), *fb["end_w"], AT), cyl((*q, 0), (0, 0, 1), HUB_R, AT)])
        loc = holes2d(loc.removeSplitter(), holes, AT)
        flat_plate("front_dbl_b", loc, AT, "alu", 2, holes)
        out["front_dbl_b"] = to_xz(loc, Y_FRONT + AT, AT)
    nm = tube_name(key)
    out[nm] = tube
    out[nm.replace("_tube", "_tsp")] = Part.makeCompound(spc)
    if key == "rocker":
        rr = ROCKER_ROOT
        holes = tube_bolt_holes("rocker_root")
        loc = strip2d(p, q, rr["s"][0], rr["s"][1], -rr["hw"], rr["hw"], AT)
        loc = loc.cut(cyl((p[0], p[1], -1), (0, 0, 1), rr["cut_r"], AT + 2)).removeSplitter()   # up to the hub ring
        loc = holes2d(loc, holes, AT)
        flat_plate("rocker_root", loc, AT, "alu", 2, holes)
        out["rocker_root"] = to_xz(loc, Y_ROCK - AT, AT)
    for tn, (k, c, ts0, hw) in TAILS.items():
        if k != key:
            continue
        kx = X_AX[c]
        holes = tube_bolt_holes(tn) + [(kx + dx, z, M3) for dx in (-HEAD_BOLT_DX, HEAD_BOLT_DX) for z in HEAD_ROWS(c)]
        loc = arm_pad(c)[0] if ts0 is None else strip2d(p, q, ts0, math.dist(p, q), -hw, hw, AT).fuse(arm_pad(c)[0])
        loc = loc.removeSplitter()
        loc = holes2d(loc, holes, AT)
        flat_plate(tn, loc, AT, "alu", 2, holes)
        out[tn] = to_xz(loc, ta["y0"] - 2 * AT, AT)
    return out


def actuator_parts(a, k):
    """L16 between the rear-arm pin a and the front-arm pin k (x-z, posed): body from the rear eye, rod to the front."""
    body, rod, L = BP.actuator(a, k, Y_BAND_C, ACT)
    return {"actuator": body, "actuator_rod": rod}, L
    # CP-V2b (D-041): the knee home switch (CP-H3) is gone: the actuator's own pot gives the knee position


def damper_parts(pa, pb):
    """Oil damper from the front-arm pin pa (body end) to the bogie pin pb (rod end)."""
    body, rod, L = BP.damper(pa, pb, Y_BAND_C, DMP)
    return {"damper": body, "damper_rod": rod}, L


def bogie_sensor_cap():
    """Printed cap on the bogie's outer hub with the AS5600 board inside; the magnet is glued on the end of the pivot
    bolt, which is fixed to the front arm: the board turns with the bogie around the magnet."""
    # CP-P1e: a base disc on the hub's outer ring (55 mm, 21 bore, clear of the inner ring), a round skirt over the thin
    # nut, then the board's box; the magnet sits on the bolt's end (2.5 mm, about 1 mm air gap)
    y0 = Y_BOUT + BH["thin_m"] + 1.0
    b = dict(P["as5600"], board_y=Y_BEND + 2.5 + 2.0 - y0)
    box_ = BP.sensor_cap(b, (X_BOG, Z_BOG), y0, math.degrees(math.atan2(_u[1], _u[0])), b["board_y"] + 1.6 + 1.5)

    def ring(a, c, r1):
        return cyl((X_BOG, a, Z_BOG), (0, 1, 0), r1, c - a).cut(cyl((X_BOG, a, Z_BOG), (0, 1, 0), 10.5, c - a))
    cap = ring(Y_BHUB, Y_BHUB + CAP_BASE, BH["hub_r"]).fuse([ring(Y_BHUB, y0 + 1.0, 12.5), box_])
    # M1 (E6_MANUFACTURING.md): since D-043 the outer bearing stands BH["gap"] proud of the ring, up to 0.36 more with
    # the parts' tolerances (E6_FITS.md): the base is relieved over it
    return cap.cut(cyl((X_BOG, Y_BHUB - 1.0, Z_BOG), (0, 1, 0), BBRG["D"] / 2 + 0.5, 1.0 + CAP_RELIEF)).removeSplitter()


CAP_BASE, CAP_RELIEF = 3.0, BH["gap"] + 0.5                   # M1: the bogie cap's base and its relief (1.5 mm left)
CAP_R = 13.0                                                  # clears the damper pin's nut at 17.5 mm


# ---------------------------------------------------------------- CP-E4: fasteners (fasteners.py draws them)
BAR_BOLT_L = 25.0                                             # M4: make_kit() checks that the kit picks this length
Z_BAR_BOLT = Z_TOP - FS.WASHER[4][1] + BAR_BOLT_L             # the pivot bolt's end, with the magnet on it
MAGNET_PTS = [(X_BOG, Y_BEND, Z_BOG), (X_DIFF, 0.0, Z_BAR_BOLT)]   # left bogie and the bar (A2 within 30)


def make_kit():
    """Every drawn fastener, left side at rest (the body both sides). Groups: body, rocker, front, bogie, kn_R, kn_F."""
    K = FS.Kit()
    zf, E = Z_FLOOR + ST, P["elec"]
    # ---- body: rocker blocks (into the 10 mm block, tapped), the stub-shaft nut and e-clip, both sides
    for sy in (1, -1):
        for bx, bz in BLOCK_PTS:                              # from outside, flush: the rear hub turns 2 mm away
            K.screw("body", "J01", (bx, sy * HW_B, Z_ROCK + bz), (0, -sy, 0), 3, 2 * ST, head="csk", flush=True,
                    end="alu", eng_avail=10.0, own=("tray", "wall_doubler", "rocker_block"),
                    clear_in=("tray", "wall_doubler"), what="rocker block to wall (countersunk from outside)")
        for x in BLOCK_FLOOR_X:                               # CP-P1d: flush under the belly, 4 mm of thread
            K.screw("body", "J01", (x, sy * BLOCK_SCREW_Y, Z_FLOOR), (0, 0, 1), 3, ST, head="csk", flush=True, end="alu",
                    eng_avail=6.0, own=("tray", "rocker_block"), clear_in=("tray",), what="post to floor (countersunk from below)")
        for x in BLOCK_LIP_X:                                 # CP-P1d: flush under the deck
            K.screw("body", "J01", (x, sy * BLOCK_SCREW_Y, Z_TOP), (0, 0, -1), 3, ST, head="csk", flush=True, end="alu",
                    eng_avail=10.0, own=("tray", "rocker_block"), clear_in=("tray",), what="post to lip (countersunk, under the deck)")
        for k in (-1, 1):                                     # CP-P1d: two M4 across the slit, heads on the jaw
            K.screw("body", "J02", (-BLOCK["x"] / 2, sy * (Y_BLOCK + BLOCK["y"] / 2 + k * PIV["pinch_dy"]),
                                    Z_ROCK + PIV["pinch_z"]), (1, 0, 0), 4, BLOCK["x"] / 2 + PIV["slit"] / 2, end="alu",
                    eng_avail=BLOCK["x"] / 2 - PIV["slit"] / 2, own=("rocker_block",),
                    what="pivot tube clamp (pinch bolt across the post's slit)")
        y_c = Y_CLIP if sy > 0 else -(Y_CLIP + PSH["circlip_s"])
        K.circlip("body", "J02", (0.0, y_c, Z_ROCK), (0, 1, 0), PSH["circlip_d2"], PSH["circlip_od"], PSH["circlip_s"],
                  own=("rocker_shaft",), what="pivot tube circlip over the front arm's spacer")
        for x in LIP_X:                                      # deck on M3 rivnuts in the lips (oblong across)
            K.screw("body", "J20", (x, sy * LIP_Y, Z_TOP + DKT), (0, 0, -1), 3, DKT + 0.8, head="button", end="rivnut",
                    eng_avail=5.0, own=("deck", "tray"), washer_head=False, what="deck to tray lip")   # CP-M2: no
                                                              # washer: the button head bears on the deck
        for i, x0 in enumerate(E["mdd3a"]["x"]):
            n = i + 1 if sy > 0 else i + 3
            y_mdd = sy * (HW_B - ST - E["mdd3a"]["standoff"] - E["mdd3a"]["t"])
            for hx in (-1, 1):
                for hz in (-1, 1):
                    q = (x0 + hx * E["mdd3a"]["holes"][0] / 2, E["mdd3a"]["z"] + hz * E["mdd3a"]["holes"][1] / 2)
                    own = (f"mdd3a_{n}", f"standoffs_mdd3a_{n}", "tray")
                    K.screw("body", "J26", (q[0], y_mdd, q[1]), (0, sy, 0), 3, E["mdd3a"]["t"], head="button",
                            end="standoff", eng_avail=3.0, own=own, washer_head=False, what="motor driver to standoff")
                    K.screw("body", "J26", (q[0], sy * HW_B, q[1]), (0, -sy, 0), 3, ST, head="button", end="standoff",
                            eng_avail=E["mdd3a"]["standoff"] - 2.5, own=own, washer_head=False,
                            what="standoff to the side wall")   # CP-M2: the F-F standoff is threaded through; the
                                                              # driver's M3 x 4 takes 2.4 of its 6 mm, the wall side 3.0
    # ---- differential bracket (from under the deck, tapped) and the bar's pivot bolt (from below, nyloc on the bar)
    for sx in (-1, 1):
        for sy in (-1, 1):
            K.screw("body", "J17", (X_DIFF + sx * 12.0, sy * 12.0, Z_TOP), (0, 0, 1), 3, DKT, head="button", end="alu",
                    eng_avail=DIFF_BRK_H, own=("deck", "diff_bracket"), what="differential bracket to deck")
    # M2, M3 (E6_MANUFACTURING.md): through the deck, threaded in the bracket (so the bolt and its magnet stand still while
    # the bar turns), the nyloc only sets the bar's play
    L = K.screw("body", "J16", (X_DIFF, 0.0, Z_TOP), (0, 0, 1), 4, DKT + DIFF_BRK_H + 2.0 + AT, end="nyloc",
                own=("deck", "diff_bracket", "diff_bar"), clear_in=("deck",), what="balance-bar pivot bolt", a2=True)
    assert L == BAR_BOLT_L, f"the pivot bolt is now {L} mm: set BAR_BOLT_L, the sensor cap follows it"
    # ---- floor boards: screws up into the standoffs from under the floor, and down through each board
    zd = zf + E["drive"]["standoff"]
    zs = zf + E["shelf"]["standoff"]
    zc = zs + E["shelf"]["t"] + E["carrier"]["standoff"]
    sets = [("J24", [(E["drive"]["x"] + sx * E["drive"]["holes"][0] / 2, sy * E["drive"]["holes"][1] / 2)
                     for sx in (-1, 1) for sy in (-1, 1)], Z_FLOOR, ST, zd + 1.6, 1.6, 4.0,
             ("drive_board", "standoffs_drive", "tray"), "drive board"),
            ("J25", [(x, sy * E["shelf"]["leg_y"]) for x in E["shelf"]["leg_x"] for sy in (-1, 1)], Z_FLOOR, ST,
             zs + E["shelf"]["t"], E["shelf"]["t"], 6.0, ("elec_shelf", "standoffs_shelf", "tray"), "shelf"),
            ("J25", [(E["carrier"]["x"] + sx * E["carrier"]["holes"][0] / 2, sy * E["carrier"]["holes"][1] / 2)
                     for sx in (-1, 1) for sy in (-1, 1)], zs, E["shelf"]["t"], zc + 1.6, 1.6, 4.0,
             ("brain", "standoffs_brain", "elec_shelf"), "brain carrier")]
    for j, pts, z_lo, t_lo, z_hi, t_hi, eng, own, what in sets:
        for x, y in pts:
            K.screw("body", j, (x, y, z_lo), (0, 0, 1), 3, t_lo, head="button", end="standoff", eng_avail=eng, own=own,
                    what=f"{what} standoff, from below")
            K.screw("body", j, (x, y, z_hi), (0, 0, -1), 3, t_hi, head="button", end="standoff", eng_avail=eng, own=own,
                    washer_head=False, what=f"{what} to standoff")
    for sy in (1, -1):                                        # CP-P3 (D-039): the inline-plug brackets
        for x, y in PLUG_BR["screws_xy_mm"]:
            K.screw("body", "J29", (x, sy * y, Z_FLOOR), (0, 0, 1), 3, ST + PLUG_BR["foot_t_mm"], head="button",
                    end="nyloc", own=("plug_bracket", "tray"), clear_in=("tray",), washer_head=False,
                    what="plug bracket to floor, from below")
    ht = E["hatch"]
    for x, y in EL_INFO["hatch_screws"]:
        K.screw("body", "J21", (x, y, Z_TOP + DKT + ht["t"]), (0, 0, -1), 4, ht["t"] + DKT, head="button", end="rivnut",
                eng_avail=6.0, washer_head=False, own=("deck_hatch", "deck"), what="hatch thumb screw (DIN 464 M4)")
    # ---- arms: doublers (countersunk, tapped into the arm), heads (bolt + nyloc), knee and damper pins (e-clips)
    # D-039 (reopened): the hub rings, countersunk from the hub's outer face, tapped in the ring (flush: the tip stays
    # inside the ring, the other hub turns 1 mm away)
    for grp, j, y_out, stack, ring_t, own, clr, what in (
            ("rocker", "J03", Y_ROCK + 2 * AT, 2 * AT, PG["rear_ring"], ("rocker", "rocker_doubler", "rocker_ring"),
             ("rocker", "rocker_doubler"), "rear doubler and arm to hub ring (countersunk)"),
            ("front", "J04", Y_FRONT + 2 * AT, 2 * AT, PG["front_ring"], ("front_arm", "front_doubler", "front_ring"),
             ("front_arm", "front_doubler"), "front doubler and arm to hub ring (countersunk)")):
        for x, z, _d in ring_holes(grp, 0.0):
            K.screw(grp, j, (x, y_out, z), (0, -1, 0), 3, stack, head="csk", flush=True, end="alu",
                    eng_avail=min(ring_t, 8.0), own=own, clear_in=clr, what=what,
                    a2=any(math.dist((x, y_out, z), m) < 30 for m in MAGNET_PTS))
    for x, z, _d in bogie_ring_holes(0.0):                    # CP-P1e: from inside, flush, through one ring into the other
        K.screw("bogie", "J05", (x, Y_BOGIE, z), (0, 1, 0), 3, AT + BH["ring_t"], head="csk", flush=True, end="alu",
                eng_avail=BH["ring_t"], own=("bogie", "bogie_ring_in", "bogie_ring_out"), clear_in=("bogie", "bogie_ring_in"),
                what="bogie arm and inner ring to outer ring (countersunk)", a2=True)
    for grp, j, c, y_out, arm in (("rocker", "J06", "R", Y_ROCK + 2 * AT, "rocker"),
                                  ("bogie", "J07", "M", Y_BOGIE + 2 * AT, "bogie"),
                                  ("bogie", "J07", "F", Y_BOGIE + 2 * AT, "bogie")):
        for dx in (-HEAD_BOLT_DX, HEAD_BOLT_DX):
            for z in HEAD_ROWS(c):                            # CP-M3b: two rows through the head's tabs
                K.screw(grp, j, (X_AX[c] + dx, y_out, z), (0, -1, 0), 3, 2 * AT, end="nyloc",
                        own=(f"head_{c}", arm), clear_in=(f"head_{c}", arm), what=f"corner head {c} to arm")
    for grp, c, steered in (("rocker", "R", True), ("bogie", "M", False), ("bogie", "F", True)):
        kx = X_AX[c]
        for sx in (-1, 1):
            for sy in (-1, 1):
                p = (kx + sx * HD["so_x"], Y_W + sy * HD["so_y"], Z_HD_DBL)
                own = (f"head_doubler_{c}", f"head_{c}", f"head_pad_{c}") + ((f"standoffs_{c}",) if steered else ())
                K.screw(grp, "J08", p, (0, 0, 1), 3, SEAT, head="csk", flush=True,
                        end="standoff" if steered else "nyloc",
                        eng_avail=6.0, own=own, clear_in=(f"head_doubler_{c}", f"head_{c}", f"head_pad_{c}"),
                        what=f"head doubler {c} (countersunk from below)")
        if not steered:                                      # the middle corner is locked: 2 bolts through the knuckle
            for sx in (-1, 1):
                K.screw(grp, "J09", (kx + sx * HD["lock_x"], Y_W, Z_KN_TOP), (0, 0, 1), 3, KT + 3.0 + SEAT, end="nyloc",
                        own=(f"knuckle_{c}", f"head_doubler_{c}", f"head_{c}", f"head_pad_{c}"),
                        what="middle corner lock bolt (3 mm spacer)")
        else:
            zp = Z_SPLATE + AT
            cx = kx + (1 if c == "R" else -1) * SRV["spline_off"]
            for sx in (-1, 1):
                for sy in (-1, 1):
                    K.screw(grp, "J13", (kx + sx * HD["so_x"], Y_W + sy * HD["so_y"], zp), (0, 0, -1), 3, AT,
                            head="button", end="standoff", eng_avail=6.0, own=(f"servo_plate_{c}", f"standoffs_{c}"),
                            what=f"servo plate {c} to standoff")
                    K.screw(grp, "J13", (cx + sx * SRV["ear_hole_pitch"] / 2, Y_W + sy * SRV["ear_hole_dy"] / 2,
                                         zp + SRV["ear_t"]), (0, 0, -1), 4, SRV["ear_t"], end="alu",
                            eng_avail=AT + 3.0, own=(f"servo_{c}", f"servo_plate_{c}"),
                            what=f"servo {c} ear (servo plate tapped M4)")
            kg, jt = f"kn_{c}", "J38"                        # D-051: servo disc, steering clamp
            for x, y in SDISC_XY:
                K.screw(kg, jt, (kx + x, Y_W + y, Z_SDISC + SDISC["t"]), (0, 0, -1), 3, SDISC["t"], head="csk", flush=True,
                        end="alu", eng_avail=Z_SDISC - Z_CLK - SCL["kerf"], own=(f"horn_{c}", f"steer_clamp_{c}"),
                        what=f"servo disc {c} to clamp")
            K.screw(kg, jt, (kx, Y_W, Z_SDISC), (0, 0, 1), 3, SDISC["web"], head="button", end="steel", eng_avail=6.0,
                    washer_head=False, own=(f"horn_{c}", f"servo_{c}"), what=f"servo disc {c} centre screw (comes with the servo)")
            K.screw(kg, jt, (kx + SCL["screw_x"], Y_W + SCL["face_y"], Z_KHEAD + SCL["screw_z"]), (0, -1, 0), 3,
                    SCL["face_y"] + SCL["slot"] / 2, end="alu", eng_avail=7.5, washer_head=False,
                    own=(f"steer_clamp_{c}",), what=f"steering clamp screw {c}")
    # CP-P1d: the stepped knee pins: a clip on the 8 mm body inside the rear arm, a nut inside the front arm (its flange
    # outside), and a 3.2 clip on each 4 mm end
    own_r = ("pin_knee_rear", "rocker", "spacer_knee_rear", "actuator")
    own_f = ("pin_knee_front", "front_arm", "spacer_knee_front", "actuator_rod")
    K.eclip("rocker", "J14", (A_PT[0], Y_ROCK - 0.9, A_PT[1]), (0, 1, 0), 6, own=own_r, what="rear knee pin e-clip, inside")
    K.nut("front", "J14", (K_PT[0], Y_FRONT, K_PT[1]), (0, -1, 0), 8, own=own_f, what="front knee pin nut (M8)")
    for grp, pt, own in (("rocker", A_PT, own_r), ("front", K_PT, own_f)):
        K.eclip(grp, "J14", (pt[0], KP["y_end"] - 0.8, pt[1]), (0, 1, 0), 3.2, own=own, what="pin e-clip")
    for grp, j, pt, y0, y1, own in (("front", "J15", PA_PT, Y_FRONT - 1.5, Y_BAND_C + DMP["body_d"] / 2 + 2.0,
                                     ("pin_damper_top", "front_arm", "damper")),
                                    ("bogie", "J15", PB_PT, Y_PB0 + 0.5, None,
                                     ("pin_damper_bottom", "bogie", "damper_rod"))):
        for y in (y0 + 0.2,) + (() if y1 is None else (y1 - 0.8,)):   # CP-P1e: the bottom pin is screwed in the plate
            K.eclip(grp, j, (pt[0], y, pt[1]), (0, 1, 0), 3.2, own=own, what="pin e-clip")
    # ---- bogie bolt: head inside the front arm, nut outside it; the bogie kept on it by an e-clip
    # ---- CP-E5: the shoulder bolts are drawn as parts (bogie_bolt, kingpin); listed here for the hardware list
    base = {"stack_mm": None, "end": "nut", "engagement_mm": None, "ok": True, "washers": 0, "washer": None,
            "head_p": [X_BOG, Y_BHUB, Z_BOG], "axis": [0, -1, 0]}
    K.rows.append(dict(base, joint="J05", group="front", what="bogie pivot bolt, turned (drawn as bogie_bolt)",
                       item="Turned bogie bolt 12 x 75 (titanium grade 5, Ti-6Al-4V; anti-seize on the thread, D-043)", a2=True, own=["bogie_bolt", "front_arm"], nut="ISO 4032 M10",
                       washers=1, washer="ISO 7089 10"))
    K.rows.append(dict(base, joint="J05", group="front", what="bogie bearings' outer nut (drawn in bogie_nut)",
                       item="ISO 4035 M10 (A2)", a2=True, own=["bogie_bolt", "bearing_bogie_b"], nut=None))
    for c, grp in (("R", "kn_R"), ("M", "bogie"), ("F", "kn_F")):
        K.rows.append(dict(base, joint="J09", group=grp, what=f"kingpin {c} shoulder bolt (drawn as kingpin)",
                           item="ISO 7379 8 x 20", a2=False, own=[f"kingpin_{c}", f"knuckle_{c}"], nut="ISO 4035 M6",
                           washers=1, washer="ISO 7089 6", head_p=[X_AX[c], Y_W, 0.0], axis=[0, 0, -1]))
    # ---- motors on the knuckles: 6 button screws, no washer (the face holes are 3 mm deep)
    zm = Z_AX + MOT["shaft_offset"]
    for grp, c in (("kn_R", "R"), ("bogie", "M"), ("kn_F", "F")):
        for i in range(MOT["face_holes"]):
            a = math.radians(30 + 60 * i)
            K.screw(grp, "J10", (X_AX[c] + MOT["face_circle_d"] / 2 * math.cos(a), Y_DROP + KT - CB_MOT,
                                 zm + MOT["face_circle_d"] / 2 * math.sin(a)), (0, -1, 0), 3, KT - CB_MOT, head="button",
                    end="steel", eng_avail=MOT["hole_depth"], washer_head=False, own=(f"knuckle_{c}", f"motor_{c}"),
                    clear_in=(f"knuckle_{c}",), what=f"motor {c} to knuckle")
    # ---- CP-M3c: tube joints (M4, nyloc; the front arm's countersunk from the inner sandwich plate, plain nut outside)
    for key, ta in TUBE_ARMS.items():
        grp, tn, W = ta["group"], tube_name(key), ta["sec"][1]
        for jn in ta["joints"]:
            parts = (jn["name"], tn, ta["plate"]) + jn["extra"]
            stack = 2 * AT + W + AT * len(jn["extra"])
            for a, b in jn["bolts"]:
                x, z = sw_pt(ta["p"], ta["q"], a, b)
                if jn["head_y"] is None:                      # front arm: from the inner sandwich plate's face
                    K.screw(grp, "J16", (x, ta["y0"] - W - AT, z), (0, 1, 0), 4, stack, head="csk", end="nut",
                            own=parts, clear_in=parts, what=f"{key} tube joint (countersunk)")
                else:
                    K.screw(grp, "J16", (x, jn["head_y"], z), (0, 1, 0), 4, stack, head="button", end="nyloc",
                            own=parts, clear_in=parts, what=f"{key} tube joint")
    ta = TUBE_ARMS["rocker"]
    for a, b in ROCKER_ROOT["bolts"]:
        x, z = sw_pt(ta["p"], ta["q"], a, b)
        own = ("rocker_root", "rocker", "rocker_doubler")
        K.screw("rocker", "J16", (x, Y_ROCK - AT, z), (0, 1, 0), 4, 3 * AT, head="button", end="nyloc", own=own,
                clear_in=own, what="rear arm root doubler")
    return K


KIT = make_kit()


def kit_cuts(parts):
    """Cut the CP-E3 clearance holes (3.4 / 4.5) through the parts each screw clamps (parts keyed by name)."""
    for names, cutter in KIT.cuts:
        for n in names:
            if n in parts:
                parts[n] = parts[n].cut(cutter)
    return parts


# ---------------------------------------------------------------- one side (left; the right is its mirror)
def left_side():
    """Groups, each a rigid set: rocker (rear arm and its corner head), front (front arm, bogie bolt), bogie (bogie,
    middle corner, front corner head), knuckles R and F. Knee and damper parts are made per pose."""
    rocker = {"rocker": to_xz(rocker_local(), Y_ROCK, AT)}
    d = doubler_local("rocker_doubler", 0.0, Z_ROCK, (200, 270, 340), 2, ext=("rocker", ROCKER_DBL_EXT, ROCKER_ROOT["hw"]),
                      pivot=True)
    rocker["rocker_doubler"] = to_xz(d, Y_ROCK + AT, AT)
    rocker["rocker_ring"] = to_xz(ring_local("rocker_ring", "rocker", PG["rear_ring"]), Y_RHUB, PG["rear_ring"])
    rocker["bearing_rocker_a"], rocker["bearing_rocker_b"] = pivot_bearings(Y_RHUB)
    rocker["horn_ball"] = BP.ball_stud(P["rod_end"], (0, Y_LINK, Z_LINK), (0, -1, 0), Y_ROCK - Y_LINK)
    rocker["pin_knee_rear"] = knee_pin(A_PT, KP["rear_y0"])
    _yt = TUBE_ARMS["rocker"]["y0"]                           # CP-M3c: a crush spacer inside the tube, a short one
    _W, _t = TUBE_ARMS["rocker"]["sec"][1:]                   # from the tube to the actuator's eye
    rocker["spacer_knee_rear"] = Part.makeCompound([
        pin(A_PT, _yt + _t, _yt + _W - _t, 6.0).cut(pin(A_PT, _yt, _yt + _W, 4.1)),
        pin(A_PT, _yt + _W, KP["y_neck"], 6.0).cut(pin(A_PT, _yt + _W - 1, Y_BAND_C, 4.1)), knee_end_spacer(A_PT)])
    rocker.update(tube_parts("rocker"))
    arm_r, kn_r = corner("R", Y_ROCK + AT, True)
    rocker.update({f"{k}_R": v for k, v in arm_r.items()})

    front = {"front_arm": to_xz(front_arm_local(), Y_FRONT, AT)}
    fd = doubler_local("front_doubler", 0.0, Z_ROCK, FRONT_DBL_ANG, 2, ext=("front_arm", FRONT_DBL_EXT, 24.0), pivot=True)
    front["front_doubler"] = to_xz(fd, Y_FRONT + AT, AT)
    front["front_ring"] = to_xz(ring_local("front_ring", "front", PG["front_ring"]), Y_FHUB, PG["front_ring"])
    front["bearing_front_a"], front["bearing_front_b"] = pivot_bearings(Y_FHUB, PG["front_mid"])
    front["bogie_bolt"], front["bogie_nut"] = bogie_bolt()    # CP-P1e
    front.update(tube_parts("front_arm"))
    front["pin_knee_front"] = knee_pin(K_PT, KP["front_y0"]).fuse(
        pin(K_PT, Y_FRONT + AT, Y_FRONT + AT + KP["fl_t"], KP["fl_d"] / 2))
    front["spacer_knee_front"] = knee_end_spacer(K_PT)
    front["pin_damper_top"] = pin(PA_PT, Y_FRONT - 1.5, Y_BAND_C + DMP["body_d"] / 2 + 2.0)   # CP-E4: +1 for its e-clip

    bogie = {"bogie": to_xz(bogie_local(), Y_BOGIE, AT)}
    bogie["bogie_ring_in"] = to_xz(bogie_ring_local("bogie_ring_in", M3), Y_BSEAT, BH["ring_t"])
    bogie["bogie_ring_out"] = to_xz(bogie_ring_local("bogie_ring_out", M3_TAP), Y_BSEAT + BH["ring_t"], BH["ring_t"])
    bogie["bearing_bogie_a"], bogie["bearing_bogie_b"] = bogie_bearings()
    # CP-P1e: screwed M4 into the plate, flush under the bearing, an 8 mm flange against the plate's inner face
    bogie["pin_damper_bottom"] = pin(PB_PT, Y_PB0, Y_BSEAT).fuse(
        pin(PB_PT, Y_BOGIE - 1.5, Y_BOGIE, 4.0))
    bogie["sensor_cap_bogie"] = bogie_sensor_cap()
    bogie.update(tube_parts("bogie_m"))
    bogie.update(tube_parts("bogie_f"))
    arm_m, kn_m = corner("M", Y_BOGIE + AT, False)
    bogie.update({f"{k}_M": v for k, v in arm_m.items()})
    bogie.update({f"{k}_M": v for k, v in kn_m.items()})          # middle corner locked: rides with the bogie
    arm_f, kn_f = corner("F", Y_BOGIE + AT, True)
    bogie.update({f"{k}_F": v for k, v in arm_f.items()})
    kn_r, kn_f = {f"{k}_R": v for k, v in kn_r.items()}, {f"{k}_F": v for k, v in kn_f.items()}
    out = []
    for g, d in (("rocker", rocker), ("front", front), ("bogie", bogie), ("kn_R", kn_r), ("kn_F", kn_f)):
        d = kit_cuts(d)                                       # CP-E4: clearance holes, then the fasteners themselves
        d.update({f"fast_{g}_{j}": v for j, v in KIT.groups.get(g, {}).items() for v in [Part.makeCompound(v)]})
        out.append(d)
    return tuple(out)


def pose_side(rocker, front, bogie, kn_r, kn_f, phi=0.0, knee=0.0, beta=0.0, sig=0.0):
    """Left side posed: rear arm phi (deg about +y, FreeCAD sense, as CP-R6), knee (deg, x-z counter-clockwise),
    bogie beta (deg about +y against the front arm), steering sig. Returns the groups plus the knee and damper parts."""
    pr = rot((0, 0, Z_ROCK), (0, 1, 0), phi)
    pf = pr.multiply(knee_pl(knee))
    pb = pf.multiply(rot((X_BOG, 0, Z_BOG), (0, 1, 0), beta))
    R = {k: _tf(v, pr) for k, v in rocker.items()}
    F = {k: _tf(v, pf) for k, v in front.items()}
    B = {k: _tf(v, pb) for k, v in bogie.items()}
    KR = {k: _tf(v, pr.multiply(rot((X_AX["R"], Y_W, 0), (0, 0, 1), sig))) for k, v in kn_r.items()}
    KF = {k: _tf(v, pb.multiply(rot((X_AX["F"], Y_W, 0), (0, 0, 1), sig))) for k, v in kn_f.items()}

    def xz(pl, p):
        q = pl.multVec(V(p[0], 0, p[1]))
        return (q.x, q.z)
    act, la = actuator_parts(xz(pr, A_PT), xz(pf, K_PT))
    dmp, ld = damper_parts(xz(pf, PA_PT), xz(pb, PB_PT))
    return R, F, B, KR, KF, act, dmp, la, ld


def body_parts():
    b = {"tray": tray(), "deck": deck()}
    wd = to_xz(wall_doubler_local(), HW_B - ST - ST, ST)
    blk = to_xz(block_local(), Y_BLOCK, BLOCK["y"])
    shaft = pivot_tube()                                      # D-039: 25 x 2 hollow shaft, clamped in the block
    grom = pivot_grommets()
    for side, f in (("L", lambda s: s), ("Rt", mirror_y)):
        b[f"wall_doubler_{side}"] = f(wd)
        b[f"rocker_block_{side}"] = f(blk)
        b[f"rocker_shaft_{side}"] = f(shaft)
        b[f"pivot_grommet_{side}"] = f(grom)
    brk = box(X_DIFF - 18.0, -18.0, Z_TOP + DKT, 36.0, 36.0, DIFF_BRK_H)   # M3: M4 thread in the middle, 4 x M3
    b["diff_bracket"] = brk.cut([cyl((X_DIFF + dx, dy, Z_TOP + DKT - 1.0), (0, 0, 1), d / 2, DIFF_BRK_H + 2.0)
                                 for dx, dy, d in [(0.0, 0.0, M4_TAP)] + [(sx * 12.0, sy * 12.0, M3_TAP)
                                                                           for sx in (-1, 1) for sy in (-1, 1)]])
    # CP-E5: inner-ring spacers on each stub shaft: block -> rear arm bearing, and between the rear and front arm pairs
    sp = Part.makeCompound([pivot_ring(a, c) for a, c in PIVOT_SPACERS])   # D-039: block / knee / circlip spacers
    b["spacer_shaft_L"], b["spacer_shaft_Rt"] = sp, mirror_y(sp)
    b["plug_bracket_L"], b["plug_bracket_Rt"] = PLUG_L_PARTS[0], mirror_y(PLUG_L_PARTS[0])   # CP-P3 (D-039)
    b["inline_plugs_L"], b["inline_plugs_Rt"] = PLUG_L_PARTS[1], PLUG_R_PLUGS
    b.update(EL_PARTS)                                        # CP-E2: boards, drivers, packs, tray, hatch, switches
    for n in list(b):                                         # CP-E4: clearance and oblong holes, then the fasteners
        for names, cutter in KIT.cuts + BODY_SLOTS:
            if base_name_side(n) in names and b[n].BoundBox.intersect(cutter.BoundBox):
                b[n] = b[n].cut(cutter)
    b.update({f"fast_body_{j}": Part.makeCompound(v) for j, v in KIT.groups.get("body", {}).items()})
    return b


def base_name_side(n):
    return n[:-2] if n.endswith("_L") else n[:-3] if n.endswith("_Rt") else n


def _body_slots():
    """CP-E3 oblong holes in the body parts (float joints): (part names, cutter)."""
    E, out = P["elec"], []
    up = (0, 0, 1)
    for x in LIP_X:                                           # deck: across the robot (two bends to take up)
        for sy in (1, -1):
            out.append((("deck",), FS.stadium((x, sy * LIP_Y, Z_TOP - 1), up, 3.4, 4.8, (0, 1, 0), DKT + 2)))
    for x, y in FLOOR_HOLES[:8]:                              # drive standoffs, shelf legs: along x
        out.append((("tray",), FS.stadium((x, y, Z_FLOOR - 1), up, 3.4, 3.8, (1, 0, 0), ST + 2)))
    c = E["carrier"]
    zs = Z_FLOOR + ST + E["shelf"]["standoff"]
    for sx in (-1, 1):
        for sy in (-1, 1):
            out.append((("elec_shelf",), FS.stadium((c["x"] + sx * c["holes"][0] / 2, sy * c["holes"][1] / 2, zs - 1),
                                                    up, 3.4, 3.8, (1, 0, 0), E["shelf"]["t"] + 2)))
    for x, sy, z in EL_INFO["wall_holes"]:                    # motor drivers: along x
        out.append((("tray",), FS.stadium((x, sy * (HW_B + 1), z), (0, -sy, 0), 3.4, 3.8, (1, 0, 0), ST + 2)))
    for sx in (-1, 1):
        for sy in (-1, 1):
            out.append((("deck",), FS.stadium((X_DIFF + sx * 12.0, sy * 12.0, Z_TOP - 1), up, 3.4, 3.8, (1, 0, 0),
                                              DKT + 2)))
    return out


BODY_SLOTS = _body_slots()


# ---------------------------------------------------------------- poses
def _tf(s, pl):
    c = s.copy()
    c.Placement = pl.multiply(c.Placement)
    return c


def rot(center, axis, deg):
    return App.Placement(V(0, 0, 0), App.Rotation(V(*axis), deg), V(*center))


def diff_parts(phi_l):
    """Bar yaw and the two links for a left rocker angle phi_l (the right rocker turns -phi_l, mirror image).
    Rest: horn balls at (0, +/-Y_LINK), bar-end balls at (X_DIFF, +/-Y_LINK); links along x. The bar turns about the
    vertical bolt at (X_DIFF, 0) so that each end follows its horn in x."""
    dz = Z_LINK - Z_ROCK
    tip = {sg: V(sg * dz * math.sin(math.radians(phi_l)), sg * Y_LINK, Z_ROCK + dz * math.cos(math.radians(phi_l)))
           for sg in (1, -1)}                                 # +Y rotation moves the horn tip toward +x
    psi = -math.asin(max(-1.0, min(1.0, tip[1].x / Y_LINK)))
    bar = diff_bar_local().copy()
    bar.translate(V(X_DIFF, 0, Z_BAR))
    bar.rotate(V(X_DIFF, 0, 0), V(0, 0, 1), math.degrees(psi))
    # printed cap on the bar over its bolt (AS5600 inside; the magnet on the fixed bolt's top)
    # M4 (E6_MANUFACTURING.md): the bolt's end stood in the cap's roof. The cap now follows the bolt: 2.5 mm magnet, 1 mm
    # of air, the 1 mm chip, the board, a 1.5 mm roof; open below, so the board goes in from the bar's side
    A5, z0 = P["as5600"], Z_BAR + AT
    zb = Z_BAR_BOLT + 2.5 + 1.0 + 1.0                             # the board's underside
    cap = cyl((X_DIFF, 0, z0), (0, 0, 1), 15.0, zb + A5["board_t"] + A5["wall"] - z0)   # 24.1 mm board diagonal inside
    bl, bw = A5["board_l"], A5["board_w"]                         # (its pocket is wide enough for the bolt's nyloc)
    cap = cap.cut(box(X_DIFF - bl / 2 - 0.2, -bw / 2 - 0.2, z0 - 1, bl + 0.4, bw + 0.4, zb + A5["board_t"] + 1 - z0))
    cap = cap.fuse([box(X_DIFF - bl / 2 - 0.2, -bw / 2 - 0.2, zb, bl + 0.4, bw + 0.4, A5["board_t"]),
                    box(X_DIFF - 2.5, -2.0, zb - 1.0, 5.0, 4.0, 1.0)]).removeSplitter()
    out, lens = {"diff_bar": bar, "sensor_cap_diff": cap}, []
    for sg, tag in ((1, "L"), (-1, "Rt")):
        end = V(X_DIFF - sg * Y_LINK * math.sin(psi), sg * Y_LINK * math.cos(psi), Z_LINK)
        d = end.sub(tip[sg])
        lens.append(d.Length)
        u = V(d.x, d.y, d.z).normalize()
        hax = V(0, -sg, 0)                                    # horn stud along -y (left), +y (right)
        out[f"link_{tag}"] = BP.link(P["rod_end"], tip[sg], end, (hax.x, hax.y, hax.z), (0, 0, 1))
        out[f"bar_ball_{tag}"] = BP.ball_stud(P["rod_end"], (end.x, end.y, end.z), (0, 0, 1), Z_LINK - Z_BAR - AT)
    return out, math.degrees(psi), lens


# ---------------------------------------------------------------- checks
def clashes(a, b, allow=()):
    hit = {}
    bb = {m: t.BoundBox for m, t in b.items()}                # CP-P1b: one box a part (it was worked out again for every
    for n, s in a.items():                                    # pair: most of a pose's time)
        sb = s.BoundBox
        for m, t in b.items():
            if (n, m) in allow or (m, n) in allow:
                continue
            if not sb.intersect(bb[m]):
                continue
            v = s.common(t).Volume
            if v > 1e-2:
                hit[f"{n}/{m}"] = round(v, 2)
    return hit


def gap(a, b):
    return round(a.distToShape(b)[0], 2)


def gap_pts(a, b):
    """Gap and its two closest points (posed, robot frame)."""
    d, pairs, _info = a.distToShape(b)
    return round(d, 2), [pairs[0][0], pairs[0][1]]


SWEEP_ALLOW = {("kingpin_R", "head_R"), ("kingpin_R", "head_doubler_R"), ("kingpin_R", "bearing_head_a_R"),
               ("kingpin_R", "bearing_head_b_R"), ("kingpin_R", "head_pad_R"), ("kingpin_F", "head_pad_F"), ("kingpin_F", "head_F"), ("kingpin_F", "head_doubler_F"),
               ("kingpin_F", "bearing_head_a_F"), ("kingpin_F", "bearing_head_b_F"), 
               ("fast_kn_R_J38", "servo_R"), ("fast_kn_F_J38", "servo_F"),   # D-051: the disc's centre screw in the servo's shaft
               ("horn_ball", "link_L"), ("bar_ball_L", "diff_bar"),
               ("diff_bar", "diff_bracket"), ("link_L", "bar_ball_L"),
               ("bogie_bolt", "bogie"), ("bogie_bolt", "bearing_bogie_a"),
               ("bogie_bolt", "bearing_bogie_b")}
SWEEP_ALLOW |= {("rocker_shaft_L", k) for k in ("bearing_rocker_a", "bearing_rocker_b", "bearing_front_a",
                                                "bearing_front_b")}


def pose_clashes(body_l, dparts, R, F, B, KR, KF, act, dmp):
    hit = {}
    A = SWEEP_ALLOW
    hit.update(clashes(body_l, {**R, **F, **B, **KR, **KF, **act, **dmp}, A))
    hit.update(clashes(dparts, {**R, **F, **B, **act}, A))
    for g1, g2 in ((R, F), (R, B), (F, B), (R, KF), (F, KR), (F, KF), (B, KR), (KR, KF), (R, KR), (B, KF)):
        hit.update(clashes(g1, g2, A))
    for g in (B, KR, KF, dmp):                                   # the actuator against everything it is not pinned to
        hit.update(clashes(act, g, A))
    hit.update(clashes(act, {k: v for k, v in R.items() if not k.endswith("knee_rear")}, A))
    hit.update(clashes(act, {k: v for k, v in F.items() if not k.endswith("knee_front")}, A))
    for g in (R, KR, KF):
        hit.update(clashes(dmp, g, A))
    hit.update(clashes(dmp, {k: v for k, v in F.items() if k != "pin_damper_top"}, A))
    hit.update(clashes(dmp, {k: v for k, v in B.items() if k != "pin_damper_bottom"}, A))
    return hit


# D-036: the arm structures whose running gaps the 3 g deflection may close (S all, T the tube end only, away from
# the shared pivots, where the stacked plates' axial gaps are clamped, not running)
ARM_S = {"rocker": ("rocker", "rocker_doubler", "rocker_root", "rocker_tube", "rocker_sw_a", "rocker_sw_b"),
         "front": ("front_arm", "front_doubler", "front_arm_tube", "front_sw_a", "front_sw_b", "front_dbl_b"),
         "bogie": ("bogie", "bogie_ring_in", "bogie_ring_out", "bogie_tube_m", "bogie_tube_f", "bogie_sw_ma", "bogie_sw_mb",
                   "bogie_sw_fa", "bogie_sw_fb")}
ARM_T = {"rocker": ("rocker_tube", "rocker_sw_a", "rocker_sw_b"),
         "front": ("front_arm_tube", "front_sw_a", "front_sw_b", "front_dbl_b"),
         "bogie": ("bogie_tube_m", "bogie_tube_f", "bogie_sw_ma", "bogie_sw_mb", "bogie_sw_fa", "bogie_sw_fb")}


def cmp(g, names):
    miss = [n for n in names if n not in g]
    if miss:
        raise KeyError(f"arm parts missing from the posed group: {miss}")
    return Part.makeCompound([g[n] for n in names])


def sweep(body, sides):
    """Left side posed over the stops and the knee's two ends; the right side is its mirror (the differential turns
    it the other way)."""
    lim_r, lim_b, lim_s = P["diff_stop_deg"], P["bogie_stop_deg"], P["steer_lock_deg"]
    phis = [-lim_r, -lim_r / 2, 0.0, lim_r / 2, lim_r]
    knees = [KNEE_LO, 0.0, KNEE_HI]
    betas = [-lim_b, -35.0, -20.0, 0.0, 20.0, 35.0, P["bogie_stop_down_deg"]]
    sigmas = [-lim_s, 0.0, lim_s]
    inner = set(EL_PARTS) - {"deck_hatch"}                    # CP-E2: inside the closed tray: the tray guards them
    body_l = {k: v for k, v in body.items() if not k.endswith("_Rt") and k not in inner}
    poses, bad = 0, []
    track = {"middle_motor_to_rocker": 1e9, "middle_motor_to_actuator": 1e9, "middle_motor_to_front_arm": 1e9,
             "front_wheel_to_middle_wheel": 1e9, "rear_wheel_to_middle_wheel": 1e9, "rocker_to_body": 1e9,
             "front_arm_to_body": 1e9, "bogie_to_body": 1e9, "corner_parts_to_body": 1e9, "actuator_to_bogie": 1e9,
             "actuator_to_rear_head": 1e9, "damper_to_bogie": 1e9, "rocker_tube_to_front_arm": 1e9,
             "front_arm_tube_to_rocker": 1e9, "front_arm_tube_to_bogie": 1e9, "bogie_tube_to_front_arm": 1e9,
             "rocker_to_bogie": 1e9}
    lens = {"actuator": [1e9, -1e9], "damper": [1e9, -1e9]}
    gpts = {}
    for phi in phis:
        dparts, _psi, _l = diff_parts(phi)
        for knee in knees:
            for beta in betas:
                for sig in sigmas:
                    R, F, B, KR, KF, act, dmp, la, ld = pose_side(*sides, phi=phi, knee=knee, beta=beta, sig=sig)
                    lens["actuator"] = [min(lens["actuator"][0], la), max(lens["actuator"][1], la)]
                    lens["damper"] = [min(lens["damper"][0], ld), max(lens["damper"][1], ld)]
                    poses += 1
                    hit = pose_clashes(body_l, dparts, R, F, B, KR, KF, act, dmp)
                    if hit:
                        bad.append({"rocker_deg": phi, "knee_deg": knee, "bogie_deg": beta, "steer_deg": sig,
                                    "clash": hit})
                    if sig == 0.0:
                        rs, rt = cmp(R, ARM_S["rocker"]), cmp(R, ARM_T["rocker"])
                        fs, ft = cmp(F, ARM_S["front"]), cmp(F, ARM_T["front"])
                        bs, bt = cmp(B, ARM_S["bogie"]), cmp(B, ARM_T["bogie"])
                        bh = cmp(B, ARM_S["bogie"] + ("head_M", "head_F", "motor_M"))
                        for k, a, b in (("middle_motor_to_rocker", B["motor_M"], rs),
                                        ("middle_motor_to_actuator", B["motor_M"], act["actuator"]),
                                        ("middle_motor_to_front_arm", B["motor_M"], fs),
                                        ("rocker_to_body", rs, body["tray"]),
                                        ("front_arm_to_body", fs, body["tray"]),
                                        ("bogie_to_body", bs, body["tray"]),
                                        ("rocker_tube_to_front_arm", rt, fs),
                                        ("front_arm_tube_to_rocker", ft, rs),
                                        ("front_arm_tube_to_bogie", ft, bh),
                                        ("bogie_tube_to_front_arm", bt, fs),
                                        ("rocker_to_bogie", cmp(R, ARM_S["rocker"] + ("head_R",)), bh),
                                        ("actuator_to_bogie", act["actuator"], Part.makeCompound(
                                            [B["bogie"], B["head_M"], B["head_F"], B["sensor_cap_bogie"]])),
                                        ("actuator_to_rear_head", act["actuator"], R["head_R"]),
                                        ("damper_to_bogie", dmp["damper"], bs)):
                            d, pts = gap_pts(a, b)
                            track[k] = min(track[k], d)
                            pr = rot((0, 0, Z_ROCK), (0, 1, 0), phi)
                            pf = pr.multiply(knee_pl(knee))
                            pb = pf.multiply(rot((X_BOG, 0, Z_BOG), (0, 1, 0), beta))
                            rest = {}
                            for an, pl in (("rocker", pr), ("front_arm", pf), ("bogie", pb)):
                                inv = pl.inverse()
                                rest[an] = [[round(v, 1) for v in inv.multVec(q)] for q in pts]
                            gpts.setdefault(k, []).append({"pose_deg": [phi, knee, beta], "gap_mm": round(d, 2),
                                                           "rest_pts_mm": rest})
                    if sig in (lim_s, -lim_s):
                        track["front_wheel_to_middle_wheel"] = min(track["front_wheel_to_middle_wheel"],
                                                                   gap(KF["wheel_F"], B["wheel_M"]))
                        track["rear_wheel_to_middle_wheel"] = min(track["rear_wheel_to_middle_wheel"],
                                                                  gap(KR["wheel_R"], B["wheel_M"]))
                        track["corner_parts_to_body"] = min(track["corner_parts_to_body"], gap(KF["motor_F"], body["tray"]),
                                                            gap(KR["motor_R"], body["tray"]))
    return {"poses": poses, "rocker_deg": phis, "knee_deg": knees, "bogie_deg": betas, "steer_deg": sigmas,
            "clashing_poses": bad, "min_gaps_mm": {k: round(v, 2) for k, v in track.items()},
            # D-036: the poses within 5 mm of each gap's minimum, with the closest points (rest frame of each arm)
            "gap_points": {k: [r for r in v if r["gap_mm"] <= track[k] + 5.0] for k, v in gpts.items()},
            "length_range_mm": {k: [round(v[0], 1), round(v[1], 1)] for k, v in lens.items()}}


def steer_sweep(rocker, bogie, kn_r, kn_f):
    """Steering every 10 deg at rest: the turning knuckle against its own arm (head, servo, standoffs)."""
    out = {}
    for c, arm, kn in (("R", rocker, kn_r), ("F", bogie, kn_f)):
        mins = 1e9
        for sig in range(-60, 61, 10):
            K = {k: _tf(v, rot((X_AX[c], Y_W, 0), (0, 0, 1), sig)) for k, v in kn.items()}
            for kk in (f"knuckle_{c}", f"wheel_{c}", f"motor_{c}"):
                for ak in (f"head_{c}", f"standoffs_{c}", f"servo_{c}", "rocker" if c == "R" else "bogie"):
                    if ak in arm:
                        mins = min(mins, gap(K[kk], arm[ak]))
        out[c] = round(mins, 2)
    return out


def flat_pose(knee):
    """Rover on flat ground, both sides alike (the differential bar stays straight, the body follows the rear arms):
    the rear arm's turn alpha (deg, x-z counter-clockwise) and the pivot height H that put the rear axle at the axle
    height and the bogie pivot at its height (both bogie wheels down)."""
    O = (0.0, Z_ROCK)

    def f(a):
        r = rot2((X_AX["R"], Z_AX), O, a)
        b = rot2(rot2((X_BOG, Z_BOG), O, knee), O, a)
        return (r[1] - Z_AX) - (b[1] - Z_BOG)
    lo, hi = -45.0, 45.0
    for _ in range(80):
        m = (lo + hi) / 2
        if f(lo) * f(m) <= 0:
            hi = m
        else:
            lo = m
    a = (lo + hi) / 2
    r = rot2((X_AX["R"], Z_AX), O, a)
    H = Z_ROCK + (Z_AX - r[1])
    b = rot2(rot2((X_BOG, Z_BOG), O, knee), O, a)
    return a, H, r[0], b[0]


def knee_lift(total_g):
    """The belly lift by the knees (D-029): body height and pitch at the knee's ends, the ridge case, the wheelbase
    change (the wheels must roll while the knees move) and the actuator force against the rover's weight."""
    ws = total_g / 1000.0 * 9.81 / 2                           # N per side
    xs = [XB0 + i * (XB1 - XB0) / 40 for i in range(41)]

    def floor_z(knee):
        a, H, _, _ = flat_pose(knee)
        ar = math.radians(a)
        return [H + x * math.sin(ar) + (Z_FLOOR - Z_ROCK) * math.cos(ar) for x in xs]

    z0 = floor_z(0.0)
    out = {}
    ends = sorted((KNEE_LO, KNEE_HI), key=lambda k: flat_pose(k)[1])
    for tag, kn in (("lower", ends[0]), ("raise", ends[1])):
        a, H, xr, xb = flat_pose(kn)
        z = floor_z(kn)
        rise = [b - c for b, c in zip(z, z0)]
        out[tag] = {"knee_deg": kn, "pivot_height_change_mm": round(H - Z_ROCK, 1), "body_pitch_deg": round(a, 1),
                    "floor_z_ends_mm": [round(z[0], 1), round(z[-1], 1)],
                    "floor_rise_ends_mm": [round(rise[0], 1), round(rise[-1], 1)],
                    "wheelbase_change_mm": round((xb - xr) - (X_BOG - X_AX["R"]), 1)}
        if tag == "raise":
            need = P["ridge_clear_mm"]
            ok_x = [x for x, r in zip(xs, rise) if r >= need]
            out[tag]["ridge_case"] = {
                "case": f"floor at {Z_FLOOR - P['ridge_sink_mm']:.0f} mm resting on a {P['ridge_mm']:.0f} mm ridge "
                        f"(wheels sunk {P['ridge_sink_mm']:.0f} mm)",
                "rise_at_pivot_mm": round(H - Z_ROCK + (Z_FLOOR - Z_ROCK) * (math.cos(math.radians(a)) - 1), 1),
                "clears_ridge_from_x_mm": round(min(ok_x), 1) if ok_x else None,
                "clears_ridge_to_x_mm": round(max(ok_x), 1) if ok_x else None,
                "floor_x_mm": [round(XB0, 1), round(XB1, 1)]}
    # actuator force over the knee range (quasi-static, flat ground, the whole weight on the wheels)
    def knee_force(k):
        a, H, xr, xb = flat_pose(k)
        nr = ws * xb / (xb - xr)                               # rear wheel load (moments about the pivot)
        torque = nr * abs(xr)                                  # N.mm on the rear arm about the pivot
        kp = rot2(K_PT, (0.0, Z_ROCK), k)
        L = math.dist(kp, A_PT)
        u = ((A_PT[0] - kp[0]) / L, (A_PT[1] - kp[1]) / L)
        arm = abs((kp[0] - 0.0) * u[1] - (kp[1] - Z_ROCK) * u[0])
        return torque / arm, arm, L, H

    # the maximum comes from a fine sweep that includes both ends of the knee range (the 2-degree table alone
    # stopped at +22.2 deg and missed the +23.6 deg end, where the force is highest)
    n = max(1, round((KNEE_HI - KNEE_LO) / 0.1))
    fine = [knee_force(KNEE_LO + i * (KNEE_HI - KNEE_LO) / n) + (KNEE_LO + i * (KNEE_HI - KNEE_LO) / n,)
            for i in range(n + 1)]
    fmax, _, _, _, k_fmax = max(fine, key=lambda r: r[0])
    arm_min = min(r[1] for r in fine)
    table_k = [KNEE_LO + 2.0 * i for i in range(int((KNEE_HI - KNEE_LO) / 2.0 + 1e-9) + 1)]
    if KNEE_HI - table_k[-1] > 1e-9:
        table_k.append(KNEE_HI)                                # the table always ends at the range's end
    rows = []
    for k in table_k:
        f, _, L, H = knee_force(k)
        rows.append([round(k, 1), round(L, 1), round(H - Z_ROCK, 1), round(f, 1)])
    out["actuator"] = {"knee_range_deg": [KNEE_LO, KNEE_HI], "no_dead_centre": KNEE_MONO,
                       "length_at_rest_mm": round(knee_len(0.0), 1),
                       "stroke_used_mm": round(abs(knee_len(KNEE_HI) - knee_len(KNEE_LO)), 1),
                       "lever_min_mm": round(arm_min, 1), "force_max_n": round(fmax, 1),
                       "force_max_at_knee_deg": round(k_fmax, 1),
                       "force_rated_n": ACT["force_n"], "margin": round(ACT["force_n"] / fmax, 2),
                       "per_side_weight_n": round(ws, 1),
                       "table_knee_len_dh_force": rows,
                       "note": "Calculated: rear wheel load from moments about the rocker pivot on flat ground, the "
                               "whole per-side weight at the pivot; arm and bogie masses are not placed separately "
                               "(their effect on the force is not checked). Maximum from a 0.1 deg sweep including "
                               "both ends of the knee range; the margin is against the supplier's rating, not a "
                               "tested safety factor"}
    return out


def static_gaps(kn_r, bogie, rocker, front, body):
    return {"thrust_washer_knuckle_to_head_doubler": round(Z_HD_DBL - Z_KN_TOP - KT, 2),
            "wall_to_rear_hub": gap(rocker["rocker_ring"], body["tray"]),      # measured on the solids (CP-P1b)
            "rear_hub_to_front_hub": gap(rocker["rocker_doubler"], front["front_ring"]),
            "kingpin_nut_to_tyre": gap(kn_r["kingpin_nut_R"], kn_r["wheel_R"]),
            "knuckle_top_to_tyre": gap(kn_r["knuckle_R"], kn_r["wheel_R"]),
            "motor_to_tyre": gap(kn_r["motor_R"], kn_r["wheel_R"]),
            "middle_motor_inner_end_y": round(bogie["motor_M"].BoundBox.YMin, 1)}


# ---------------------------------------------------------------- flat patterns
def ba(r, k, t):
    return math.pi / 2 * (r + k * t)


# ---------------------------------------------------------------- CP-E5b: laser files from the 3D parts
BODY_FLATS = ("tray", "deck", "wall_doubler")                  # the 5052 body sheet: 2 mm, the deck 1.5 (CP-M11)
PLATES = [  # flat name, instances in the CAD, material, thickness, holes drilled on assembly (left out of the file)
    ("rocker", ["rocker_L", "rocker_Rt"], "alu", AT, None),
    ("front_arm", ["front_arm_L", "front_arm_Rt"], "alu", AT, None),
    ("bogie", ["bogie_L", "bogie_Rt"], "alu", AT, None),
    ("rocker_doubler", ["rocker_doubler_L", "rocker_doubler_Rt"], "alu", AT, None),
    ("front_doubler", ["front_doubler_L", "front_doubler_Rt"], "alu", AT, None),
    ("bogie_ring_in", ["bogie_ring_in_L", "bogie_ring_in_Rt"], "alu", BH["ring_t"], None),
    ("bogie_ring_out", ["bogie_ring_out_L", "bogie_ring_out_Rt"], "alu", BH["ring_t"], None),
    ("rocker_block", ["rocker_block_L", "rocker_block_Rt"], "alu", BLOCK["y"], 3.0),
    ("rocker_ring", ["rocker_ring_L", "rocker_ring_Rt"], "alu", PG["rear_ring"], None),
    ("front_ring", ["front_ring_L", "front_ring_Rt"], "alu", PG["front_ring"], None),
    ("wall_doubler", ["wall_doubler_L", "wall_doubler_Rt"], "alu", ST, 3.0),
    ("head_pad", [f"head_pad_{c}_{sd}" for c in "RMF" for sd in ("L", "Rt")], "alu", PT, None),
    ("head_doubler", [f"head_doubler_{c}_{sd}" for c in "RMF" for sd in ("L", "Rt")], "alu", DT, None),
    ("servo_plate", [f"servo_plate_{c}_{sd}" for c in "RF" for sd in ("L", "Rt")], "alu", AT, None),
    ("diff_bar", ["diff_bar"], "alu", AT, None),
    ("diff_bracket", ["diff_bracket"], "alu", DIFF_BRK_H, None),   # M3: it was in no shop file
]
# CP-M3d (D-035): the tube arms' sandwich plates and doublers
PLATES += [(n, [f"{n}_L", f"{n}_Rt"], "alu", AT, None) for n in
           ("rocker_root", "rocker_sw_a", "rocker_sw_b", "front_sw_a", "front_sw_b", "front_dbl_b", "bogie_sw_ma",
            "bogie_sw_mb", "bogie_sw_fa", "bogie_sw_fb")]


def tube_cutlist():
    """CP-M3d: the 6061-T6 tubes cut to length and drilled. Holes go through both 40 mm side walls (across the robot);
    'along' is from the tube's pivot end, 'across' from its centre line (+ toward the arm's upper edge, Calculated
    from the CAD's arm frame). Rule (Design): hole edge at least 1.5 x its diameter from a tube end, and clear of the
    inner corner radius (wall t) across."""
    out, ok = {}, True
    for key, ta in TUBE_ARMS.items():
        p, q, (s0, s1), (D, W, t) = ta["p"], ta["q"], ta["s"], ta["sec"]
        off = ta.get("off", 0.0)
        holes = [(a, b, 4.5) for j in ta["joints"] for a, b in j["bolts"]]
        if key == "rocker":                                   # the knee actuator pin through both walls
            u, nv = ln_frame(p, q)
            dx, dz = A_PT[0] - p[0], A_PT[1] - p[1]
            holes.append((dx * u[0] + dz * u[1], dx * nv[0] + dz * nv[1], M8))
        rows = []
        for a, b, d in sorted(holes):
            al, ac = a - s0, b - off
            e_end = min(al, s1 - s0 - al) - d / 2
            e_side = D / 2 - t - abs(ac) - d / 2
            good = e_end >= 1.5 * d - 1e-6 and e_side >= 0.0
            ok &= good
            rows.append({"along_mm": round(al, 1), "across_mm": round(ac, 1), "d_mm": d,
                         "end_edge_mm": round(e_end, 1), "side_clear_mm": round(e_side, 1), "ok": good})
        out[tube_name(key)] = {"section_mm": [D, W, t], "length_mm": round(s1 - s0, 1), "qty_per_rover": 2,
                               "alloy": "6061-T6", "holes": rows,
                               "mass_g": round(2 * (D + W - 2 * t) * t * (s1 - s0) * ALU, 1)}
    return out, ok


def _uv_plate(n, sy):
    if abs(n.y) > 0.9:
        return lambda q: (q.x, q.z)
    if abs(n.z) > 0.9:
        return lambda q: (q.x, sy * q.y)
    return lambda q: (q.y, q.z)


def _instances_bent():
    """(flat name, instance, material, t, outline, flanges [(normal, point, uv)], bend strips) for each bent part."""
    out = []
    r_s, k_s, r_a, k_a = P["body_bend_r_mm"], P["body_k"], P["alu_bend_r_mm"], P["alu_k"]
    # tray
    t, ro, b = ST, r_s + ST, ba(r_s, k_s, ST)
    L2, fx, fy = L_BODY / 2, L_BODY / 2 - ro, HW_B - ro
    v_s0 = fy + b
    v_s1 = v_s0 + P["body_h_mm"] - 2 * ro
    v_l1 = v_s1 + b + LIP - ro
    end, ew, xc = P["body_h_mm"] - ro, END_HW, (XB0 + XB1) / 2
    n = LIP_NOTCH
    ol = [(-L2 + n, v_l1), (L2 - n, v_l1), (L2 - n, v_s1), (L2, v_s1), (L2, fy), (fx, fy), (fx, ew), (fx + b + end, ew),
          (fx + b + end, -ew), (fx, -ew), (fx, -fy), (L2, -fy), (L2, -v_s1), (L2 - n, -v_s1), (L2 - n, -v_l1),
          (-L2 + n, -v_l1), (-L2 + n, -v_s1), (-L2, -v_s1), (-L2, -fy), (-fx, -fy), (-fx, -ew), (-fx - b - end, -ew),
          (-fx - b - end, ew), (-fx, ew), (-fx, fy), (-L2, fy), (-L2, v_s1), (-L2 + n, v_s1)]
    fl = [((0, 0, -1), (0, 0, Z_FLOOR), lambda q: (q.x - xc, q.y))]
    for sy in (1, -1):
        fl.append(((0, sy, 0), (0, sy * HW_B, 0), lambda q, sy=sy: (q.x - xc, sy * (v_s0 + q.z - Z_FLOOR - ro))))
    fl.append(((0, 0, 1), (0, 0, Z_TOP), lambda q: (q.x - xc, math.copysign(v_s1 + b + (HW_B - ro - abs(q.y)), q.y))))
    fl.append(((-1, 0, 0), (XB0, 0, 0), lambda q: (-(fx + b + (q.z - Z_FLOOR - ro)), q.y)))
    fl.append(((1, 0, 0), (XB1, 0, 0), lambda q: (fx + b + (q.z - Z_FLOOR - ro), q.y)))
    st = [("v", fy, fy + b), ("v", -fy - b, -fy), ("v", v_s1, v_s1 + b), ("v", -v_s1 - b, -v_s1),
          ("u", fx, fx + b), ("u", -fx - b, -fx)]
    out.append(("tray", "tray", "alu", t, ol, fl, st, 3.0))
    # deck
    ro, b = r_s + DKT, ba(r_s, k_s, DKT)                     # CP-M11: the 1.5 mm deck
    fyd = HW_D - ro
    hv = fyd + b + DECK_FL - ro
    out.append(("deck", "deck", "alu", DKT, [(-L2, -hv), (L2, -hv), (L2, hv), (-L2, hv)],
                [((0, 0, 1), (0, 0, Z_TOP + DKT), lambda q: (q.x - xc, q.y))],
                [("v", fyd, fyd + b), ("v", -fyd - b, -fyd)], None))
    # corner heads and knuckles (CP-M3b, D-034: U-channel heads with tabs, flanged knuckles)
    t, ro, b = HT, HR + HT, ba(HR, k_a, HT)                  # CP-M10: 3 mm heads
    w = HEAD_HW - ro                                          # the web's flat half width
    for c in "RMF":
        kx = X_AX[c]
        y_face = Y_ROCK + AT if c == "R" else Y_BOGIE + AT
        zt, z0, low = head_up(c), HEAD_TAB["z0"], Z_HEAD + HEAD_WALL_LOW
        y_w0 = y_face + 12.0

        def vz(z):
            return w + b + (z - Z_HEAD - ro)
        u1 = y_face + ro - b                                  # the tab bends start here (flat u = y)
        u0 = u1 - (HEAD_HW - HEAD_TAB["x_in"] - ro)
        yt = y_face + ro + HEAD_WALL_TAPER
        half = [(HEAD_Y1, vz(low)), (yt, vz(low)), (y_face + ro, vz(zt)), (u0, vz(zt)), (u0, vz(z0)), (y_w0, vz(z0))]
        ol = [(HEAD_Y1, -vz(low))] + half + [(u, -v) for u, v in reversed(half)][:-1]
        hs = [("v", w, w + b, [(y_w0, HEAD_Y1)]), ("v", -w - b, -w, [(y_w0, HEAD_Y1)]),
              ("u", u1, u1 + b, [(vz(z0), vz(zt)), (-vz(zt), -vz(z0))])]
        rok, bk = KR + KT, ba(KR, k_a, KT)                     # CP-M3b: the 6 mm knuckle, one bend
        drop = Z_KN_TOP + KT - KN["z_bot"] - rok
        Lk = drop + bk + KN["y_out"] - Y_DROP - rok
        wk = KN["hw"]
        kol = [(0, -wk), (0, wk), (Lk, wk), (Lk, -wk)]
        ks = [("u", drop, drop + bk, [(-wk, wk)])]
        for sd, sy in (("L", 1), ("Rt", -1)):
            out.append(("head_rocker" if c == "R" else "head_bogie", f"head_{c}_{sd}", "alu", t, ol,
                        [((0, 0, -1), (0, 0, Z_HEAD), lambda q, kx=kx, sy=sy: (sy * q.y, q.x - kx)),
                         ((0, -sy, 0), (0, sy * y_face, 0),
                          lambda q, kx=kx, u1=u1, vz=vz: (u1 - ((HEAD_HW - abs(q.x - kx)) - ro),
                                                          math.copysign(vz(q.z), q.x - kx)))],
                        hs, None))
            out.append(("knuckle", f"knuckle_{c}_{sd}", "alu", KT, kol,
                        [((0, -sy, 0), (0, sy * Y_DROP, 0), lambda q, kx=kx: (q.z - KN["z_bot"], q.x - kx)),
                         ((0, 0, -1), (0, 0, Z_KN_TOP),
                          lambda q, kx=kx, sy=sy, drop=drop: (drop + bk + (sy * q.y - Y_DROP - rok), q.x - kx))],
                        ks, None))
    return out


# D-043 (CP-V3c): on the 7 mm knuckle the top plate's kingpin hole (6H7) and its two lock holes sit 19.3 mm from the
# bend (the 2 t + r rule asks 21): they are drilled and reamed in a jig after bending, so the bend cannot distort them;
# they are left off the flat file and the hole-to-bend rule
AFTER_BEND = {"knuckle"}


def laser_files(allp, sink_rows=()):
    """CP-E5b: every laser part's DXF from its 3D part (outline, holes, slots, windows); reamed holes as pilots; the
    same blank shares one file (with its quantity), left and right files where the dowels differ."""
    QOUT.mkdir(parents=True, exist_ok=True)
    for f in QOUT.glob("*_flat.dxf"):                        # this rover's old files (the Gecko's share the folder)
        if not f.name.startswith("crawler_"):
            f.unlink()
    items = []                                                # (name, inst, mat, t, outline pts, feats, strips, mass)
    csk2d = {}                                                # M6: part instance -> [((u, v) on its flat, screw, where)]
    for name, insts, mat, t, skip in PLATES:
        for k in insts:
            sh = allp[k]
            face = max((f for f in sh.Faces if "Plane" in f.Surface.TypeId), key=lambda f: f.Area)
            n = face.normalAt(0, 0)
            uv = _uv_plate(n, -1 if k.endswith("_Rt") else 1)
            feats, _ = FE.face_features(sh, (n.x, n.y, n.z), face.CenterOfMass, uv)
            csk2d[k] = [(uv(q), f"M{z}", w) for part, _c, q, z, _d, w in sink_rows if part == k]
            ol = [uv(q) for q in face.OuterWire.discretize(Deflection=0.02)]
            strips = []
            if name == "rocker_block":                        # CP-P1b: a plain square with the bore's pilot: 25H7 is
                us, vs = [q[0] for q in ol], [q[1] for q in ol]   # bored with the bar in place, the slit sawn after
                ol = [(min(us), min(vs)), (max(us), min(vs)), (max(us), max(vs)), (min(us), max(vs))]
                feats = [f for f in feats if f[0] == "c"] + [("c", (0.0, Z_ROCK), PSH["od"])]
            if name in ARM_FLANGES:                           # CP-M3b: the lower-edge flanges unfolded
                ol, strips = FE.add_strips(ol, ARM_FLANGES[name])
            dens = STEEL if mat == "steel" else ALU
            items.append((name, k, mat, t, ol, feats, strips, sh.Volume * dens, skip))
    for name, k, mat, t, ol, fls, strips, skip in _instances_bent():
        feats = []
        for nrm, pt, uv in fls:
            fs, _ = FE.face_features(allp[k], nrm, pt, uv)
            feats += fs
            nv = V(*nrm)
            csk2d.setdefault(k, []).extend(
                (uv(q), f"M{z}", w) for part, _c, q, z, d, w in sink_rows
                if part == k and abs(abs(d.dot(nv)) - 1) < 1e-6 and abs((q - V(*pt)).dot(nv)) < 1e-3)
        items.append((name, k, mat, t, ol, feats, strips, allp[k].Volume * (STEEL if mat == "steel" else ALU), skip))
    groups = {}
    for name, k, mat, t, ol, feats, strips, m3d, skip in items:
        feats, reamed = FE.pilot(feats, skip, ream=name not in BODY_FLATS)   # body: rivnut and clearance holes only
        sig = FE.signature(("p", ol), feats)
        groups.setdefault(name, {}).setdefault(sig, []).append((k, mat, t, ol, feats, strips, m3d, reamed))
    res = {}
    for name, sigs in groups.items():
        keys = list(sigs)
        for i, sig in enumerate(keys):
            ins = sigs[sig]
            if len(keys) == 1:
                fname = name
            else:
                sides = {("Rt" if k.endswith("Rt") else "L") for k, *_ in ins}
                fname = f"{name}_{'R' if sides == {'Rt'} else 'L' if sides == {'L'} else i + 1}"
            k, mat, t, ol, feats, strips, m3d, reamed = ins[0]
            after = []                                        # D-043 (CP-V3c): holes drilled and reamed after the bend
            if name in AFTER_BEND and strips:
                u_end = max(max(s_[1], s_[2]) for s_ in strips if s_[0] != "poly")
                after = [f for f in feats if f[0] == "c" and f[1][0] > u_end]
                feats = [f for f in feats if f not in after]
            d = QP.Dxf()
            d.polygon(ol)
            FE.write(d, feats)
            csk = csk2d.get(k, [])                            # M6: a cross in each hole to be
            for (cu, cv), _size, _side in csk:                # countersunk, on its own layer (inside the scrap: safe
                for a_, b_ in ((1.0, 0.0), (0.0, 1.0)):       # even if a shop cuts every layer)
                    d.line((cu - a_, cv - b_), (cu + a_, cv + b_), "CSK")
            us, vs = [q[0] for q in ol], [q[1] for q in ol]
            for st in strips:
                if st[0] == "poly":                           # CP-M3b: a slanted bend strip: its two long edges
                    q = st[1]
                    d.line(q[0], q[1], "BEND")
                    d.line(q[3], q[2], "BEND")
                    continue
                ax, a, b_ = st[:3]
                ext = st[3] if len(st) > 3 else [((min(vs), max(vs)) if ax == "u" else (min(us), max(us)))]
                for x in (a, b_):
                    for lo, hi in ext:
                        if ax == "u":
                            d.line((x, lo), (x, hi), "BEND")
                        else:
                            d.line((lo, x), (hi, x), "BEND")
            d.write(QOUT / f"{fname}_flat.dxf")
            steel = mat == "steel"
            body = name in BODY_FLATS
            heads = name in ("head_rocker", "head_bogie")         # CP-M10: 3 mm heads bend at 3 mm
            r = P["body_bend_r_mm"] if body else (HR if heads else KR if name == "knuckle" else P["alu_bend_r_mm"])
            edge = FE.to_edge(ol, feats)
            tb = FE.to_bend(feats, strips) if strips else None
            area = FE.shoelace(ol) - sum(FE.area(f) for f in feats)
            mass = area * t * (STEEL if steel else ALU)
            us, vs = [q[0] for q in ol], [q[1] for q in ol]
            e_rule = (2 if body else 1) * (AT if name in ("rocker_block", "rocker_ring", "front_ring", "bogie_ring_in", "bogie_ring_out", "diff_bracket") else t)   # the 4 mm rule
            ok = edge >= e_rule - 1e-6 and (tb is None or tb >= 2 * t + r - 1e-6)
            pk = [f for f in feats if f[0] == "p" and FE.area(f) > 50.0] if name in POCKETED else []   # CP-M5: the
            # pocket web rule (a pocket: a cut-out over 50 mm2, so not the 3.1 x 3.6 dowel slots)
            web = FE.min_web(ol, feats, pk) if pk else None
            ok = ok and (web is None or web >= pocket_web(t) - 1e-3)
            res[fname] = {"material": f"{t} mm {'mild steel' if steel else 'aluminium' + (' 5052' if strips or body else '')}",
                          "qty_per_rover": len(ins), "instances": [x[0] for x in ins],
                          "flat_mm": [round(max(us) - min(us), 1), round(max(vs) - min(vs), 1)],
                          "mass_g": round(mass, 1), "cad_mass_g": round(m3d, 1),
                          "flat_vs_cad": round(mass / m3d - 1, 3), "holes": len(feats),
                          "reamed": sorted(set(reamed)), "min_hole_to_edge_mm": edge,
                          "drilled_after_bend": len(after),
                          "countersinks": [{"at": [round(c, 2) for c in q], "screw": z, "where": w} for q, z, w in csk],
                          "min_hole_to_bend_mm": tb, "bends": len(strips), "pockets": len(pk),
                          "min_pocket_web_mm": web, "pocket_web_rule_mm": pocket_web(t) if pk else None, "ok": ok}
    return res


# ---------------------------------------------------------------- masses
STEEL_PARTS = ("kingpin", "bogie_bolt", "motor_shaft", "pin_",
               "spacer_", "fast_", "bogie_sleeve", "bogie_nut")
EL_BOUGHT_G = {"plug_bracket": 0.0, "inline_plugs": 0.0,   # CP-P3: in the 200 g wiring allowance
               "pivot_grommet": 1.0, "mdd3a": 25.0, "bec": 30.0, "switch_motor": 20.0, "switch_control": 6.0, "tray_handle": 12.0,
               "hatch_posts": 4.0,   # Assumption (CP-E2): no masses published; the boards' own masses as before
               "imu": 5.0, "tof_": 1.5, "grid_FL": 1.0, "grid_FR": 1.0, "grid_RL": 1.0, "grid_RR": 1.0, "grid_hub": 2.5,  # Assumption (CP-V2b): GY-521 with its plug, VL53L0X board as the FYP bracket
               "estop": 45.0, "reset_button": 6.0, "relay_k1": 35.0, "relay_k2": 25.0}  # Assumption (CP-V3a): with sockets


PETG = 1.27 / 1000.0                                          # g/mm3, Supplier-published (typical PETG filament)


TI = 4.43 / 1000.0                                            # g/mm3, Supplier-published (Ti-6Al-4V, grade 5)


def density(name):
    if name.startswith("bogie_bolt"):
        return TI                                                # D-043: titanium grade 5, non-magnetic (the angle magnet)
    if name.startswith(("nose_bracket", "grid_bracket")):
        return PETG                                              # CP-V2b: printed, solid (the print's infill only lightens it)
    if name.startswith(("servo_plate", "motor_shaft")):
        return STEEL if name.startswith("motor_shaft") else ALU
    if name.startswith(("battery_tray", "deck_hatch")):
        return ALU                                               # 5052 (CP-E2): tray 1.5, hatch 2 mm
    if name.startswith(("bearing", "servo", "motor", "wheel", "horn", "bar_ball", "drive_board", "brain",
                        "control_pack", "actuator", "damper", "sensor_cap") + tuple(EL_BOUGHT_G)):
        return None                                              # bought: listed mass
    return STEEL if name.startswith(STEEL_PARTS) else ALU


BOUGHT_G = {"motor": MOT["mass_g"], "wheel": P["wheel_mass_g"], "servo": SRV["mass_g"], "bearing": BRG["mass_g"],
            "bearing_rocker": PBRG["mass_g"], "bearing_front": PBRG["mass_g"], "bearing_bogie": BBRG["mass_g"],
            "sensor_cap_bogie": P["sensor_cap_g"] + 5.0 + 1.4,  # Assumption (CP-P1e): its base disc and skirt; + M1's thicker base
            "sensor_cap_diff": P["sensor_cap_g"] + 3.4,         # + M4's taller cap (Calculated from both shapes, solid PETG)
           
            "horn_ball": P["rod_end"]["mass_g"], "bar_ball": P["rod_end"]["mass_g"], "horn": P["servo_disc"]["mass_g"],
            "motor_pack": SA["motor_pack_g"], "actuator": ACT["mass_g"], "actuator_rod": 0.0, "damper": DMP["mass_g"],
            "damper_rod": 0.0, "sensor_cap": P["sensor_cap_g"]}
BOUGHT_G.update({k: v[3] for k, v in P["electronics"].items()})
BOUGHT_G.update(EL_BOUGHT_G)


def part_mass(name, s):
    dn = density(name)
    if dn is not None:
        return s.Volume * dn
    for k in sorted(BOUGHT_G, key=len, reverse=True):
        if name.startswith(k):
            return BOUGHT_G[k]
    raise KeyError(name)


def centre(s):
    try:
        return s.CenterOfMass
    except Exception:
        return s.BoundBox.Center


def base_name(n):
    for suf in ("_L", "_Rt"):
        if n.endswith(suf):
            n = n[: -len(suf)]
    for suf in ("_R", "_M", "_F"):
        if n.endswith(suf):
            n = n[: -len(suf)]
    return n


def masses(all_parts):
    tot, mx, my, mz, groups = 0.0, 0.0, 0.0, 0.0, {}
    for n, s in all_parts.items():
        m = part_mass(n, s)
        c = centre(s)
        tot += m
        mx, my, mz = mx + m * c.x, my + m * c.y, mz + m * c.z
        k = base_name(n)
        groups[k] = groups.get(k, 0.0) + m
    allow = P["allowances_g"]
    zs = {"dampers": Z_BOG, "belly lift": Z_FLOOR - 10.0, "angle sensors": Z_ROCK, "wiring": Z_FLOOR + 30.0,
          "fasteners_not_drawn": 150.0}
    t2, mz2 = tot + sum(allow.values()), mz + sum(g * zs[k] for k, g in allow.items())
    return {"cad_g": round(tot, 1), "by_part_g": {k: round(v, 1) for k, v in sorted(groups.items())},
            "com_cad_mm": [round(mx / tot, 1), round(my / tot, 1), round(mz / tot, 1)],
            "allowances_g": allow, "total_g": round(t2, 1), "com_z_with_allowances_mm": round(mz2 / t2, 1),
            "com_x_with_allowances_mm": round(mx / t2, 1),
            "cp_r1_total_g": CHK["mass"]["total_g"], "cp_r1_com_z_mm": CHK["mass"]["com_z_mm"]}


EL_TOUCH = {("rocker_block", "rocker_shaft"),                 # D-039: the tube is clamped in the block's bore
            ("pivot_grommet", "rocker_shaft"),                # the grommets sit on the tube ends
            ("deck_hatch", "hatch_posts"), ("pin_tray", "tray"), ("pin_tray", "battery_tray")}   # bonded / pins in holes
# everything else may only touch face to face (no shared volume)


def elec_checks(body):
    """CP-E2: no two body-group parts overlap (beyond the touching pairs above), the gaps that matter, and the tray's
    straight lift-out path (hatch off) is clear of everything else."""
    names = [n for n in body if not n.startswith("fast_")]  # CP-E4 fasteners: fastener_checks()

    def m(n, k):                                              # "tray" and "deck" mean the body parts themselves
        return n == k if k in ("tray", "deck") else n.startswith(k)

    def touch(a, b):
        return any((m(a, x) and m(b, y)) or (m(a, y) and m(b, x)) for x, y in EL_TOUCH)
    clashes = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            sa, sb = body[a], body[b]
            if touch(a, b) or not sa.BoundBox.intersect(sb.BoundBox):
                continue
            v = sa.common(sb).Volume
            if v > 1.0:
                clashes.append([a, b, round(v, 1)])
    path = ELY.lift_path(body, Z_TOP + DKT + 40.0)
    tray_set = ("battery_tray", "motor_pack", "control_pack", "tray_handle", "pin_tray", "deck_hatch", "hatch_posts")
    hits = []
    for n, sh in body.items():
        if n.startswith(tray_set) or n == "tray":
            continue
        if sh.BoundBox.intersect(path.BoundBox) and sh.common(path).Volume > 1.0:
            hits.append(n)
    tray_floor = body["tray"].common(path).Volume                # the body tray itself: only its floor under the packs
    gaps = {}
    for a, b in (("drive_board", "battery_tray"), ("drive_board", "elec_shelf"), ("brain", "deck"),
                 ("brain", "diff_bracket"), ("mdd3a_1", "elec_shelf"), ("mdd3a_1", "drive_board"),
                 ("mdd3a_3", "drive_board"), ("switch_motor", "battery_tray"), ("tray_handle", "deck"),
                 ("bec", "drive_board"), ("standoffs_shelf", "drive_board"),
                 ("inline_plugs_L", "battery_tray"), ("inline_plugs_L", "tray_handle"), ("inline_plugs_L", "tray"),
                 ("inline_plugs_L", "rocker_block_L"), ("inline_plugs_L", "drive_board"), ("inline_plugs_L", "elec_shelf"),
                 ("inline_plugs_L", "deck"), ("plug_bracket_L", "deck"), ("inline_plugs_L", "switch_control"),
                 ("inline_plugs_Rt", "switch_motor"), ("plug_bracket_L", "battery_tray"), ("plug_bracket_L", "deck_hatch")):
        gaps[f"{a}_to_{b}"] = round(body[a].distToShape(body[b])[0], 1)
    bb = path.BoundBox                                        # CP-P3: the plugs stay clear of the lift path on both sides
    gaps["lift_path_to_plugs"] = round(min(path.distToShape(body[f"{n}_{s}"])[0] for n in ("plug_bracket", "inline_plugs")
                                           for s in ("L", "Rt")), 1)
    gaps["lift_path_half_width"] = round(bb.YMax, 1)
    gaps["plug_cable_room_to_post_x"] = round(body["rocker_block_L"].BoundBox.XMin - body["inline_plugs_L"].BoundBox.XMax, 1)
    return {"clashes": clashes, "lift_path_hits": hits + (["tray (walls)"] if tray_floor > 1.0 else []),
            "gaps_mm": gaps,
            "note": "Calculated (CP-E2): the tray and both packs come straight up through the hatch opening; the "
                    "carrier sits on its own shelf so the drive board's connectors are reached with the shelf off"}


# ---------------------------------------------------------------- CP-V2b: the lasers' views
def sensor_view_checks(body, sides):
    """CP-V2b (D-041): each laser's 25 deg view, 220 mm long (past every part of the robot ahead of it), against every
    part: the body's at rest, both sides' arms and corners over the rocker, knee, bogie and steering ends (the right side
    is the left's mirror image, so the mirrored left poses cover it). And where the view's bottom edge meets the floor on
    flat ground at rest and at both knee ends, measured along that edge (as the sensor reads it)."""
    t = P["elec"]["tof"]
    fr = ELY.tof_frames(t, XB1 - ST)
    cones = {n: ELY.view_cone(t, pl, 0.0, 220.0) for n, pl in fr.items()}
    ex, ey, ez, er, eh = EL_INFO["estop_reach"]                # CP-V3a (D-042): room for a hand above the e-stop
    cones["estop_reach"] = cyl((ex, ey, ez), (0, 0, 1), er, eh)
    own = ("tof_", "nose_bracket")
    g = P["elec"]["grid"]                                      # CP-N6 (D-048): the floor sensors' views, 300 mm: past the tyres
    cones.update({f"grid_{n}": ELY.grid_used_view(g, n, pl, 300.0) for n, pl in ELY.grid_frames(g).items()})
    hits = []

    def check(name, s, pose):
        for n, c in cones.items():
            if name.startswith("grid_" if n.startswith("grid_") else own):
                continue                                       # not its own boards and bracket
            if s.BoundBox.intersect(c.BoundBox) and s.common(c).Volume > 0.01:
                hits.append([n, name, pose])
    for k, s in body.items():
        check(k, s, "rest")
    lim_r, lim_b, lim_dn, lim_s = P["diff_stop_deg"], P["bogie_stop_deg"], P["bogie_stop_down_deg"], P["steer_lock_deg"]
    poses = 0
    for phi in (-lim_r, 0.0, lim_r):
        for knee in (KNEE_LO, 0.0, KNEE_HI):
            for beta in (-lim_b, 0.0, lim_dn):
                for sig in (-lim_s, 0.0, lim_s):
                    R, F, B, KR, KF, act, dmp, _, _ = pose_side(*sides, phi=phi, knee=knee, beta=beta, sig=sig)
                    poses += 1
                    for k, s in {**R, **F, **B, **KR, **KF, **act, **dmp}.items():
                        for side, sh in (("L", s), ("Rt", mirror_y(s))):
                            check(f"{k}_{side}", sh, [phi, round(knee, 1), beta, sig])
    floor = {}
    for tag, kn in (("rest", 0.0), ("knees_lowered", KNEE_LO), ("knees_raised", KNEE_HI)):
        a, H, _, _ = flat_pose(kn)
        pw = App.Placement(V(0, 0, H - Z_ROCK), App.Rotation()).multiply(rot((0, 0, Z_ROCK), (0, 1, 0), -a))
        for n, pl in fr.items():
            q = pw.multiply(pl)
            d = q.Rotation.multVec(V(1, 0, 0))
            dip = t["fov"] / 2 - math.degrees(math.asin(max(-1.0, min(1.0, d.z))))   # bottom edge below level
            floor[f"{n}_{tag}"] = round(q.Base.z / math.sin(math.radians(dip)), 0) if dip > 0 else 1e9
    reach = [h for h in hits if h[0] == "estop_reach"]
    grid_hits = [h for h in hits if h[0].startswith("grid_")]
    tilted = [h for h in grid_hits if h[2] != "rest" and h[2][0] != 0.0]
    grid_hits = [h for h in grid_hits if h not in tilted]
    hits = [h for h in hits if h[0] != "estop_reach" and not h[0].startswith("grid_")]
    return {"tilt_deg": t["tilt"], "height_mm": t["z"], "yaw_side_deg": t["yaw_side"], "fov_deg": t["fov"],
            "estop_reach": {"centre_mm": [ex, ey], "from_z_mm": round(ez, 1), "d_mm": 2 * er, "h_mm": eh,
                            "hits": reach[:20], "hit_count": len(reach),
                            "note": "Calculated (CP-V3a): a 60 mm wide, 80 mm tall space above the e-stop's head, "
                                    "against every part at rest and the arms and corners over the same poses"},
            "floor_sensors": {
                "places": {n: [round(v, 1) for v in pl.Base] for n, pl in ELY.grid_frames(g).items()},
                "yaw_out_deg": {e: g[e]["yaw_out"] for e in ("front", "rear")},
                "tilt_down_deg": {e: g[e]["tilt"] for e in ("front", "rear")},
                "hits": grid_hits[:20], "hit_count": len(grid_hits), "tilted_arm_hits": len(tilted), "tilted_arm_parts": sorted({(h[0], h[1]) for h in tilted}),
                "note": "Calculated (CP-N6): the zones the firmware uses of each 45 x 45 deg view, 300 mm long, against the "
                        "same parts and poses. hits counts the poses with the arms level (every knee, bogie and "
                        "steering end); with an arm at its 20 deg stop the rear arm enters the outer column of the rear "
                        "sensor beside it (tilted_arm_*): one side on a ledge, E6_LOOKOUT_CHECKS.md, x7"},
            "range_mm": t["range"], "windows_mm": [[n] + [round(v, 1) for v in w] for n, *w in EL_INFO["front_wall_windows"]],
            "poses": poses, "hits": hits[:20], "hit_count": len(hits), "floor_at_mm": floor,
            "note": "Calculated (CP-V2b): view cones against the robot's parts, and the floor reach along the bottom edge on "
                    "flat ground. The tilt is set at rest; with the knees raised the body pitches nose down and the "
                    "lasers see the floor sooner (floor_at_mm): the firmware must know the floor distance for the knee "
                    "position. On a slope or a step the floor ahead is higher: the lasers see it sooner"}


# ---------------------------------------------------------------- CP-E4: dowels (side-specific) and fastener checks
def _r(c, a, r=14.0):
    return (c[0] + r * math.cos(math.radians(a)), c[1] + r * math.sin(math.radians(a)))


# joint, round-in parts, slot-in parts (or None: both round), (left points, right points) as (x, z), y face, depth,
# slot direction ("x", "z" or "radial" about centre)
DOWELS = [
    ("J01", ("rocker_block", "tray", "wall_doubler"), None,
     ([(3.0, Z_ROCK + 33.0), (19.0, Z_ROCK + 2.0)], [(3.0, Z_ROCK + 33.0), (19.0, Z_ROCK + 6.0)]), HW_B, BLOCK["y"] + 2 * ST,
     -1, None),                                               # CP-P1d: from the wall face inward, 20 long
    # D-039 (reopened): two round dowels through each hub, reamed and fitted before the 42H7 seat is bored through the
    # stack; the dowels stay 1 mm under both faces
    ("J03", ("rocker", "rocker_doubler", "rocker_ring"), None,
     ([_r((0.0, Z_ROCK), a, PIV["bolt_r"]) for a in (30, 150)], [_r((0.0, Z_ROCK), a, PIV["bolt_r"]) for a in (50, 130)]),
     Y_ROCK + 2 * AT - 1.0, PG["rear_ring"] + 2 * AT - 2.0, -1, None),
    ("J04", ("front_arm", "front_doubler", "front_ring"), None,
     ([_r((0.0, Z_ROCK), a, PIV["bolt_r"]) for a in (0, 120)], [_r((0.0, Z_ROCK), a, PIV["bolt_r"]) for a in (0, 240)]),
     Y_FRONT + 2 * AT - 1.0, PG["front_ring"] + 2 * AT - 2.0, -1, None),
    ("J05", ("bogie", "bogie_ring_in", "bogie_ring_out"), None,   # CP-P1e: two round, blind from inside, 20 long
     ([_r((X_BOG, Z_BOG), a, BH["bolt_r"]) for a in (90, 210)], [_r((X_BOG, Z_BOG), a, BH["bolt_r"]) for a in (110, 230)]),
     Y_BOGIE, 22.0, +1, None),
]
for _c, _arm, _y in (("R", "rocker", Y_ROCK + 2 * AT), ("M", "bogie", Y_BOGIE + 2 * AT), ("F", "bogie", Y_BOGIE + 2 * AT)):
    _kx, _z = X_AX[_c], ARM_BOLT_Z[_c]                        # round first, then the slot (in the head, along the pair)
    DOWELS.append((f"J0{6 if _c == 'R' else 7}", (f"head_{_c}", _arm), (f"head_{_c}",),
                   ([(_kx - HEAD_BOLT_DX, _z + 12.0), (_kx + HEAD_BOLT_DX, _z + 12.0)],
                    [(_kx - HEAD_BOLT_DX, _z + 12.0), (_kx + HEAD_BOLT_DX, _z + 15.0)]),   # CP-M3b: between the rows
                   _y, 2 * AT, -1, ("pair", None)))


def add_dowels(allp):
    """Dowels for both sides (the right pattern differs: a left part cannot go on the right), with their reamed holes
    (3.0) and clocking slots (3.10 x 3.6) cut. Returns the hardware rows."""
    rows = []
    for j, rnd, slot, (pl, pr), y_face, depth, sgn, sdir in DOWELS:
        for side, sy, pts in (("L", 1, pl), ("Rt", -1, pr)):
            solids = []
            for i, (x, z) in enumerate(pts):
                yf = sy * y_face
                d = (0, sgn * sy, 0)
                pos = (x, yf, z)
                is_slot = slot is not None and i == len(pts) - 1
                start = (x, yf - d[1] * 1.5, z)
                round_cut = FS._cyl(start, d, 1.5, depth + 3.0)
                if is_slot:
                    if sdir[0] == "radial":
                        a = V(x - sdir[1][0], 0, z - sdir[1][1]).normalize()
                    else:
                        a = V(pts[1][0] - pts[0][0], 0, pts[1][1] - pts[0][1]).normalize()
                    slot_cut = FS.stadium(start, d, 3.10, 3.6, (a.x, a.y, a.z), depth + 3.0)
                for n in rnd + (slot or ()):
                    key = n if n == "tray" else f"{n}_{side}"
                    if key not in allp:
                        continue
                    cut = slot_cut if (is_slot and n in slot) else round_cut
                    if is_slot and n in slot and n in rnd and n != slot[0]:
                        cut = round_cut
                    allp[key] = allp[key].cut(cut)
                L = max(x_ for x_ in FS.DOWEL_L if x_ <= depth)
                solids.append(FS._cyl((x, yf + d[1] * (depth - L) / 2, z), d, 1.5, L))
                rows.append({"joint": j, "group": side, "what": "dowel (slot)" if is_slot else "dowel (round)",
                             "item": f"ISO 8734 3 x {L} m6", "side": side, "ok": True, "a2": False,
                             "own": list(rnd + (slot or ())), "head_p": [round(x, 2), yf, round(z, 2)], "axis": list(d),
                             "end": "dowel", "stack_mm": depth, "engagement_mm": None, "nut": None, "washers": 0,
                             "washer": None})
            allp[f"fast_dowel_{j}_{side}"] = Part.makeCompound(solids)
    return rows


def fastener_checks(allp, rows):
    """Every drawn fastener against every part it does not belong to (shared volume over 0.05 mm3), at rest."""
    own = {}
    for r in rows:
        own.setdefault(r["joint"], set()).update(r["own"])
    hits = []
    others = {n: s for n, s in allp.items() if not n.startswith("fast_")}
    fasts = {n: s for n, s in allp.items() if n.startswith("fast_")}
    for fn, fs in fasts.items():
        j = next(t for t in fn.split("_") if t.startswith("J") and t[1:].isdigit())
        mine = own.get(j, set())
        for n, s in others.items():
            b = base_name_side(n)
            if b in mine or not fs.BoundBox.intersect(s.BoundBox):
                continue
            v = fs.common(s).Volume
            if v > 0.05:
                hits.append({"fastener": fn, "part": n, "mm3": round(v, 2)})
    names = list(fasts)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if fasts[a].BoundBox.intersect(fasts[b].BoundBox):
                v = fasts[a].common(fasts[b]).Volume
                if v > 0.05:
                    hits.append({"fastener": a, "part": b, "mm3": round(v, 2)})
    return hits


# ---------------------------------------------------------------- E6_MANUFACTURING.md: countersinks, every pair of parts
def _sink_list(allp):
    """(part, cone, head point, size, axis, what) of every countersunk head, both sides."""
    out = []
    for r in KIT.rows:
        if not r["item"].startswith("ISO 10642"):
            continue
        size = int(r["item"].split(" M")[1].split(" ")[0])
        hd, hk = FS.CSK[size]
        for m in ((1,) if r["group"] == "body" else (1, -1)):   # body screws are listed for both sides already
            p, d = V(r["head_p"][0], m * r["head_p"][1], r["head_p"][2]), V(r["axis"][0], m * r["axis"][1], r["axis"][2])
            cone = Part.makeCone(hd / 2 + 0.05, size / 2 + 0.05, hk, p, d)
            mid = p + d * 0.5
            probe = Part.makeCylinder(hd / 2 - 0.2, 0.4, p + d * 0.05, d)
            own = [n for n in allp if base_name_side(n) in r["own"] and allp[n].BoundBox.isInside(mid)
                   and allp[n].common(probe).Volume > 1.0]
            out.append((own[0] if len(own) == 1 else None, cone, p, size, d, r["what"]))
    return out


def countersink(allp, rows):
    """M6: the cones cut in the part each countersunk head sits in (they were only named in the hardware list)."""
    per, n = {}, 0
    for part, cone, _p, size, _d, _w in rows:
        if part is None:
            continue
        allp[part] = allp[part].cut(cone)
        per.setdefault(part, []).append(size)
        n += 1
    return {"expected": len(rows), "cut": n, "per_part": {k: f"{len(v)} x M{v[0]}" for k, v in sorted(per.items())},
            "head_mm": {f"M{s}": FS.CSK[s][0] for s in (3, 4)}, "angle_deg": 90}


# Overlaps that are only a way of drawing (part, part, why; a name ending in _ stands for all that start so). Everything else is a clash.
DRAWN_OVER = [
    ("fast_", "standoffs_", "a screw in a threaded standoff, drawn solid"),
    ("kingpin_", "kingpin_nut_", "a nut on its thread, drawn solid"),
    ("fast_", "pin_knee_", "a nut or clip on the pin's thread or groove"),
    ("fast_", "pin_damper_", "a nut or clip on the pin's thread or groove"),
    ("fast_", "mdd3a_", "a bought board, drawn without its holes"),
    ("fast_", "servo_", "a bought servo: its ear holes are drawn at the listed size, its shaft without the thread for the disc's screw"),
    ("actuator", "actuator_rod", "the rod inside the actuator's body"),
    ("damper", "damper_rod", "the rod inside the damper's body"),
    ("bogie", "pin_damper_bottom", "the pin's M4 thread in its tapped hole"),
    ("horn_ball", "link_", "a ball in its cup"),
    ("bar_ball", "link_", "a ball in its cup"),
]


def same_group_clashes(allp, limit=0.3):
    """Every pair of drawn parts at rest, also those that never move against each other: the travel sweep compares only
    moving groups, and missed the bogie cap in its bearing. Shared volume over `limit` mm3 that DRAWN_OVER does not
    explain is a clash."""
    def is_(n, k):                                            # "fast_": any name that starts so; "bogie": that part
        return n.startswith(k) if k.endswith("_") else base_name_side(n) == k
    names = list(allp)
    box_ = {n: allp[n].BoundBox for n in names}
    clash, known, pairs = [], {}, 0
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if not box_[a].intersect(box_[b]):
                continue
            pairs += 1
            c = allp[a].common(allp[b])
            if c.Volume <= limit:
                continue
            why = next((w for x, y, w in DRAWN_OVER if (is_(a, x) and is_(b, y)) or (is_(b, x) and is_(a, y))), None)
            if why:
                known[why] = known.get(why, 0) + 1
            else:
                clash.append([a, b, round(c.Volume, 1)])
    return {"parts": len(names), "near_pairs": pairs, "clashes": clash, "only_drawn": known}


# ---------------------------------------------------------------- assembly map and knee poses (for the pictures)
STAGES = [  # (stage, name prefixes, what the builder sees)
    (1, ("tray", "wall_doubler", "rocker_block", "rocker_shaft"), "body"),
    (2, ("drive_board", "standoffs_drive", "standoffs_shelf", "elec_shelf", "standoffs_brain", "brain", "mdd3a",
         "standoffs_mdd3a", "bec", "switch_", "battery_tray", "pin_tray", "motor_pack", "control_pack", "tray_handle",
         "plug_bracket", "inline_plugs", "imu", "standoffs_imu", "nose_bracket", "tof_", "grid_", "standoffs_grid_hub", "relay_", "reset_button",
         "deck", "estop", "hatch_posts",
         "diff_bracket"), "deck"),
    (3, ("rocker", "bearing_rocker", "horn_ball", "pin_knee_rear", "spacer_knee_rear", "diff_bar", "link", "bar_ball",
         "sensor_cap_diff"), "rear arm"),
    (4, ("front_arm", "front_doubler", "front_ring", "bearing_front", "pin_knee_front", "spacer_knee_front", "pin_damper_top", "actuator"), "front arm"),
    (5, ("bogie", "bearing_bogie", "pin_damper_bottom", "damper", "sensor_cap_bogie"), "bogie"),
    (6, ("head", "bearing_head", "knuckle", "kingpin", "motor", "hub"), "corners"),
    (7, ("servo", "horn_R", "horn_F", "steer_clamp", "standoffs", "wheel"), "servos and wheels"),
]
KIND = {"fast_": "Fasteners", "tray": "Body tray", "wall_doubler": "Wall doubler", "rocker_block": "Rocker bearing block",
        "rocker_shaft": "Pivot tube (hollow shaft)", "pivot_grommet": "Pivot grommet", "plug_bracket": "Plug bracket",
        "inline_plugs": "Inline cable plugs",
        "bearing_rocker": "Pivot bearing 61905", "bearing_front": "Pivot bearing 61905", "rocker_ring": "Rear arm hub ring", "front_ring": "Front arm hub ring", "drive_board": "Drive board",
        "elec_shelf": "Electronics shelf", "standoffs_drive": "Standoffs", "standoffs_shelf": "Standoffs",
        "standoffs_brain": "Standoffs", "standoffs_mdd3a": "Standoffs", "mdd3a": "Motor driver (MDD3A)",
        "bec": "6 V servo supply (BEC)", "switch_motor": "Motor switch", "switch_control": "Control switch",
        "battery_tray": "Battery tray", "tray_handle": "Battery tray handle", "pin_tray": "Tray locating pins",
        "deck_hatch": "Battery hatch", "hatch_posts": "Hatch hold-down posts", "brain": "Brain (ESP32-S3 carrier)",
        "motor_pack": "Motor battery pack", "control_pack": "Control battery pack", "deck": "Deck",
        "diff_bracket": "Differential bracket", "rocker": "Rear arm", "rocker_doubler": "Rear arm doubler",
        "front_arm": "Front arm", "front_doubler": "Front arm doubler", "bogie": "Bogie", "bogie_ring": "Bogie hub ring", "bearing_bogie": "Bogie bearing 6201",
        "diff_bar": "Differential bar", "link": "Differential link", "actuator": "Knee actuator (L16)",
        "actuator_rod": "Knee actuator (L16)", "damper": "Oil damper", "damper_rod": "Oil damper",
        "sensor_cap": "Angle sensor cap", "head": "Corner head", "head_doubler": "Corner head doubler", "head_pad": "Corner head pad",
        "knuckle": "Knuckle", "motor": "Wheel motor", "hub": "Hub", "wheel": "130 mm wheel", "servo": "Steering servo",
        "servo_plate": "Servo plate", "steer_clamp": "Steering clamp", "standoffs": "Standoffs", "kingpin": "Kingpin", "bearing": "Ball bearing",
        "imu": "IMU (GY-521)", "standoffs_imu": "Standoffs", "tof_": "Laser distance sensor (VL53L0X)",
        "grid_": "Floor sensor (VL53L5CX)", "grid_bracket": "Floor sensor bracket (printed)", "grid_hub": "Floor sensor hub (TCA9548A)",
        "nose_bracket": "Laser sensor bracket (printed)", "estop": "Emergency stop (latching)",
        "reset_button": "RESET button", "relay_k1": "Motor power relay K1", "relay_k2": "Hold-in relay K2"}


def part_stage(n):
    for st, prefixes, _ in STAGES:
        if n.startswith(prefixes):
            return st
    return 6


def part_kind(n):
    for k in sorted(KIND, key=len, reverse=True):
        if n.startswith(k):
            return KIND[k]
    return "Pin, bolt, ball joint"


def knee_pose_parts(body, sides, knee):
    """The rover on flat ground with the knees at `knee`: the body and the rear arms turn by alpha and rise by the
    pivot height change; the bogies stay level (both wheels down). Left side only, for the side-view pictures."""
    a, H, _, _ = flat_pose(knee)
    pw = App.Placement(V(0, 0, H - Z_ROCK), App.Rotation()).multiply(rot((0, 0, Z_ROCK), (0, 1, 0), -a))
    R, F, B, KR, KF, act, dmp, _, _ = pose_side(*sides, phi=0.0, knee=knee, beta=a + knee, sig=0.0)
    parts = {k: v for k, v in body.items() if not k.endswith("_Rt")}
    parts.update(diff_parts(0.0)[0])
    parts.update({**R, **F, **B, **KR, **KF, **act, **dmp})
    return {k: _tf(v, pw) for k, v in parts.items()}, a, H


# ---------------------------------------------------------------- main
def main():
    OUT.mkdir(exist_ok=True)
    body = body_parts()
    sides = left_side()
    rocker, front, bogie, kn_r, kn_f = sides
    dparts, psi0, lens0 = diff_parts(0.0)
    diff_bar_local()
    block_local()
    wall_doubler_local()

    _, _, _, _, _, act0, dmp0, la0, ld0 = pose_side(*sides)
    left = {**rocker, **front, **bogie, **kn_r, **kn_f, **act0, **dmp0}
    allp = dict(body)
    for k, v in left.items():
        allp[f"{k}_L"] = v
        allp[f"{k}_Rt"] = mirror_y(v)
    allp.update(dparts)
    hw_rows = [dict(r, side="both" if r["group"] == "body" else "L+Rt") for r in KIT.rows] + add_dowels(allp)
    f_hits = fastener_checks(allp, hw_rows)

    sw = sweep(body, sides)
    st = steer_sweep(rocker, bogie, kn_r, kn_f)
    sg = static_gaps(kn_r, bogie, rocker, front, body)
    _, psi20, lens20 = diff_parts(P["diff_stop_deg"])

    sink_rows = _sink_list(allp)
    flats = laser_files(allp, sink_rows)                      # CP-E5b: written from the 3D parts themselves
    sinks = countersink(allp, sink_rows)                                 # M6: after the flats (they need the holes, not the cones)
    group_hits = same_group_clashes(allp)
    broken = [n for n, s in allp.items() if not n.startswith("fast_") and not s.isValid()]
    tubes, tubes_ok = tube_cutlist()

    ms = masses(allp)
    lift = knee_lift(ms["total_g"])
    view = sensor_view_checks(body, sides)
    ebox = elec_checks(body)
    lr = sw["length_range_mm"]
    damper = {"arm_mm": P["damper_arm_mm"], "rate_nms_rad": P["damper_rate_nms_rad"],
              "rate_linear_ns_m": round(P["damper_rate_nms_rad"] / (P["damper_arm_mm"] / 1000) ** 2, 0),
              "length_at_rest_mm": round(ld0, 1), "length_range_mm": lr["damper"],
              "stroke_mm": [DMP["comp"], DMP["ext"]],
              "note": "Calculated: the CP-R2 rate at this arm needs the linear rate above: thicker oil than the "
                      "CP-R2 30 mm arm (set the oil on the bench, CP-R12); springs removed (D-029)"}
    rules = P["clear_min_mm"]
    mg = sw["min_gaps_mm"]
    checks = {
        "no_clash_over_travel": not sw["clashing_poses"],
        "clearances_ok": all(v >= rules for v in mg.values()) and all(v >= rules for v in st.values()),
        "static_ok": sg["kingpin_nut_to_tyre"] >= rules and sg["knuckle_top_to_tyre"] >= rules,
        "middle_motor_outside_rocker": sg["middle_motor_inner_end_y"] > Y_ROCK + 2 * AT,
        "pivot_gaps_as_designed": (sg["wall_to_rear_hub"], sg["rear_hub_to_front_hub"]) == (PG["wall"], PG["hub"]),
        "flats_ok": all(f["ok"] for f in flats.values()),
        "tubes_ok": tubes_ok,
        "bends_drawn": all(BENDS_OK.values()),
        "flat_mass_within_3pct": all(abs(flats[k]["flat_vs_cad"]) <= 0.03 for k in ("tray", "deck")),
        "knee_no_dead_centre": KNEE_MONO,
        "actuator_inside_stroke": ACT["closed"] <= lr["actuator"][0] and lr["actuator"][1] <= ACT["closed"] + ACT["stroke"],
        "actuator_force_ok": lift["actuator"]["margin"] >= 1.5,
        "damper_inside_stroke": DMP["comp"] <= lr["damper"][0] and lr["damper"][1] <= DMP["ext"],
        "ridge_cleared_under_pivot": lift["raise"]["ridge_case"]["rise_at_pivot_mm"] >= P["ridge_clear_mm"],
        "electronics_no_clash": not ebox["clashes"],
        "battery_tray_lifts_out": not ebox["lift_path_hits"],
        "fasteners_no_clash": not f_hits,
        "no_clash_between_any_two_parts": not group_hits["clashes"],
        "solids_valid": not broken,
        "countersinks_drawn": sinks["cut"] == sinks["expected"],
        "fastener_lengths_ok": all(r["ok"] for r in hw_rows),
        "laser_views_clear": not view["hits"],
        "floor_sensor_views_clear": not view["floor_sensors"]["hits"],
        "estop_reach_clear": not view["estop_reach"]["hits"],
        "laser_floor_past_range_at_rest": all(v >= P["elec"]["tof"]["range"] for k, v in view["floor_at_mm"].items()
                                              if k.endswith("_rest")),
    }
    res = {
        "inputs": {k: {"value": v[0], "source": v[1]} for k, v in IN.items()},
        "layout_mm": {"axles_x": X_AX, "axle_z": Z_AX, "rocker_pivot": [0.0, round(Y_ROCK, 1), Z_ROCK],
                      "bogie_pivot": [X_BOG, round(Y_BOGIE, 1), Z_BOG], "wheel_y": Y_W,
                      "body_x": [round(XB0, 2), round(XB1, 2)], "body_half_width": HW_B, "tray_floor_z": Z_FLOOR,
                      "deck_top_z": Z_TOP + DKT,
                      "overall_mm": [round(v, 1) for v in (lambda b: (b.XLength, b.YLength, b.ZMax))(
                          Part.makeCompound(list(allp.values())).optimalBoundingBox())],  # exact (fillets inflate BoundBox)
                      "pivot_stack_y": [  # (name, y from, y to): the left rocker pivot, body wall outward
                          [f"tray wall ({ST:g} mm 5052)", HW_B - ST, HW_B], ["aluminium doubler inside the wall", HW_B - 2 * ST, HW_B - ST],
                          ["clamp block inside the tray (20 mm post)", Y_BLOCK, Y_BLOCK + BLOCK["y"]],
                          ["hollow pivot shaft (25 x 2, the cables inside)", Y_TUBE0, Y_TUBE1],
                          ["6 mm spacer, block to rear bearings", *PIVOT_SPACERS[0]],
                          ["rear hub ring (10 mm)", Y_RHUB, Y_ROCK], ["rear arm (4 mm)", Y_ROCK, Y_ROCK + AT],
                          ["rear arm doubler", Y_ROCK + AT, Y_ROCK + 2 * AT],
                          ["two 61905 bearings, rear hub", Y_RHUB, Y_ROCK + 2 * AT],
                          ["1 mm spacer", *PIVOT_SPACERS[1]], ["front hub ring (10 mm)", Y_FHUB, Y_FRONT],
                          ["front arm (4 mm)", Y_FRONT, Y_FRONT + AT], ["front arm doubler", Y_FRONT + AT, Y_FRONT + 2 * AT],
                          ["1 mm spacer between the front bearings", *PIVOT_SPACERS[3]],
                          ["two 61905 bearings, front hub", Y_FHUB, Y_FBRG1],
                          ["1 mm spacer and circlip", Y_FBRG1, Y_CLIP + PSH["circlip_s"]],
                          ["actuator / damper band", Y_BAND0, Y_BAND0 + BAND_W],
                          ["bogie (4 mm)", Y_BOGIE, Y_BOGIE + AT], ["two bogie hub rings (10 mm)", Y_BSEAT, Y_BHUB],
                          ["two 6201 bearings, bogie hub", Y_BSEAT, Y_BSEAT + 2 * BBRG["B"]],
                          ["angle sensor cap", Y_BHUB, Y_BEND + 4.5 + 3.1],
                          ["middle motor inner end", round(min(1e9, Y_DROP - MOT["len"]), 1), round(Y_DROP, 1)],
                          ["wheel", Y_W - WW / 2, Y_W + WW / 2]],
                      "front_arm_y": round(Y_FRONT, 1), "actuator_damper_band_y": [Y_BAND0, Y_BAND0 + BAND_W],
                      "knee_pins_xz": {"rear_arm": [round(v, 1) for v in A_PT], "front_arm": [round(v, 1) for v in K_PT]},
                      "pivot_post": {"y": [Y_BLOCK, Y_BLOCK + BLOCK["y"]], "pinch_z": PIV["pinch_z"], "pinch_bolts": 2,
                                     "pinch_d": 4.0, "hinge_z": [PSH["od"] / 2, BLOCK["slit_top"][0]],
                                     "wall_pts": BLOCK_PTS, "floor_pts": [(x, BLOCK["z0"]) for x in BLOCK_FLOOR_X],
                                     "lip_pts": [(x, BLOCK["z1"]) for x in BLOCK_LIP_X]},
                      "bogie_bearings": {"spacing": BBRG["B"] + BH["gap"]},      # D-043 (CP-V3c)
                      "kingpin": {"seat_z": (Z_KB0 + Z_KB1 + BRG["B"]) / 2, "spacing": Z_KB1 - Z_KB0, "face_z": Z_KN_FACE,
                                  "spacer_d": IS["spacer_od"], "d": SB["d"], "thread": SB["thread"], "head_z": Z_HEAD,
                                  "servo_plate_z": Z_SPLATE},
                      "bogie_bolt": {"flange_y": Y_BFL, "flange_d": 2 * BH["fl_r"], "hole_d": BH["thread"], "flange_t": BH["fl_t"], "sections": [
                                         ["14 mm root at the flange", Y_BFL + BH["fl_t"], 2 * BH["root_r"]],
                                         ["11 mm neck, inner end", BH["neck"][0], BH["neck_d"]],
                                         ["12 mm at the collar", BH["collar_y0"], BH["d"]],
                                         ["12 mm at the seat", Y_BSEAT, BH["d"]]]},
                      "knee_pin_sections": {  # (section, y, diameter): load at the eye's middle
                          "load_y": Y_BAND_C,
                          "rear": [["8 mm at the tube wall", TUBE_ARMS["rocker"]["y0"] + TUBE_ARMS["rocker"]["sec"][1], KP["d"]],
                                   ["6 mm neck", KP["y_neck"], KP["neck_d"]], ["4 mm end", KP["y_step"], KP["end_d"]]],
                          "front": [["8 mm at the flange", Y_FRONT + AT + KP["fl_t"], KP["d"]],
                                    ["M8 thread root, if the nut is loose", Y_FRONT + AT, 6.47],
                                    ["6 mm neck", KP["y_neck"], KP["neck_d"]], ["4 mm end", KP["y_step"], KP["end_d"]]]},
                      "damper_pins_xz": {"front_arm": [round(v, 1) for v in PA_PT], "bogie": [round(v, 1) for v in PB_PT]},
                      "spin_turn_angles_deg": {"front": round(math.degrees(math.atan2(X_AX["F"], Y_W)), 1),
                                               "rear": round(math.degrees(math.atan2(-X_AX["R"], Y_W)), 1)}},
        "sweep": sw,
        "steer_sweep_min_gap_mm": st,
        "static_gaps_mm": sg,
        "differential": {"bar_yaw_at_stop_deg": round(psi20, 1), "link_len_rest_mm": [round(x, 1) for x in lens0],
                         "link_len_at_stop_mm": [round(x, 1) for x in lens20],
                         "note": "Links are ball-jointed; the length change at the stop is taken up by setting the "
                                 "bar ends on the link length at rest (an approximate linkage, Calculated here)"},
        "knee_lift": lift,
        "electronics": ebox,
        "sensors": view,
        "fasteners": {"rows": hw_rows, "clashes": f_hits, "drawn": len(hw_rows)},
        "all_pairs": group_hits,
        "invalid_solids": broken,
        "countersinks": sinks,
        "damper": damper,
        "mass": ms,
        "flats": flats,
        "tubes": tubes,
        "checks": checks,
        "all_ok": all(checks.values()),
    }
    (OUT / "rover2_checks.json").write_text(json.dumps(res, indent=1), encoding="utf-8")

    doc = App.newDocument("rover2")
    for n, s in allp.items():
        o = doc.addObject("Part::Feature", n)
        o.Shape = s
    doc.recompute()
    doc.saveAs(str(OUT / "rover2.FCStd"))
    Part.export([o for o in doc.Objects], str(OUT / "rover2.step"))
    pm = {n: {"stage": part_stage(n), "kind": part_kind(n), "joint": None} for n in allp}
    (OUT / "rover2_parts_map.json").write_text(json.dumps(pm, indent=0), encoding="utf-8")
    kdoc = App.newDocument("rover2_knee")
    kmap = {}
    for tag, kn in (("lower", lift["lower"]["knee_deg"]), ("rest", 0.0), ("raise", lift["raise"]["knee_deg"])):
        parts, _, _ = knee_pose_parts(body, sides, kn)
        for n, sh in parts.items():
            o = kdoc.addObject("Part::Feature", f"{tag}__{n}")
            o.Shape = sh
            kmap[f"{tag}__{n}"] = {"stage": 1, "kind": part_kind(n), "joint": tag}
    kdoc.recompute()
    kdoc.saveAs(str(OUT / "rover2_knee.FCStd"))
    (OUT / "rover2_knee_map.json").write_text(json.dumps(kmap, indent=0), encoding="utf-8")
    print(json.dumps({"lift": {k: lift[k] for k in ("raise", "lower")}, "act": {k: v for k, v in lift["actuator"].items()
                      if k != "table_knee_len_dh_force"}, "damper": damper, "lens": lr}, indent=1))
    print(json.dumps({"checks": checks, "min_gaps": mg, "steer": st, "static": sg, "clash_poses": len(sw["clashing_poses"]),
                      "first_clashes": sw["clashing_poses"][:3], "mass": {k: ms[k] for k in ("cad_g", "total_g", "com_cad_mm",
                      "com_z_with_allowances_mm", "com_x_with_allowances_mm")}}, indent=1))


if __name__ == "__main__":
    main()
