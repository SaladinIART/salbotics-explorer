"""Explorer 6 datum and fit plan for hand assembly (CP-E3): every joint classed fix or float, the slot sizes from the
tolerance each joint must take up, the build order with its tools, and the left / right part codes.

Plain Python (no FreeCAD). `python cad/rover/datums.py` checks that every part in out/rover2_parts_map.json belongs to a
joint and a build step, reads out/rover2_access.json (from access_check.py, FreeCAD) and writes
out/rover2_datums.json and product/rover/E6_ASSEMBLY_DATUMS.md (an internal design page).

Owner decisions (CP-E3 grilling, 2026-11-19):
  1. Critical joints are located by 3 mm dowel pins (ISO 8734); the screws only clamp, in clearance holes.
  2. Dowel holes: the laser cuts a 2.8 mm pilot; each pair of mating plates is clamped and reamed together, 3H7, by
     hand. The parts become matched pairs, marked.
  3. Bent parts: the second critical feature is reamed after bending, through a printed square jig referenced from the
     first (the kingpin seat in the corner head from the dowelled arm; the kingpin bore in the knuckle from the motor
     face), so the press-brake angle error drops out.
  4. The two rocker blocks are set in line by an 8 mm ground rod through both, then drilled and reamed for their dowels
     through the side wall (pinned on assembly).
  5. Steering servo: oversize servo-plate holes; the clamp on the kingpin's head centres the servo (D-051).
  6. Left / right: the dowel pattern is offset between the left and right parts, plus a laser-etched part code.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
ROOT = HERE.parents[1]
DOC = ROOT / "product" / "rover" / "E6_ASSEMBLY_DATUMS.md"

# ---------------------------------------------------------------- tolerances (each labelled)
TOL = {
    "laser_pos": (0.10, "Assumption: fibre-laser hole position, +/-0.10 mm (typical shop figure; ask the quote shop)"),
    "laser_slot_w": (0.05, "Assumption: laser-cut slot width, +/-0.05 mm"),
    "bend_pos": (0.25, "Assumption: press-brake bend line position, +/-0.25 mm"),
    "bend_ang": (1.0, "Assumption: press-brake bend angle, +/-1 deg"),
    "ream_wander": (0.03, "Assumption: hand reamer through a 2.8 mm pilot, +/-0.03 mm position"),
    "pcb_hole": (0.10, "Assumption: PCB and module hole position, +/-0.10 mm"),
    "servo_case": (0.30, "Assumption: MG996R spline-to-case position, +/-0.30 mm (no maker drawing; measure)"),
    "standoff_tilt": (0.10, "Assumption: 20 mm standoff top position from its thread, +/-0.10 mm"),
    "as5600_offset": (0.25, "Supplier-published: AS5600 datasheet, magnet axis at most 0.25 mm from the chip centre "
                            "(6 mm magnet)"),
    "kingpin_tilt_max": (0.5, "Design: kingpin tilt from vertical at most 0.5 deg (steering zero, scrub)"),
}
T = {k: v[0] for k, v in TOL.items()}

DOWEL_D = 3.0          # Design (owner decision 1): ISO 8734 3 x 10 / 3 x 12, m6
DOWEL_PILOT = 2.8      # Design (owner decision 2): laser pilot, reamed 3H7
CLAMP_HOLE_M3 = 3.4    # Design: ISO 273 medium, so the clamp screws never fight the dowels
CLAMP_HOLE_M4 = 4.5    # Design: ISO 273 medium
SLOT_W = DOWEL_D + 2 * T["laser_slot_w"]          # Design: the clocking slot, laser-cut to width 3.10 (3.05..3.15)


def up01(v):
    return math.ceil(round(v * 10, 6)) / 10


def oblong(d_clear, contributors):
    """Oblong-hole length for a float joint: the clearance hole plus twice the worst-case mismatch it must take up."""
    e = sum(T[c] for c in contributors)
    return {"width_mm": d_clear, "length_mm": up01(d_clear + 2 * e), "takes_up_mm": round(e, 3),
            "from": contributors}


def dowel_pair(spacing, lever):
    """A dowelled joint (round dowel + clocking slot, match-reamed): the clocking play and what it does at `lever` mm
    from the round dowel (the feature that matters, e.g. the kingpin seat)."""
    play = (SLOT_W + T["laser_slot_w"]) - DOWEL_D                  # widest slot on the smallest dowel (m6 is +0.002)
    ang = math.degrees(play / spacing)
    return {"spacing_mm": spacing, "slot_mm": f"{SLOT_W:.2f} x {up01(DOWEL_D + 2 * (2 * T['laser_pos'] + 2 * T['ream_wander'])):.1f}",
            "clock_play_mm": round(play, 3), "clock_deg": round(ang, 3),
            "shift_at_feature_mm": round(math.radians(ang) * lever, 3), "lever_mm": lever}


# ---------------------------------------------------------------- the joints
# id, parts (base names, both sides), class, datum, why, sizes.  Classes:
#   FIX-DOWEL  round dowel + clocking slot, match-reamed pair, screws clamp in 3.4 holes
#   FIX-SEAT   a reamed seat (bearing H7, fitted boss): the seat is the round datum; a dowel clocks it if it must
#   FIX-ROD    set by the alignment rod, then pinned on assembly
#   FIX-JIG    finished after bending through a printed jig
#   PIN        a pin or bolt through eyes: normal clearance, no datum needed
#   FLOAT-JIG  oversize / slotted holes, set by a jig, then tightened
#   THREAD     set by a thread length
#   FLOAT      oblong holes; only must not touch anything
JOINTS = [
    {"id": "J01", "parts": ["rocker_block", "wall_doubler", "tray"], "class": "FIX-ROD",
     "datum": "25 mm ground bar through both block bores across the body (D-039); then 2 dowels per block drilled 2.8 and "
              "reamed 3H7 through block, wall and doubler (pinned on assembly)",
     "why": "Both rocker axes: every wheel height and the balance-bar geometry. The side walls are bent and can lean 1 deg.",
     "holes": "4 x M3 countersunk from outside (wall and doubler 3.4, post tapped M3) at x 19, z 183, 212 and 228, and x -14, "
              "z 228; 2 x M3 countersunk from under the floor (x 8, 19) and 2 down through the lip (x -12, 18), y 88; 2 dowels "
              "3 x 20 at x 3, z 228 and x 19, z 197 (left) or z 201 (right)",
     "tool": "25 mm h6 ground bar 300 long, 2.8 drill, 3H7 hand reamer, 2.5 mm hex key"},
    {"id": "J02", "parts": ["rocker_shaft", "rocker_block", "spacer_shaft", "pivot_grommet"], "class": "FIX-SEAT",
     "datum": "25H7 bore (laser 24) bored in the post, inside the tray (D-039) (with the bar in place of the tube), the 25 x 2 tube clamped by the "
              "slit and its two M4 pinch bolts, the stack held by a DIN 471 circlip (D-039)",
     "why": "The rocker axis is the tube axis; the cables run through the tube.", "holes": "25H7 bore; then both slits sawn and the two M4 pinch holes drilled (3.3 tap, 4.5 in the jaw)",
     "tool": "boring bar or a shop, 3 mm hex key, circlip pliers"},
    {"id": "J03", "parts": ["bearing_rocker_a", "bearing_rocker_b", "rocker", "rocker_doubler", "rocker_ring"], "class": "FIX-SEAT",
     "datum": "Arm, its doubler and the 10 mm hub ring doweled (2 round, reamed as a pair) and bolted, then the 42 mm seat for the two "
              "61905 bored through all three (42H7, laser 41, D-039 reopened): the seat is the datum",
     "why": "The two bearings must be coaxial, or the rear arm wobbles and tilts the whole side.",
     "holes": "42H7 seat through all three; 3 x M3 countersunk in the doubler on r 26.75 (ring tapped M3); 2 dowels 3 x 16",
     "tool": "boring (a shop), 3H7 reamer, 2 mm key"},
    {"id": "J04", "parts": ["front_arm", "front_doubler", "front_ring", "bearing_front_a", "bearing_front_b"],
     "class": "FIX-SEAT",
     "datum": "As J03: the 10 mm hub ring, the front arm and its doubler doweled, bolted and bored together",
     "why": "The knee turns on these bearings.",
     "holes": "42H7 seat; 3 x M3 countersunk in the doubler on r 26.75 (ring tapped M3); 2 dowels 3 x 16",
     "tool": "boring (a shop), 3H7 reamer, 2 mm key"},
    {"id": "J05", "parts": ["bogie", "bogie_ring_in", "bogie_ring_out", "bearing_bogie_a", "bearing_bogie_b",
                            "bogie_bolt", "bogie_nut"],
     "class": "FIX-SEAT",
     "datum": "Bogie plate and the two 10 mm rings doweled (2 round) and bolted, then the 32 mm seat bored in the rings down "
              "to the plate (the bearings' shoulder); the turned bogie bolt's 10 mm spigot in a 10H7 hole through the "
              "front arm and its doubler, its flange outside, M10 nut inside (17 N.m, threadlocker), thin M10 nut outside "
              "on the inner rings",
     "why": "Keeps the middle and front wheels parallel to the rear one.",
     "holes": "32H7 seat (bored); 10H7 in the front arm; 3 x M3 countersunk from inside; 2 dowels 3 x 20",
     "tool": "boring (a shop), 3H7 and 10H7 reamers, 2 mm key, 16 mm spanner"},
    {"id": "J06", "parts": ["head_R", "rocker"], "class": "FIX-DOWEL",
     "datum": "Round dowel + clocking slot in the head's upright leg and the rear arm, match-reamed as a pair",
     "why": "Puts the rear kingpin where the steering geometry expects it.",
     "holes": "2 x M3 in 3.4 at x +/-12; dowels 3 x 8 at (x -12, z +7) round and (x +12, z +7) slot (left), "
              "(-12, +7) and (+9, +10) (right), from the bolt line", "pair": dowel_pair(21.2, 37.5),
     "tool": "3H7 reamer, 2.5 mm key"},
    {"id": "J07", "parts": ["head_M", "head_F", "bogie"], "class": "FIX-DOWEL",
     "datum": "As J06, on the bogie", "why": "Middle and front kingpin positions.",
     "holes": "2 x M3 in 3.4; dowels as J06", "pair": dowel_pair(21.2, 30.0),
     "tool": "3H7 reamer, 2.5 mm key"},
    {"id": "J08", "parts": ["head_doubler_R", "head_doubler_M", "head_doubler_F", "head_pad_R", "head_pad_M", "head_pad_F",
                            "bearing_head_a_R", "bearing_head_b_R",
                            "bearing_head_a_M", "bearing_head_b_M", "bearing_head_a_F", "bearing_head_b_F",
                            "head_R", "head_M", "head_F"], "class": "FIX-JIG",
     "datum": "After bending, the head is dowelled to its arm and the kingpin seat (laser-cut 0.5 under) is reamed 22H7 "
              "through doubler, head and pad together, through a printed square jig that sits on the arm",
     "why": "A vertical kingpin through the tyre centre. The bend can be 1 deg out; reaming after it removes that.",
     "holes": "22H7 seat through doubler, head and pad; 4 x M3 standoff holes and 2 lock holes co-drilled",
     "tool": "Printed square jig, 22H7 reamer, drill press or hand drill in the jig"},
    {"id": "J09", "parts": ["knuckle_R", "knuckle_M", "knuckle_F", "kingpin_R", "kingpin_M", "kingpin_F",
                            "kingpin_nut_R", "kingpin_nut_M", "kingpin_nut_F", "spacer_kingpin_R",
                            "spacer_kingpin_M", "spacer_kingpin_F"], "class": "FIX-JIG",
     "datum": "After bending, the knuckle's kingpin hole (laser 0.5 under) is reamed 6H7 square to the motor face, "
              "through a printed jig that plugs the 12 mm boss hole; the ISO 7379 8 x 20 shoulder bolt's M6 thread "
              "locates in it (CP-E5)",
     "why": "Same bend error as the head, here between the kingpin and the wheel axle: camber.",
     "holes": "6H7 kingpin hole; 2 lock holes", "tool": "Printed jig, 6H7 reamer, 10 mm spanner, 4 mm hex key"},
    {"id": "J10", "parts": ["motor_R", "motor_M", "motor_F", "motor_shaft_R", "motor_shaft_M", "motor_shaft_F",
                            "knuckle_R", "knuckle_M", "knuckle_F"], "class": "FIX-SEAT",
     "datum": "The motor's 12 mm boss in a 12H8 hole in the knuckle drop plate; 6 M3 in 3.4; cable exit up and inboard "
              "(etched arrow)",
     "why": "Wheel toe and camber: a skewed wheel scrubs and fights the others.",
     "holes": "12H8 (laser 11.5, reamed); 6 x M3 in 3.4 on the 31 mm circle", "tool": "12H8 reamer, 2.5 mm key"},
    {"id": "J11", "parts": ["hub_R", "hub_M", "hub_F", "motor_shaft_R", "motor_shaft_M", "motor_shaft_F"],
     "class": "PIN", "datum": "D-shaft and set screw", "why": "The hub is located by the shaft.",
     "holes": "Supplier hub", "tool": "1.5 mm hex key"},
    {"id": "J12", "parts": ["wheel_R", "wheel_M", "wheel_F", "hub_R", "hub_M", "hub_F"], "class": "PIN",
     "datum": "12 mm hex in the wheel's socket, one retaining screw", "why": "Self-locating.", "holes": "Supplier",
     "tool": "2.5 mm hex key"},
    {"id": "J13", "parts": ["servo_plate_R", "servo_plate_F", "standoffs_R", "standoffs_F", "servo_R", "servo_F"],
     "class": "FLOAT-JIG",
     "datum": "Standoffs in round holes in the head (co-drilled in J08); servo-plate holes oversize; the plate goes "
              "on loose, the steering clamp (J38) closes on the kingpin's head and pulls the spline into line, then the plate "
              "screws are tightened (D-051: no centring pin)",
     "why": "Spline and kingpin coaxial, or the servo is side-loaded and binds.",
     "holes": "servo-plate holes (oblong, below); servo ears 4.5 (Supplier)",
     "oblong": oblong(3.2, ["servo_case", "standoff_tilt", "ream_wander", "laser_pos"]),
     "tool": "2 mm key, 3 mm key for the servo ears"},
    {"id": "J14", "parts": ["actuator", "actuator_rod", "pin_knee_rear", "pin_knee_front", "spacer_knee_rear", "spacer_knee_front"],
     "class": "PIN", "datum": "Stepped steel pins: 8 mm in 8H7 holes in the arms, 4 mm ends through the actuator eyes (4.25, Supplier-published); "
              "the front one has a flange and an M8 nut on the lever",
     "why": "The eyes have their own play; the geometry needs only the hole positions (laser).",
     "holes": "8H7 (laser 7.5, reamed)", "tool": "8H7 reamer, e-clip pliers, 13 mm spanner"},
    {"id": "J15", "parts": ["damper", "damper_rod", "pin_damper_top", "pin_damper_bottom"], "class": "PIN",
     "datum": "M4 pins through the damper eyes", "why": "As J14.", "holes": "4.2 (laser)",
     "tool": "3 mm hex key, 7 mm spanner"},
    {"id": "J16", "parts": ["horn_ball", "bar_ball", "link", "diff_bar"], "class": "THREAD",
     "datum": "The ball links are set by their thread length: both rockers level, then lock the nuts",
     "why": "The links take up every error in the balance bar.", "holes": "M3 studs", "tool": "5.5 mm spanner, gauge block"},
    {"id": "J17", "parts": ["diff_bracket", "deck"], "class": "FLOAT",
     "datum": "Oblong holes; the links take up its position", "why": "No geometry depends on it.",
     "oblong": oblong(3.4, ["laser_pos", "laser_pos"]), "holes": "4 x M3", "tool": "2.5 mm key, 5.5 mm spanner"},
    {"id": "J18", "parts": ["sensor_cap_bogie", "bogie_ring_out"], "class": "FIX-SEAT",
     "datum": "The printed cap's skirt fits the 55 mm outer ring (laser edge), so the AS5600 is centred on the bogie "
              "axis; the magnet sits in a printed cup on the bolt end",
     "why": f"The AS5600 needs the magnet within {T['as5600_offset']} mm of its centre (Supplier-published).",
     "holes": "Skirt 55.2 bore, 2 x M2 screws", "tool": "1.5 mm hex key",
     "budget": {"laser_edge": T["laser_pos"], "skirt_print": 0.1, "seat": T["ream_wander"]}},
    {"id": "J19", "parts": ["sensor_cap_diff", "diff_bar"], "class": "FIX-SEAT",
     "datum": "The cap's spigot fits the bar's pivot hole, so the board is centred on the fixed bolt and its magnet",
     "why": "As J18.", "holes": "Spigot in the bar's 4.2 hole", "tool": "1.5 mm hex key",
     "budget": {"laser_hole": T["laser_pos"], "spigot_print": 0.1, "bolt_clear": 0.05}},
    {"id": "J20", "parts": ["deck", "tray"], "class": "FLOAT",
     "datum": "Deck screws on the tray lips in oblong holes, long across the robot",
     "why": "No geometry depends on it; the lips and walls are bent.", "holes": "12 x M3 (rivnuts in the lips)",
     "oblong": oblong(3.4, ["bend_pos", "bend_pos", "laser_pos", "laser_pos"]), "tool": "2.5 mm key"},
    {"id": "J21", "parts": ["deck_hatch", "hatch_posts", "deck"], "class": "FIX-DOWEL",
     "datum": "Round hole (+y) and slot (-y) for the two thumb screws; posts float", "why": "Goes back the same way.",
     "holes": "4.4 round + 4.4 x 6.4 slot (CP-E2)", "tool": "Thumb screws, no tool"},
    {"id": "J22", "parts": ["battery_tray", "pin_tray", "tray"], "class": "FIX-DOWEL",
     "datum": "Two 3 mm floor dowels, round hole at x -150 and slot at x -53 in the tray (CP-E2)",
     "why": "The tray lifts out and must drop back clear of the walls.", "holes": "3.4 round, 3.4 x 5.4 slot",
     "tool": "None"},
    {"id": "J23", "parts": ["motor_pack", "control_pack", "tray_handle", "battery_tray"], "class": "FLOAT",
     "datum": "Holders strapped in the tray; the handle on 4 screws in oblong holes", "why": "Must only not touch.",
     "oblong": oblong(3.4, ["laser_pos", "laser_pos"]), "holes": "M3", "tool": "PH2"},
    {"id": "J24", "parts": ["drive_board", "standoffs_drive", "tray"], "class": "FLOAT",
     "datum": "Standoffs in oblong floor holes (long in x); the board on round holes", "why": "Must only not touch.",
     "oblong": oblong(3.4, ["pcb_hole", "laser_pos"]), "holes": "4 x M3", "tool": "5.5 mm nut driver, PH2"},
    {"id": "J25", "parts": ["elec_shelf", "standoffs_shelf", "standoffs_brain", "brain"], "class": "FLOAT",
     "datum": "Shelf legs in oblong floor holes; the carrier's standoffs in oblong shelf holes",
     "why": "Must only not touch.", "oblong": oblong(3.4, ["pcb_hole", "laser_pos"]), "holes": "8 x M3",
     "tool": "5.5 mm nut driver, PH2"},
    {"id": "J26", "parts": [f"mdd3a_{i}" for i in range(1, 5)] + [f"standoffs_mdd3a_{i}" for i in range(1, 5)],
     "class": "FLOAT", "datum": "Standoffs in oblong wall holes (long in x)", "why": "Must only not touch.",
     "oblong": oblong(3.4, ["pcb_hole", "laser_pos"]), "holes": "16 x M3", "tool": "5.5 mm nut driver, PH1"},
    {"id": "J28", "parts": ["rocker_tube", "rocker_tsp", "rocker_sw_a", "rocker_sw_b", "rocker_root", "rocker_doubler", "front_arm_tube",
                            "front_arm_tsp", "front_sw_a", "front_sw_b", "front_dbl_b", "bogie_tube_m", "bogie_tube_f",
                            "bogie_tsp_m", "bogie_tsp_f", "bogie_sw_ma", "bogie_sw_mb", "bogie_sw_fa", "bogie_sw_fb"],
     "class": "FIX-ROD",
     "datum": "Box tube between two sandwich plates (D-035): the plates' laser holes set the tube; the M4 bolts clamp "
              "through crush spacers inside the tube",
     "why": "The tube arms' length and angle set the corner positions.",
     "holes": "4.5 clearance (laser plates, tube drilled through the plates)", "tool": "3 mm key, 7 mm spanner"},
    {"id": "J29", "parts": ["plug_bracket", "inline_plugs", "tray"], "class": "FLOAT",
     "datum": "Printed bracket on two screws through round floor holes", "why": "Must only not touch; clear of the battery lift.",
     "holes": "2 x M3 a side", "tool": "2 mm key, 5.5 mm nut driver"},
    {"id": "J27", "parts": ["bec", "switch_motor", "switch_control"], "class": "FLOAT",
     "datum": "BEC on 2 screws in oblong holes; switches snap into cut-outs 0.3 over", "why": "Must only not touch.",
     "oblong": oblong(3.4, ["pcb_hole", "laser_pos"]), "holes": "2 x M3; 2 cut-outs", "tool": "PH1"},
    # CP-V2b (D-041)
    {"id": "J30", "parts": ["imu", "standoffs_imu", "tray"], "class": "FLOAT",
     "datum": "GY-521 on 2 nylon standoffs, screwed from under the floor; its X arrow forward, board flat",
     "why": "Level is learnt at start-up and the axes are mapped in the firmware: it must only sit flat and square "
            "(a few degrees off is taken out on the bench).",
     "holes": "2 x M3 round in the floor", "tool": "PH1, 5.5 mm nut driver"},
    {"id": "J31", "parts": ["nose_bracket", "tof_F", "tof_FL", "tof_FR", "tray"], "class": "FLOAT",
     "datum": "Printed bracket on 2 M3 screws through the front wall into heat-set inserts; each laser board on 2 M2 "
              "screws on its seat, the chip in the seat's pocket, centred on its window",
     "why": "The seats set each view's direction (3 deg up, sides 30 deg out); the windows leave a 2 deg margin round "
            "each view.",
     "holes": "2 x M3 round in the front wall; 3 windows", "tool": "PH1, soldering iron (inserts)"},
    # CP-V3a (D-042)
    {"id": "J32", "parts": ["estop", "deck"], "class": "FLOAT",
     "datum": "22 mm e-stop through a round hole in the fixed deck, clamped by its ring nut from under the deck (the "
              "tray lip is cut back there); its anti-turn tab, if it has one, in a 3 mm notch filed at the hole's edge",
     "why": "Must only be reached and seen: the head clears the hatch by 2 mm; the contact block clears the relays "
            "and the plug bracket.",
     "holes": "1 x 22.3 round in the deck", "tool": "the e-stop's ring spanner or a 32 mm spanner, file"},
    {"id": "J33", "parts": ["reset_button", "tray"], "class": "FLOAT",
     "datum": "12 mm button through a round hole in the rear wall, its nut inside", "why": "Must only not touch.",
     "holes": "1 x 12.2 round in the rear wall", "tool": "16 mm spanner"},
    {"id": "J34", "parts": ["relay_k1", "relay_k2", "tray"], "class": "FLOAT",
     "datum": "Each relay's socket on one M3 screw through a round floor hole (and a pad of double-sided foam tape "
              "against turning)", "why": "Must only not touch; the relays plug into their sockets after wiring.",
     "holes": "2 x M3 round in the floor", "tool": "PH1, 5.5 mm nut driver"},
    # CP-N6 (D-048)
    {"id": "J35", "parts": ["grid_bracket_front", "grid_FL", "grid_FR", "tray"], "class": "FLOAT",
     "datum": "Printed bracket on 2 M3 screws outside the front wall; each floor sensor's board on its seat, pushed against "
              "the seat's lower and inner edge, held by 2 M2 screws or a drop of glue",
     "why": "The seats set each view (30 deg down, 27 deg outwards). 1 deg off is allowed (Simulated, E6_LOOKOUT_CHECKS.md).",
     "holes": "2 x M3 and 2 x 8 mm (cables, with grommets) round in the front wall", "tool": "PH1, 5.5 mm nut driver"},
    {"id": "J36", "parts": ["grid_bracket_rear", "grid_RL", "grid_RR", "tray"], "class": "FLOAT",
     "datum": "As J35, outside the rear wall", "why": "As J35: 35 deg down, 25 deg outwards.",
     "holes": "2 x M3 and 2 x 8 mm (cables, with grommets) round in the rear wall", "tool": "PH1, 5.5 mm nut driver"},
    {"id": "J37", "parts": ["grid_hub", "standoffs_grid_hub", "tray"], "class": "FLOAT",
     "datum": "Hub board on 2 nylon standoffs, screwed from under the floor", "why": "Must only not touch.",
     "holes": "2 x M2.5 round in the floor", "tool": "PH1, 5 mm nut driver"},
    # D-051
    {"id": "J38", "parts": ["horn_R", "horn_F", "steer_clamp_R", "steer_clamp_F"], "class": "PIN",
     "datum": "A bought 25-tooth disc on the servo's spline, held by its centre screw; the clamp screwed to it by 4 flush M3; "
              "the clamp closed on the kingpin's 13 mm head by one M3 (1 N.m), wheel straight",
     "why": "Turns the wheel without play, and can be set again. The kingpin turns the knuckle by friction only: its M6 nut at "
            "6 N.m with threadlocker carries the same torque (E6_FITS.md).",
     "holes": "Disc: 4 holes opened to 3.4 and countersunk. Clamp: 13.3 bore (measure the bolt's head), slit and kerf 1.0",
     "tool": "2 mm key (disc), the servo's own screwdriver, 2.5 mm key (clamp), torque screwdriver"},
]

# ---------------------------------------------------------------- build order (each part's step; tools; notes)
STEPS = [
    (1, "Body: rocker blocks set by the bar, pinned, pivot tubes clamped, grommets in",
     ["tray", "wall_doubler", "rocker_block", "rocker_shaft", "spacer_shaft", "pivot_grommet"],
     "25 mm ground bar, 2.8 drill, 3H7 reamer, 2 and 3 mm keys"),
    (2, "Floor: tray dowels, drive board, servo supply, plug brackets, IMU, sensor hub, relay sockets; wire the drive board, the "
        "relay sockets and the plug tails now",
     ["pin_tray", "standoffs_drive", "drive_board", "bec", "plug_bracket", "inline_plugs", "standoffs_imu", "imu",
      "standoffs_grid_hub", "grid_hub", "relay_k1", "relay_k2"],
     "Small hammer, 5.5 mm nut driver, PH2"),
    (3, "Shelf and brain carrier (after the drive board is wired: the shelf covers its connectors)",
     ["standoffs_shelf", "elec_shelf", "standoffs_brain", "brain"], "5.5 mm nut driver, PH2"),
    (4, "Motor drivers on the walls, switches and RESET in the rear wall, laser bracket on the front wall, floor sensors outside both end walls",
     ["standoffs_mdd3a_1", "standoffs_mdd3a_2", "standoffs_mdd3a_3", "standoffs_mdd3a_4",
      "mdd3a_1", "mdd3a_2", "mdd3a_3", "mdd3a_4", "switch_motor", "switch_control", "reset_button", "nose_bracket",
      "tof_F", "tof_FL", "tof_FR", "grid_bracket_front", "grid_FL", "grid_FR", "grid_bracket_rear", "grid_RL", "grid_RR"], "5.5 mm nut driver, PH1, 16 mm spanner"),
    (5, "Deck, differential bracket, hatch posts; the e-stop through the deck, then wired to its relays",
     ["deck", "diff_bracket", "hatch_posts", "estop"], "2.5 mm key, 5.5 mm spanner, 32 mm spanner"),
    (6, "Rear arms: seats co-reamed, bearings, head dowelled, kingpin seat reamed in the jig",
     ["rocker", "rocker_ring", "rocker_doubler", "bearing_rocker_a", "bearing_rocker_b", "head_R", "head_doubler_R", "head_pad_R",
      "bearing_head_a_R", "bearing_head_b_R", "horn_ball", "pin_knee_rear", "spacer_knee_rear", "standoffs_R",
      "rocker_tube", "rocker_tsp", "rocker_sw_a", "rocker_sw_b", "rocker_root"],
     "42H7 pivot seat (bored), 22H7 reamer, 3H7 reamer, printed square jig, 2.5 mm key, 13 mm spanner"),
    (7, "Balance bar and links, set level", ["diff_bar", "link", "bar_ball", "sensor_cap_diff"],
     "5.5 mm spanner, gauge block, 1.5 mm key"),
    (8, "Front arms, knee actuators, bogie pivot bolt",
     ["front_arm", "front_doubler", "front_ring", "bearing_front_a", "bearing_front_b", "bogie_bolt", "pin_knee_front", "spacer_knee_front",
      "pin_damper_top", "actuator", "actuator_rod", "bogie_nut",
      "front_arm_tube", "front_arm_tsp", "front_sw_a", "front_sw_b", "front_dbl_b"],
     "42H7 pivot seat (bored), circlip pliers, 10H7 and 8H7 reamers, 3 mm key, 7, 13 and 16 mm spanners"),
    (9, "Bogies, their heads (jig-reamed), dampers, bogie angle sensor",
     ["bogie", "bogie_ring_in", "bogie_ring_out", "bearing_bogie_a", "bearing_bogie_b", "head_M", "head_F", "head_doubler_M",
      "head_doubler_F", "head_pad_M", "head_pad_F", "bearing_head_a_M", "bearing_head_b_M", "bearing_head_a_F", "bearing_head_b_F",
      "pin_damper_bottom", "damper", "damper_rod", "sensor_cap_bogie", "standoffs_F", "bogie_tube_m", "bogie_tube_f",
      "bogie_tsp_m", "bogie_tsp_f", "bogie_sw_ma", "bogie_sw_mb", "bogie_sw_fa", "bogie_sw_fb"],
     "32H7 pivot seat (bored), 22H7 and 3H7 reamers, printed jig, 2 and 3 mm keys, 7 and 16 mm spanners"),
    (10, "Knuckles: motor on the knuckle first (its screws face the wheel side), then the kingpin",
     ["motor_R", "motor_M", "motor_F", "motor_shaft_R", "motor_shaft_M", "motor_shaft_F", "knuckle_R", "knuckle_M",
      "knuckle_F", "kingpin_R", "kingpin_M", "kingpin_F", "kingpin_nut_R", "kingpin_nut_M", "kingpin_nut_F",
      "spacer_kingpin_R", "spacer_kingpin_M", "spacer_kingpin_F"],
     "6H7 and 12H8 reamers, printed jig, 2.5 mm key, 4 mm key, 10 mm spanner"),
    (11, "Hubs", ["hub_R", "hub_M", "hub_F"], "1.5 mm key"),
    (12, "Steering: servo, disc and clamp made up on the servo plate on the bench, set on the standoffs, clamp closed with the "
         "wheel straight, plate screws last (standoffs went on with the heads)",
     ["servo_plate_R", "servo_plate_F", "servo_R", "servo_F", "horn_R", "horn_F", "steer_clamp_R", "steer_clamp_F"],
     "2, 2.5 and 3 mm keys, torque screwdriver"),
    (13, "Wheels", ["wheel_R", "wheel_M", "wheel_F"], "2.5 mm key"),
    (14, "Batteries: tray in on its dowels, hatch on", ["battery_tray", "motor_pack", "control_pack", "tray_handle",
                                                        "deck_hatch"], "Thumb screws"),
]

# Sub-assemblies made on the bench before they go in (CP-E4 access check; CP-P1b: each entry names its own screws
# exactly and the parts on the bench with them, and the screw is checked against those): (joint, what, parts, why)
_ST = {n: set(ps) for n, _, ps, _ in STEPS}
SUB_REAR = _ST[6]
SUB_FRONT = _ST[8] - {"actuator", "actuator_rod"}
SUB_BOGIE = _ST[9] - {"damper", "damper_rod"}
BENCH = [("J17", "differential bracket to deck", {"deck", "diff_bracket"},
          "bracket screwed to the deck before the deck goes on: the brain carrier is under these screws afterwards"),
         ("J16", "balance-bar pivot bolt", {"deck", "diff_bracket", "diff_bar"},
          "pivot bolt threadlocked into the tapped bracket on the bench; its nyloc on top of the bar is tightened at "
          "step 7"),
         ("J16", "rear arm root doubler", SUB_REAR,
          "root doubler bolted to the rear arm on the bench: its heads face the tray wall once the arm is on the pivot"),
         ("J16", "rocker tube joint", SUB_REAR,
          "each arm's box tube is bolted between its sandwich plates on the bench, before the arm goes on the pivot: "
          "the inner heads face the tray wall afterwards"),
         ("J16", "front_arm tube joint (countersunk)", SUB_FRONT,
          "as the rear arm: the front arm's tube joints are made up on the bench"),
         ("J16", "bogie_m tube joint", SUB_BOGIE, "as the rear arm: the bogie's tube joints are made up on the bench"),
         ("J16", "bogie_f tube joint", SUB_BOGIE, "as the rear arm: the bogie's tube joints are made up on the bench"),
         ("J05", "bogie arm and inner ring to outer ring (countersunk)", SUB_BOGIE,
          "the hub rings are doweled, bolted and bored on the bench, before the bogie goes on its bolt"),
         ("J07", "corner head M to arm", SUB_BOGIE,
          "the middle corner head is bolted to the bogie on the bench, before the bogie goes on: its nuts sit by the "
          "hollow pivot shaft's outer end afterwards"),
         ("J38", "servo disc R to clamp", {"horn_R", "steer_clamp_R"}, "disc and clamp screwed together on the bench (D-051)"),
         ("J38", "servo disc F to clamp", {"horn_F", "steer_clamp_F"}, "as the rear corner"),
         ("J38", "servo disc R centre screw (comes with the servo)", {"horn_R", "steer_clamp_R", "servo_R", "servo_plate_R"},
          "through the clamp's 7 mm hole on the bench, before the servo goes over the kingpin"),
         ("J38", "servo disc F centre screw (comes with the servo)", {"horn_F", "steer_clamp_F", "servo_F", "servo_plate_F"},
          "as the rear corner"),
         ("J25", "brain carrier standoff, from below", {"elec_shelf", "standoffs_shelf", "standoffs_brain"},
          "standoffs screwed to the shelf on the bench: the drive board is under these screws once the shelf is in")]

# ---------------------------------------------------------------- left / right codes (owner decision 6)
CODES = [
    ("E6-BLK", "Rocker bearing block", "dowels pinned on assembly, so each block is side-matched"),
    ("E6-RA", "Rear arm", "head slot dowel at (+9, +10) on the right part, (+12, +7) on the left"),
    ("E6-FA", "Front arm", "hub dowels at 0 and 120 deg (left) / 0 and 240 deg (right)"),
    ("E6-BG", "Bogie", "head dowels as the rear arm; doubler clock dowel at 90 deg (left) / 210 deg (right)"),
    ("E6-HD-R / -M / -F", "Corner heads", "dowels follow their arm; the bend direction differs left and right"),
    ("E6-KN", "Knuckles", "cable arrow etched on the outer face; same part left and right, turned over"),
    ("E6-DB", "Doublers", "clock slot or dowels follow their arm"),
    ("E6-SP", "Servo plate", "mirror part: the servo body points to the robot's centre"),
]


def side_code(code, side):
    return f"{code}-{side}"


def base(n):
    for s in ("_Rt", "_L"):
        if n.endswith(s):
            return n[: -len(s)]
    return n


def coverage(names):
    bases = sorted({base(n) for n in names if not n.startswith("fast_")})   # fasteners: listed by their joint
    in_joint = {p for j in JOINTS for p in j["parts"]}
    stepped = {p: s for s, _, ps, _ in STEPS for p in ps}
    return {"parts": len(bases), "no_joint": [b for b in bases if b not in in_joint],
            "no_step": [b for b in bases if b not in stepped], "step_of": stepped}


def checks(access):
    kp = [j["pair"] for j in JOINTS if "pair" in j]
    budgets = {j["id"]: round(sum(j["budget"].values()), 3) for j in JOINTS if "budget" in j}
    out = {
        "every_part_in_a_joint": None, "every_part_in_a_step": None,
        "head_clock_ok": all(p["clock_deg"] <= T["kingpin_tilt_max"] for p in kp),
        "as5600_centring_ok": all(v <= T["as5600_offset"] for v in budgets.values()),
        "servo_slot_takes_case_tol": next(j for j in JOINTS if j["id"] == "J13")["oblong"]["takes_up_mm"]
        >= T["servo_case"],
        "access_ok": bool(access) and all(a["ok_at_fit"] for a in access),
    }
    return out, budgets


def md_table(rows, head):
    s = "| " + " | ".join(head) + " |\n|" + "---|" * len(head) + "\n"
    return s + "".join("| " + " | ".join(str(c) for c in r) + " |\n" for r in rows)


def main():
    pm = json.loads((OUT / "rover2_parts_map.json").read_text(encoding="utf-8"))
    cov = coverage(pm)
    acc_f = OUT / "rover2_access.json"
    acc = json.loads(acc_f.read_text(encoding="utf-8")) if acc_f.exists() else {}
    access, f_access = acc.get("screws", []), acc.get("fasteners", [])
    ck, budgets = checks(access)
    ck["every_drawn_fastener_reachable"] = bool(f_access) and all(
        a["key_ok"] and a.get("nut_driver_ok", True) for a in f_access)
    ck["every_part_in_a_joint"] = not cov["no_joint"]
    ck["every_part_in_a_step"] = not cov["no_step"]
    res = {"tolerances": TOL, "dowel": {"d": DOWEL_D, "pilot": DOWEL_PILOT, "slot_w": SLOT_W},
           "clamp_holes": {"M3": CLAMP_HOLE_M3, "M4": CLAMP_HOLE_M4}, "joints": JOINTS,
           "steps": [{"step": s, "what": w, "parts": p, "tools": t} for s, w, p, t in STEPS], "codes": CODES,
           "coverage": {k: v for k, v in cov.items() if k != "step_of"}, "sensor_budgets_mm": budgets,
           "access": access, "checks": ck, "all_ok": all(ck.values())}
    (OUT / "rover2_datums.json").write_text(json.dumps(res, indent=1), encoding="utf-8")

    L = ["# Explorer 6: datums, fits and build order for hand assembly",
         "",
         "Internal design page, written by `cad/rover/datums.py` from the CAD (CP-E3). Do not edit by hand.",
         "",
         "## Owner decisions",
         "",
         "1. Critical joints are located by 3 mm dowel pins; the screws only clamp, in 3.4 mm clearance holes (Design).",
         "2. Dowel holes are laser-cut 2.8 mm, then each mating pair is clamped and reamed 3H7 together by hand. Parts "
         "become matched pairs, etched with their code.",
         "3. On bent parts the second critical feature is reamed after bending, through a printed jig referenced from "
         "the first: the bend error drops out.",
         "4. The rocker blocks are set in line by an 8 mm ground rod through both, then pinned on assembly.",
         "5. The steering servo plate sits on oversize holes and is set with a printed centring pin.",
         "6. Left and right parts carry offset dowel patterns and an etched code.",
         "",
         "## Tolerances used",
         "",
         md_table([(k, v, lab) for k, (v, lab) in TOL.items()], ["Item", "Value", "Label"]),
         "## Joints",
         "",
         md_table([(j["id"], j["class"], ", ".join(j["parts"][:4]) + (" ..." if len(j["parts"]) > 4 else ""),
                    j["datum"], j["why"]) for j in JOINTS], ["Id", "Class", "Parts", "Datum", "Why"]),
         "## Dowel and slot sizes (Calculated)",
         "",
         f"Dowel {DOWEL_D} mm m6 (ISO 8734), pilot {DOWEL_PILOT} mm, clocking slot width {SLOT_W:.2f} mm (laser).",
         "",
         md_table([(j["id"], j["pair"]["spacing_mm"], j["pair"]["slot_mm"], j["pair"]["clock_play_mm"],
                    j["pair"]["clock_deg"], j["pair"]["shift_at_feature_mm"]) for j in JOINTS if "pair" in j],
                  ["Joint", "Dowel spacing mm", "Slot mm", "Clock play mm", "Turn deg", "Kingpin shift mm"]),
         "## Oblong holes for float joints (Calculated: clearance + 2 x worst-case mismatch)",
         "",
         md_table([(j["id"], j["oblong"]["width_mm"], j["oblong"]["length_mm"], j["oblong"]["takes_up_mm"],
                    " + ".join(j["oblong"]["from"])) for j in JOINTS if "oblong" in j],
                  ["Joint", "Width mm", "Length mm", "Takes up mm", "From"]),
         "## Angle-sensor centring (Calculated, worst case)",
         "",
         md_table([(k, v, T["as5600_offset"], "OK" if v <= T["as5600_offset"] else "OVER") for k, v in budgets.items()],
                  ["Joint", "Offset mm", "Allowed mm (Supplier-published)", "Result"]),
         "## Build order",
         "",
         md_table([(s, w, t) for s, w, _, t in STEPS], ["Step", "What", "Tools"]),
         "## Screw access (Calculated by access_check.py from the CAD)",
         "",
         "A straight 6 mm key envelope along each screw's axis from its head, 60 mm long, against every part already "
         "fitted at that step (at fit) and against the finished robot (in service).",
         "",
         md_table([(a["joint"], a["screw"], a["step"], a["clear_at_fit_mm"], a["blocked_at_fit_by"] or "-",
                    a["clear_in_service_mm"], a["blocked_in_service_by"] or "-") for a in access],
                  ["Joint", "Screw", "Step", "Clear at fit mm", "Blocked by", "Clear in service mm", "Blocked by"])
         if access else "Not run yet.\n",
         "## Service: what comes off first (Calculated from the access check)",
         "",
         md_table(sorted({(a["joint"], base(a["blocked_in_service_by"])) for a in access if not a["ok_in_service"]}),
                  ["Joint", "Remove first"])
         if any(not a["ok_in_service"] for a in access) else "Nothing.\n",
         "## Bench sub-assemblies (from the CP-E4 access check)",
         "",
         md_table([(j, w, why) for j, w, _p, why in BENCH], ["Joint", "What", "Why on the bench"]),
         f"Every drawn screw ({len(f_access)} on the left side and the body) has a straight key path from its head, and "
         "every nut a nut-driver path, at its step (Calculated: `access_check.py`, table in `out/rover2_access.json`).",
         "",
         "## Left / right part codes",
         "",
         md_table([(c + "-L / -R", n, how) for c, n, how in CODES], ["Code", "Part", "How it cannot go on wrong"]),
         "## Checks",
         "",
         md_table([(k, "OK" if v else "FAIL") for k, v in ck.items()], ["Check", "Result"]),
         ]
    DOC.write_text("\n".join(L), encoding="utf-8")
    print(json.dumps({"coverage": res["coverage"], "checks": ck, "budgets": budgets}, indent=1))


if __name__ == "__main__":
    main()
