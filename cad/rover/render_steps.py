"""Build-step pictures for the rover manual (CP-8), drawn from the CAD so they always match it.

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/render_steps.py dump
    python cad/rover/render_steps.py draw
Step 1 (FreeCAD's Python) tessellates out/rover_base.FCStd and cuts small pieces of the sheets around two joints,
using out/parts_map.json (stage, kind, joint of every part) from build_rover.py. Writes out/steps_mesh.json
(not committed). Step 2 (any Python with matplotlib) draws product/rover/manual/img/*.png:
    one picture per assembly stage: parts added in that stage in colour, earlier parts faded, later parts hidden
    two exploded joints: bracket foot and deck column
The drawing is a plain orthographic painter's render: flat shading, triangles sorted far to near.
"""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
MESH = OUT / "steps_mesh.json"
IMG = HERE.parents[1] / "product" / "rover" / "manual" / "img"
R2IMG = OUT / "rover2_img"          # rover 2A concept pictures (internal design work)
E6IMG = HERE.parents[1] / "product" / "rover" / "manual_e6" / "img"   # the same, for the Explorer 6 manual (CP-R13)
E6SUB = "Drawn from the CAD. Coloured = this step; grey = already fitted. Wires not drawn."
GKIMG = HERE.parents[1] / "product" / "rover" / "manual_gecko" / "img"   # the Gecko manual (CP-B6)

DETAILS = {"foot_FL_a": ["bottom_plate", "bracket_FL"], "column_0": ["bottom_plate", "top_deck"]}
CLIP_HALF_MM = 9.0

COLOURS = {"Hop module": "#d35400", "Bottom plate": "#6b7a86", "Top deck": "#8796a1", "Motor bracket": "#4f7fa8",
           "Geared motor with encoder": "#2c7a4b", "motor shaft": "#9a9a9a", "65 mm wheel": "#2b2b2b",
           "2 x 18650 holder (cells bought locally)": "#c8a227", "ESP32-S3 board": "#2a4f9a",
           "Motor driver": "#b03a2e", "Motor driver (MDD3A)": "#b03a2e", "5 V regulator": "#6a3d9a",
           "Battery protection board": "#1f6f5c", "Carrier PCB rev 1": "#1d5c3a",
           "ESP32 sockets (on the carrier)": "#333333", "IMU (GY-521 MPU6050)": "#1f4e9a",
           "Laser sensor bracket": "#4f7fa8", "VL53L0X laser sensor": "#7b1fa2", "M3 x 10 bolt, nut, washers": "#c4c9cf",
           "Power switch": "#222222", "Sensor bracket": "#4f7fa8", "IR line module": "#2e7d32",
           "ADS1115 converter": "#6a3d9a",
           "Mast": "#4f7fa8", "Fork carriage": "#d35400", "Nut bracket": "#7d8b96", "8 mm guide rod": "#b8bec6",
           "SC8UU bearing block": "#9aa3ad", "T8 lead screw, 2 mm lead": "#8d6e63", "T8 lead nut": "#c99a2e",
           "3-8 mm flexible coupler": "#607d8b", "N20 lift motor": "#2c7a4b", "M3 brass standoff": "#c99a2e", "M3": "#c4c9cf",
           "Steering arm": "#d35400", "Bogie plate": "#4f7fa8", "Lazy-susan bearing": "#9aa3ad",
           "Steering servo (MG996R class)": "#222222", "Servo horn": "#eeeeee", "PCA9685 servo board": "#1f4e9a",
           "6 V servo supply (LM2596)": "#2a4f9a",
           "Off-road bottom plate": "#6b7a86", "Axle cradle": "#d35400", "Pivot hanger": "#4f7fa8",
           "M6 pivot bolt": "#c4c9cf", "Flanged bushing 6 x 8 x 6": "#c99a2e", "M6 spacer": "#9aa3ad",
           "M3 stop bolt": "#222222", "100 mm tyre": "#2b2b2b", "Deck cover": "#8796a1",
           # rover 2A (CP-R7)
           "Body tray": "#7d8790", "Wall doubler": "#7d8790", "Rocker bearing block": "#9aa3ad",
           "Rocker stub shaft": "#c4c9cf", "Drive board": "#1e7f5c", "Brain (ESP32-S3 carrier)": "#1d5c3a",
           "Motor battery pack": "#3a6ea5", "Control battery pack": "#5a8ec5", "Deck": "#a9b2bb",
           "Differential bracket": "#6b7a86", "Rear arm": "#d0a24c", "Rear arm doubler": "#d0a24c",
           "Front arm": "#2f8f9d", "Front arm doubler": "#2f8f9d", "Bogie": "#c9773a", "Bogie doubler": "#c9773a",
           "Differential bar": "#c0392b", "Differential link": "#c0392b", "Knee actuator (L16)": "#6a3d9a",
           "Oil damper": "#e0b000", "Angle sensor cap": "#1f4e9a", "Corner head": "#9aa3ad",
           "Corner head doubler": "#9aa3ad", "Knuckle": "#6f7a85", "Wheel motor": "#2c7a4b", "Hub": "#9a9a9a",
           "130 mm wheel": "#2b2b2b", "Steering servo": "#2f5d8a", "Servo plate": "#a9b2bb", "Standoffs": "#c99a2e",
           "Kingpin": "#c4c9cf", "Ball bearing": "#c4c9cf", "Pin, bolt, ball joint": "#c4c9cf"}

# (file, stage, title, view, [(part name, label)])
STEPS = [
    ("step1_brackets.png", 1, "Step 1: four L-brackets on the bottom plate", "iso",
     [("bracket_RL", "L-bracket (4): foot on the plate, upright at the outer edge"),
      ("foot_FR_a_top_nut", "nut + washers on top of the foot"),
      ("bottom_plate", "bottom plate, flanges at front and rear")]),
    ("step1_under.png", 1, "Step 1 from below: bolt heads under the plate", "under",
     [("foot_FL_a_bolt", "M3 x 10 bolt from below (8)"), ("foot_RR_b_bolt", "flat + spring washer under each head")]),
    ("step2_motors.png", 2, "Step 2: motors on the brackets", "iso",
     [("motor_FL", "motor, encoder end inward"), ("motorscrew_FL_a_bolt", "M3 x 8 through the slot (8)"),
      ("motor_RR", "check: nothing rubs the plate")]),
    ("step3_wheels.png", 3, "Step 3: wheels", "iso",
     [("wheel_FL", "wheel on its hex coupler"), ("wheel_RR", "coupler set screw on the shaft flat")]),
    ("step4_boards.png", 4, "Step 4: power parts and the IMU on the bottom plate", "top_iso",
     [("battery_holder", "2 x 18650 holder"), ("bms", "battery protection board (foam tape)"),
      ("switch", "motor switch in the rear flange"), ("imu", "IMU on 2 x 5 mm standoffs, under the carrier"),
      ("control_holder", "control pack holder (D-025)"), ("control_switch", "control switch")]),
    ("step5_deck.png", 5, "Step 5: six 40 mm columns and the top deck", "iso",
     [("column_2_standoff", "40 mm brass column (6)"), ("top_deck", "top deck, 20 mm hole grid"),
      ("column_5_upper_bolt", "M3 x 8 + washers on top")]),
    ("step6_carrier_bench.png", 6, "Step 6: on the bench, 8 x 10 mm standoffs on the carrier PCB", "iso",
     [("carrier_pcb", "carrier PCB rev 1"), ("mdd3a_L_0_standoff", "10 mm standoff (4 per MDD3A)")]),
    ("step7_carrier.png", 7, "Step 7: carrier PCB on the deck", "iso",
     [("carrier_0_standoff", "6 mm standoff on a deck grid hole (4)"), ("devkit_sockets", "ESP32 sockets")]),
    ("step6_controller.png", 8, "Step 8: ESP32, MDD3A drivers and 5 V regulator on the carrier", "iso",
     [("esp32_s3", "ESP32-S3 board, USB to the robot's left"), ("driver_L", "MDD3A (left motors)"),
      ("driver_R", "MDD3A (right motors)"), ("regulator_5v", "5 V regulator")]),
]
JOINT_PICS = [
    ("joint_foot.png", "foot_FL_a", "Bracket foot joint (8 of these), pulled apart"),
    ("joint_column.png", "column_0", "Deck column joint (6 of these), pulled apart"),
]
# Add-on packs: (FreeCAD file, parts map, pictures). Pack parts are stage 9 (after the base's stage 8).
PACKS = {
    "line": ("line_pack.FCStd", "line_parts_map.json", [
        ("line_pack.png", 9, "Line follower pack on the front flange", "iso",
         [("line_bracket", "sensor bracket: 4 bolts into the front flange grid"),
          ("ir_0", "IR module (4), 20 mm apart, facing down"), ("ads1115", "ADS1115 converter on foam tape")]),
    ]),
    "laser": ("laser_bracket.FCStd", "laser_parts_map.json", [
        ("laser_pack.png", 9, "FYP Pro: laser sensor bracket on the deck front", "iso",
         [("laser_bracket", "steel bracket: 3 bolts into deck grid holes"),
          ("laser_front", "laser sensor, front"), ("laser_front_left", "front-left (45 deg)"),
          ("laser_front_right", "front-right (45 deg)")]),
    ]),
    "forklift": ("forklift.FCStd", "forklift_parts_map.json", [
        ("forklift_pack.png", 9, "Forklift pack concept (CP-11), forks down", "iso",
         [("mast", "steel mast: 4 bolts into the front flange grid"), ("lift_motor", "N20 lift motor"),
          ("coupler", "flexible coupler"), ("rod_L", "8 mm guide rod (2)"),
          ("bearing_R", "SC8UU bearing block (2)"), ("carriage", "fork carriage, 80 mm forks"),
          ("lead_nut", "T8 lead nut on the nut bracket"),
          ("fork_laser", "FYP Pro: front laser sensor moves onto the forks")]),
    ]),
    "offroad": ("offroad.FCStd", "offroad_parts_map.json", [
        ("offroad_axle.png", 9, "Off-road pack (D-026): the front axle rocks on one bolt (deck lifted off)", "iso",
         [("axle_cradle", "axle cradle: both front motors bolt into it"),
          ("hanger_front", "pivot hanger (2), bolted under the deck"),
          ("pivot_bolt", "M6 pivot bolt with 2 bushings"), ("stop_bolt_L", "stop bolt (2): sets the +/-10 deg swing"),
          ("offroad_plate", "off-road plate: windows under the front motors"),
          ("tyre_FL", "100 mm tyre (4)"), ("column_0_standoff", "70 mm deck column (6)")]),
        ("offroad_robot.png", 11, "Off-road pack fitted: 100 mm tyres, taller deck, deck cover", "iso",
         [("deck_cover", "deck cover (dry weather only)"), ("tyre_FR", "100 mm tyres; the front axle rocks +/-10 deg")]),
    ]),
    "steering": ("steering.FCStd", "steering_parts_map.json", [
        ("steering_bogie.png", 9, "Forklift steering (D-024): rear motors on a turning bogie", "rear_iso",
         [("steer_arm", "steel arm: 4 bolts into the rear flange grid"),
          ("steer_servo", "servo on 4 x 8 mm standoffs, spline down"),
          ("bearing_upper", "lazy-susan bearing between arm and bogie"),
          ("bogie_plate", "bogie plate"), ("bogie_bracket_RL", "rear bracket, turned over, on 10 mm standoffs"),
          ("bogie_motor_RR", "rear motors keep driving"), ("bogie_wheel_RL", "turns +/-90 deg"),
          ("pca9685", "PCA9685 servo board (I2C, J14)"), ("servo_6v", "6 V servo supply (from J19)")]),
    ]),
    "rover2_knee": ("rover2_knee.FCStd", "rover2_knee_map.json", []),
    "crawler": ("crawler.FCStd", "crawler_parts_map.json", [
        ("gecko_underside.png", 1, "Salbotics Gecko from below: the magnet under the belly, 5 mm off the wall", "under",
         [("magnet_a", "N52 magnet pair on a steel keeper"), ("module_holder", "module holder in the 120 x 80 bay"),
          ("plate", "3 mm aluminium chassis plate"), ("wheel_FL", "60 mm wheel on an N20 motor (4)"),
          ("carrier", "brain carrier with two MDD3A"), ("pack", "2S pack on a tray"),
          ("payload", "camera (200 g)")]),
    ]),
    "rover2_hop": ("rover2_hop.FCStd", "rover2_hop_parts_map.json", [
        ("rover2_hop_fit.png", 2, "Hop module fit study (internal), cocked, deck lifted off", "top_iso",
         [("hop_springs", "2 springs on 8 mm rods (3 mm wire, 36 mm coils)"), ("hop_top", "top plate: 24 mm above the deck"),
          ("hop_cam", "snail cam, 84 mm: runs into both packs"), ("hop_motor", "worm gearmotor"),
          ("hop_lever", "2:1 lever"), ("hop_carriage", "carriage, lifted 60 mm"),
          ("motor_pack", "motor pack + control pack stacked"), ("drive_board", "drive board 38 mm forward")]),
    ]),
    "rover2": ("rover2.FCStd", "rover2_parts_map.json", [
        ("e6_step1_body.png", 1, "Explorer 6 step 1: body tray, clamp posts, hollow pivot shafts", "iso",
         [("tray", "aluminium tray (2 mm, one bent sheet)"), ("rocker_block_L", "clamp post (20 mm aluminium) inside the tray: wall, floor and lip screws"),
          ("rocker_shaft_L", "25 mm hollow pivot shaft: the arms turn on it, the cables run through it"),
          ("wall_doubler_L", "aluminium doubler inside the wall")]),
        ("e6_step2_deck.png", 2, "Explorer 6 step 2: batteries, drive board, brain, then the deck", "iso",
         [("motor_pack", "motor pack (3S2P)"), ("control_pack", "control pack"), ("drive_board", "drive board"),
          ("inline_plugs_L", "arm cable plugs on their bracket"), ("deck", "deck: 12 bolts into the tray lips"), ("diff_bracket", "differential bracket")]),
        ("e6_step3_rear_arm.png", 3, "Explorer 6 step 3: rear arms and the differential bar", "iso",
         [("rocker_L", "rear arm on 2 bearings (horn up)"), ("diff_bar", "differential bar on one bolt"),
          ("link_L", "link with ball joints, horn to bar"), ("sensor_cap_diff", "angle sensor cap (AS5600)"),
          ("pin_knee_rear_L", "knee actuator pin, rear")]),
        ("e6_step4_knee.png", 4, "Explorer 6 step 4: front arms and the knee actuators", "iso",
         [("front_arm_L", "front arm on the same shaft (2 bearings)"), ("actuator_L", "knee actuator L16, 50 mm"),
          ("pin_knee_front_L", "pin on the front arm's lever"), ("pin_damper_top_L", "damper pin (top)")]),
        ("e6_step5_bogie.png", 5, "Explorer 6 step 5: bogies and dampers", "iso",
         [("bogie_L", "bogie on 2 bearings and the 12 mm bolt"), ("damper_L", "oil damper, springs removed"),
          ("sensor_cap_bogie_L", "angle sensor cap over the bolt end"), ("pin_damper_bottom_L", "damper pin (bottom)")]),
        ("e6_step6_corners.png", 6, "Explorer 6 step 6: six corners: head, knuckle, kingpin, motor", "iso",
         [("head_F_L", "corner head (bent 5052), 4 x M3 to the arm"), ("knuckle_F_L", "knuckle on the 8 mm kingpin"),
          ("motor_M_L", "wheel motor on the knuckle"), ("head_M_L", "middle corner: same parts, locked")]),
        ("e6_step7_wheels.png", 7, "Explorer 6 step 7: steering servos and wheels", "iso",
         [("servo_F_L", "steering servo, spline down on the kingpin"), ("servo_plate_R_L", "servo plate on 4 standoffs"),
          ("wheel_M_L", "130 mm wheel on its hub"), ("wheel_F_L", "corner wheels steer +/-60 deg")]),
    ]),
}
VIEWS = {"left": (90.0, 0.0), "iso": (35.0, 28.0), "rear_iso": (145.0, 28.0), "under": (35.0, -38.0), "top_iso": (20.0, 55.0), "detail": (-60.0, 12.0)}


# ---------------------------------------------------------------- step 1: FreeCAD
def dump():
    sys.path.append(r"D:/Program Files/FreeCAD 1.1/bin")
    import FreeCAD as App
    import Part

    parts = json.loads((OUT / "parts_map.json").read_text(encoding="utf-8"))
    doc = App.openDocument(str(OUT / "rover_base.FCStd"))
    shapes = {o.Name: o.Shape for o in doc.Objects if hasattr(o, "Shape") and not o.Shape.isNull()}

    def mesh(shape, tol=0.25):
        pts, tris = shape.tessellate(tol)
        return {"pts": [[round(p.x, 2), round(p.y, 2), round(p.z, 2)] for p in pts], "tris": [list(t) for t in tris]}

    out = {"parts": {}, "details": {}}
    for name, info in parts.items():
        out["parts"][name] = dict(info, **mesh(shapes[name]))
    for joint, sheets in DETAILS.items():
        items = [n for n, i in parts.items() if i["joint"] == joint]
        bb = App.BoundBox()
        for n in items:
            bb.add(shapes[n].BoundBox)
        cx, cy = bb.Center.x, bb.Center.y
        d = {n: dict(parts[n], **mesh(shapes[n], 0.05)) for n in items}
        for s in sheets:
            box = Part.makeBox(2 * CLIP_HALF_MM, 2 * CLIP_HALF_MM, 400, App.Vector(cx - CLIP_HALF_MM, cy - CLIP_HALF_MM, -200))
            piece = shapes[s].common(box)
            if s.startswith("bracket"):  # keep the foot only, not the upright
                zb = shapes[s].BoundBox.ZMin
                piece = piece.common(Part.makeBox(400, 400, 4.0, App.Vector(-200, -200, zb - 0.01)))
            d["clip_" + s] = dict(parts[s], **mesh(piece, 0.1))
        out["details"][joint] = d
    MESH.write_text(json.dumps(out, separators=(",", ":")), encoding="utf-8")
    print("wrote", MESH, round(MESH.stat().st_size / 1e6, 1), "MB")


# ---------------------------------------------------------------- step 2: matplotlib
def colour_of(kind):
    if kind in COLOURS:
        return COLOURS[kind]
    if kind and kind.startswith("M3 brass standoff"):
        return COLOURS["M3 brass standoff"]
    return COLOURS["M3"]


def camera(view):
    az, el = (math.radians(a) for a in VIEWS[view])
    f = (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))  # towards the camera
    r = (-math.sin(az), math.cos(az), 0.0)
    u = (f[1] * r[2] - f[2] * r[1], f[2] * r[0] - f[0] * r[2], f[0] * r[1] - f[1] * r[0])
    return f, r, u


def subdivide(tri, max_edge):
    """Split triangles longer than max_edge into 4 until none is: the painter's sort (one depth per triangle) then
    stays right for big flat faces such as the off-road deck cover."""
    import numpy as np

    for _ in range(6):
        e = np.max(np.linalg.norm(tri - np.roll(tri, 1, axis=1), axis=2), axis=1)
        big = e > max_edge
        if not big.any():
            break
        t = tri[big]
        a, b, c = t[:, 0], t[:, 1], t[:, 2]
        ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
        new = np.concatenate([np.stack(q, axis=1) for q in ((a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca))])
        tri = np.concatenate([tri[~big], new])
    return tri


def render(ax, pieces, view, max_edge=None):
    """pieces: list of (pts Nx3 array, tris Mx3 array, rgb, fade). Returns a projector for 3D points.
    max_edge (mm): split bigger triangles first (used for the off-road pack's large cover)."""
    import numpy as np
    from matplotlib.collections import PolyCollection
    from matplotlib.colors import to_rgb

    f, r, u = (np.array(v) for v in camera(view))
    light = f * 0.55 + np.array([0.3, -0.2, 0.75])
    light /= np.linalg.norm(light)
    polys, cols, depth = [], [], []
    for pts, tris, rgb, fade in pieces:
        if len(tris) == 0:
            continue
        tri = pts[tris]                                        # (M, 3, 3)
        if max_edge:
            tri = subdivide(tri, max_edge)
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        shade = 0.42 + 0.58 * np.abs(n @ light)
        base = np.array(to_rgb(rgb))
        c = np.clip(base[None, :] * shade[:, None], 0, 1)
        if fade:
            c = c * 0.35 + 0.65 * np.array([0.93, 0.94, 0.95])
        polys.append(np.stack([tri @ r, tri @ u], axis=-1))
        cols.append(c)
        depth.append((tri @ f).mean(axis=1))
    polys, cols, depth = np.concatenate(polys), np.concatenate(cols), np.concatenate(depth)
    order = np.argsort(depth)
    ax.add_collection(PolyCollection(polys[order], facecolors=cols[order], edgecolors=cols[order], linewidths=0.25))
    allxy = polys.reshape(-1, 2)
    lo, hi = allxy.min(axis=0), allxy.max(axis=0)
    return (lambda p: (float(np.dot(p, r)), float(np.dot(p, u)))), lo, hi


def place_labels(ax, labels, lo, hi):
    """labels: list of ((x, y) anchor, text). Text goes in the left or right margin, spread so lines never cross."""
    w = hi[0] - lo[0]
    margin = 0.55 * w
    ax.set_xlim(lo[0] - margin, hi[0] + margin)
    span = hi[1] - lo[1]
    ax.set_ylim(lo[1] - 0.12 * span, hi[1] + 0.12 * span)
    mid = (lo[0] + hi[0]) / 2
    gap = 0.11 * span
    for side in ("L", "R"):
        group = sorted([lb for lb in labels if (lb[0][0] < mid) == (side == "L")], key=lambda lb: -lb[0][1])
        ys, prev = [], None
        for (x, y), _ in group:
            yy = y if prev is None else min(y, prev - gap)
            ys.append(yy)
            prev = yy
        low = lo[1] - 0.05 * span
        if ys and ys[-1] < low:  # pushed off the bottom: shift the column up
            ys = [v + (low - ys[-1]) for v in ys]
        tx = lo[0] - 0.08 * w if side == "L" else hi[0] + 0.08 * w
        for ((x, y), text), yy in zip(group, ys):
            ax.annotate(text, xy=(x, y), xytext=(tx, yy), ha="right" if side == "L" else "left", va="center",
                        fontsize=10, color="#1d2327",
                        arrowprops=dict(arrowstyle="-", color="#1d2327", lw=0.8, shrinkA=2, shrinkB=0),
                        bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#c3c9cf", lw=0.6))
            ax.plot([x], [y], "o", ms=3.5, color="#d35400", zorder=5)


def new_fig(title, sub="Drawn from the CAD (cad/rover). Coloured = this step; grey = already fitted. Wires not drawn."):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(11, 6.6), dpi=130)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.text(0.02, 0.96, title, fontsize=14, weight="bold", color="#1d2327", va="top")
    fig.text(0.02, 0.915, sub, fontsize=9, color="#5f6b73", va="top")
    fig.subplots_adjust(left=0.01, right=0.99, top=0.88, bottom=0.01)
    return plt, fig, ax


def draw_stage_pics(parts, arr, steps, max_edge=None, img=None, sub=None, also=None):
    img = img or IMG
    import numpy as np

    written = []
    for fname, stage, title, view, labels in steps:
        plt, fig, ax = new_fig(title, sub) if sub else new_fig(title)
        pieces = [(arr[n][0], arr[n][1], colour_of(p["kind"]), p["stage"] < stage)
                  for n, p in parts.items() if p["stage"] <= stage]
        proj, lo, hi = render(ax, pieces, view, max_edge)
        anchors = [(proj(arr[n][0].mean(axis=0)), text) for n, text in labels]
        place_labels(ax, anchors, lo, hi)
        front = parts.get("bottom_plate") or parts.get("offroad_plate") or parts.get("tray") or parts["plate"]
        fx = np.array(front["pts"])[:, 0].max()
        a, b = proj(np.array([fx + 8, 0, 0])), proj(np.array([fx + 48, 0, 0]))
        ax.annotate("FRONT", xy=b, xytext=a, fontsize=9, color="#d35400", weight="bold", ha="center", va="center",
                    arrowprops=dict(arrowstyle="-|>", color="#d35400", lw=1.4))
        fig.savefig(img / fname, bbox_inches="tight", pad_inches=0.25)
        if also:
            fig.savefig(also / fname, bbox_inches="tight", pad_inches=0.25)
        plt.close(fig)
        written.append(fname)
    return written


def draw():
    import numpy as np

    data = json.loads(MESH.read_text(encoding="utf-8"))
    parts = data["parts"]
    arr = {n: (np.array(p["pts"], dtype=float), np.array(p["tris"], dtype=int)) for n, p in parts.items()}
    IMG.mkdir(parents=True, exist_ok=True)
    written = draw_stage_pics(parts, arr, STEPS)
    for fname, joint, title in JOINT_PICS:
        plt, fig, ax = new_fig(title, "Drawn from the CAD (cad/rover). Pieces in the order they go on, bottom to top.")
        d = data["details"][joint]
        items = []
        for n, p in d.items():
            pts = np.array(p["pts"], dtype=float)
            z = pts[:, 2]
            key = z.mean()
            if p["kind"].startswith("M3 hex bolt"):  # rank a bolt by its head, the wide end
                r = np.hypot(pts[:, 0] - pts[:, 0].mean(), pts[:, 1] - pts[:, 1].mean())
                low_wide = r[z < z.min() + 0.6].max() > 2.2
                key = z.min() if low_wide else z.max()
            items.append((key, n, p, pts))
        items.sort(key=lambda it: it[0])
        pieces, anchors = [], []
        gap, cursor = 5.0, 0.0
        for k, (key, n, p, pts) in enumerate(items):  # stack along z: each piece starts above the last one
            moved = pts + np.array([0.0, 0.0, cursor - pts[:, 2].min()])
            cursor = moved[:, 2].max() + gap
            items[k] = (key, n, p, moved)
            pieces.append((moved, np.array(p["tris"], dtype=int), colour_of(p["kind"]), False))
        proj, lo, hi = render(ax, pieces, "detail")
        for key, n, p, pts in items:
            anchors.append((proj(pts.mean(axis=0)), detail_label(n, p["kind"])))
        place_labels(ax, anchors, lo, hi)
        fig.savefig(IMG / fname, bbox_inches="tight", pad_inches=0.25)
        plt.close(fig)
        written.append(fname)
    print("wrote", ", ".join(written), "in", IMG)


def detail_label(name, kind):
    if name.startswith("clip_"):
        return {"Bottom plate": "bottom plate (2 mm)", "Top deck": "top deck (2 mm)",
                "Motor bracket": "bracket foot (2 mm)"}.get(kind, kind)
    return (kind.replace("M3 hex bolt x ", "M3 x ").replace(" mm", " mm bolt", 1) if kind.startswith("M3 hex bolt")
            else kind.replace("M3 brass standoff", "brass standoff").replace("M3 ", ""))


def dump_pack(name):
    sys.path.append(r"D:/Program Files/FreeCAD 1.1/bin")
    import FreeCAD as App

    fcstd, pmap, _ = PACKS[name]
    parts = json.loads((OUT / pmap).read_text(encoding="utf-8"))
    doc = App.openDocument(str(OUT / fcstd))
    out = {"parts": {}}
    for o in doc.Objects:
        if hasattr(o, "Shape") and not o.Shape.isNull() and o.Name in parts:
            pts, tris = o.Shape.tessellate(0.25)
            out["parts"][o.Name] = dict(parts[o.Name], pts=[[round(p.x, 2), round(p.y, 2), round(p.z, 2)] for p in pts],
                                        tris=[list(t) for t in tris])
    path = OUT / f"{name}_mesh.json"
    path.write_text(json.dumps(out, separators=(",", ":")), encoding="utf-8")
    print("wrote", path)


def draw_pack(name):
    import numpy as np

    parts = json.loads((OUT / f"{name}_mesh.json").read_text(encoding="utf-8"))["parts"]
    arr = {n: (np.array(p["pts"], dtype=float), np.array(p["tris"], dtype=int)) for n, p in parts.items()}
    img = R2IMG if name.startswith(("rover2", "crawler")) else IMG
    img.mkdir(parents=True, exist_ok=True)
    also = {"rover2": E6IMG, "crawler": GKIMG}.get(name)
    if also:
        also.mkdir(parents=True, exist_ok=True)
    print("wrote", ", ".join(draw_stage_pics(parts, arr, PACKS[name][2], 8.0 if name == "offroad" else None, img,
                                              E6SUB if also else None, also)), "in", img)


def draw_rover2_knee():
    """Three side views of the left side, knees low / at rest / raised, from out/rover2_knee_mesh.json."""
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    parts = json.loads((OUT / "rover2_knee_mesh.json").read_text(encoding="utf-8"))["parts"]
    chk = json.loads((OUT / "rover2_checks.json").read_text(encoding="utf-8"))["knee_lift"]
    fig, axs = plt.subplots(3, 1, figsize=(10, 12), dpi=120)
    fig.text(0.02, 0.985, "Explorer 6 belly lift: the knee in each rocker", fontsize=14, weight="bold", va="top")
    fig.text(0.02, 0.965, "Left side, drawn from the CAD on flat ground. Purple: knee actuator. Teal: front arm. "
             "Yellow: damper. Front is on the left.", fontsize=9, color="#5f6b73", va="top")
    titles = {"lower": "Knees opened: body down {d} mm (sit / inchworm)", "rest": "Driving: knees at mid-stroke "
              "(the CP-R6 geometry)", "raise": "Knees closed: body up {u} mm (off a ridge)"}
    for ax, tag in zip(axs, ("lower", "rest", "raise")):
        ax.set_aspect("equal")
        ax.axis("off")
        pieces = []
        for n, p in parts.items():
            if p["joint"] != tag:
                continue
            pieces.append((np.array(p["pts"], dtype=float), np.array(p["tris"], dtype=int), colour_of(p["kind"]), False))
        proj, lo, hi = render(ax, pieces, "left")
        ax.plot([lo[0] - 20, hi[0] + 20], [0, 0], color="#5f6b73", lw=1.2)
        ax.set_xlim(lo[0] - 30, hi[0] + 30)
        ax.set_ylim(-15, 360)
        ax.set_title(titles[tag].format(d=-chk["lower"]["pivot_height_change_mm"], u=chk["raise"]["pivot_height_change_mm"]),
                     fontsize=11, loc="left")
    fig.subplots_adjust(left=0.01, right=0.99, top=0.94, bottom=0.01, hspace=0.12)
    R2IMG.mkdir(parents=True, exist_ok=True)
    E6IMG.mkdir(parents=True, exist_ok=True)
    fig.savefig(R2IMG / "rover2_knee.png", bbox_inches="tight", pad_inches=0.2)
    fig.savefig(E6IMG / "e6_knee.png", bbox_inches="tight", pad_inches=0.2)
    print("wrote rover2_knee.png")


def draw_rover2_stack():
    """Cut through the left side along y (body wall outward): what sits on the rocker shaft, the bogie bolt and
    beside them, in order, with their y positions from the CAD."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    lay = json.loads((OUT / "rover2_checks.json").read_text(encoding="utf-8"))["layout_mm"]
    rows = lay["pivot_stack_y"]
    col = {"tray": "#7d8790", "steel": "#7d8790", "block": "#9aa3ad", "washer": "#c4c9cf", "spacer": "#c4c9cf",
           "rear": "#d0a24c", "front": "#2f8f9d", "band": "#6a3d9a", "bogie": "#c9773a", "sensor": "#1f4e9a",
           "motor": "#2c7a4b", "wheel": "#2b2b2b"}
    fig, ax = plt.subplots(figsize=(11, 6.2), dpi=130)
    fig.text(0.02, 0.97, "Explorer 6: the left pivot stack, wall to wheel (cut along y)", fontsize=14, weight="bold", va="top")
    fig.text(0.02, 0.925, "y in mm from the robot's centre line, from the CAD. Each bar is one part on or beside the "
             "25 mm hollow pivot shaft and the 12 mm bogie bolt.", fontsize=9, color="#5f6b73", va="top")
    for i, (name, y0, y1) in enumerate(rows):
        c = next((v for k, v in col.items() if k in name), "#999999")
        ax.barh(i, y1 - y0, left=y0, color=c, edgecolor="#1d2327", lw=0.5)
        ax.text(max(y1, y0) + 2, i, f"{name}  ({y0:.1f} - {y1:.1f})", va="center", fontsize=9)
    ax.invert_yaxis()
    ax.set_yticks([])
    ax.set_xlabel("y (mm)")
    ax.set_xlim(min(r[1] for r in rows) - 5, rows[-1][2] + 120)
    for sp in ("top", "right", "left"):
        ax.spines[sp].set_visible(False)
    fig.subplots_adjust(left=0.02, right=0.98, top=0.88, bottom=0.1)
    fig.savefig(R2IMG / "rover2_pivot_stack.png", bbox_inches="tight", pad_inches=0.2)
    fig.savefig(E6IMG / "e6_pivot_stack.png", bbox_inches="tight", pad_inches=0.2)
    print("wrote rover2_pivot_stack.png")


if __name__ == "__main__":
    args = sys.argv[1:]
    if args[:1] == ["dump"]:
        dump_pack(args[1]) if len(args) > 1 else dump()
    elif args[:1] == ["knee"]:
        draw_rover2_knee()
        draw_rover2_stack()
    elif len(args) > 1:
        draw_pack(args[1])
    else:
        draw()
