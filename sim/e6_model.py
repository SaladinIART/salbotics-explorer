"""Explorer 6: one robot description, two simulators (CP-V9, D-040).

Reads cad/rover/out/rover2_links.json (written by cad/rover/e6_links.py from the CAD at rest) and writes:
    sim/explorer6/explorer6.xml   MuJoCo model (the robot)
    sim/explorer6/scene.xml       MuJoCo scene: the robot on a floor
    sim/explorer6/explorer6.urdf  URDF for ROS 2 (RViz, robot_state_publisher)
    sim/explorer6/explorer6_gz.urdf  the same robot for Gazebo (CP-V13): joints named *_joint (Gazebo needs names
                                  unique across links and joints), wheel / corner / knee controllers, IMU, the three
                                  laser cones, joint states and the true pose (topics under e6/)
Run:  python sim/e6_model.py          (--check: also settle the robot in MuJoCo and print the wheel loads)

Choices (owner grill, 2026-12-06): masses, centres of mass and inertias are the CAD's exact ones; the knees are hinges
driven by a speed-limited position servo; the differential bar is a coupling (MuJoCo equality, URDF mimic: right
rocker = - left rocker); contact and drawing use simple shapes (wheels as cylinders, one box per CAD part of 20 g or
more); the 597 g not drawn (wiring, fasteners) rides on the body. Every link's frame sits on its joint, axes as the CAD
(x forward, y left, z up), so both files carry the same numbers.
PLC view: one tag database, exported to two HMIs. Change the drawing, regenerate, and both stay in step.
"""
import argparse
import json
import math
from pathlib import Path
from xml.sax.saxutils import quoteattr

ROOT = Path(__file__).resolve().parents[1]
LINKS = ROOT / "cad" / "rover" / "out" / "rover2_links.json"
OUT = ROOT / "sim" / "explorer6"

# Actuator limits (labels as the repo's rules). Torques at the joint the actuator drives.
WHEEL_NM = 1.40          # Calculated (bench S2.7): 14.3 kg.cm at the MDD3A's 3 A limit, Pololu 37D 70:1 at 12 V
WHEEL_RAD_S = 150 / 60 * 2 * math.pi   # Supplier-published: 150 rpm no-load (70:1, 12 V)
SERVO_NM = 1.08          # Supplier-published (retail listings): MG996R about 11 kg.cm at 6 V
SERVO_RAD_S = math.radians(60) / 0.14  # Supplier-published (retail listings): 0.14 s per 60 deg at 6 V
KNEE_NM = round(200.0 * 0.0472, 2)     # Calculated: L16 200 N (Supplier-published) x the 47.2 mm least lever (CAD)
KNEE_STROKE_S = 6.25     # Supplier-published: L16 50 mm at 8 mm/s
FRICTION = (1.0, 0.005, 0.0001)        # Assumption: rubber on concrete, sliding mu 1.0 (CP-V10 varies it)
ROBOT_CONTYPE, ROBOT_CONAFF = 2, 1     # robot parts touch the world, never each other


def load():
    return json.loads(LINKS.read_text(encoding="utf-8"))


def mm(v):
    return [x / 1000.0 for x in v]


def fmt(v):
    return " ".join(f"{x:.6g}" for x in v)


def origin(link):
    j = link["joint"]
    return mm(j["origin_mm"]) if j else [0.0, 0.0, 0.0]


def rel(a, b):
    return [x - y for x, y in zip(a, b)]


def inertia_si(link):
    I = link["inertia_g_mm2"]
    return {k: v / 1e9 for k, v in I.items()}                 # g.mm2 -> kg.m2


def boxes(link, o):
    """(name, centre relative to the link frame, half sizes) in m."""
    out = []
    for n, (lo, hi) in link["boxes_mm"].items():
        c = [(a + b) / 2000.0 for a, b in zip(lo, hi)]
        h = [max((b - a) / 2000.0, 0.0005) for a, b in zip(lo, hi)]
        out.append((n, rel(c, o), h))
    return out


def children(d, parent):
    return [n for n, l in d["links"].items() if l["parent"] == parent]


def tof_dir(t):
    y, p = math.radians(t["yaw_deg"]), math.radians(t["pitch_up_deg"])
    return [math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), math.sin(p)]


# ---------------------------------------------------------------- MuJoCo
def mjcf(d):
    L, W = d["links"], d["wheel"]
    r, hw = W["d_mm"] / 2000.0, W["w_mm"] / 2000.0
    lines = []

    def body(name, indent):
        link = L[name]
        o = origin(link)
        po = origin(L[link["parent"]]) if link["parent"] else [0.0, 0.0, 0.0]
        sp = " " * indent
        pos = rel(o, po) if link["parent"] else [0.0, 0.0, 0.002]   # the root 2 mm up: it settles onto the floor
        lines.append(f'{sp}<body name="{name}" pos="{fmt(pos)}">')
        if not link["parent"]:
            lines.append(f'{sp}  <freejoint name="root"/>')
        else:
            j = link["joint"]
            if j["type"] == "wheel":
                lines.append(f'{sp}  <joint name="{name}" type="hinge" axis="{fmt(j["axis"])}"/>')
            else:
                lo, hi = (math.radians(v) for v in j["range_deg"])
                damp = f' damping="{d["damper_nms_rad"]:.6g}"' if name.startswith("bogie_") else ""
                lines.append(f'{sp}  <joint name="{name}" type="hinge" axis="{fmt(j["axis"])}" range="{lo:.6g} {hi:.6g}"'
                             f' limited="true"{damp}/>')
        I = inertia_si(link)
        lines.append(f'{sp}  <inertial pos="{fmt(rel(mm(link["com_mm"]), o))}" mass="{link["mass_g"] / 1000.0:.6g}" '
                     f'fullinertia="{fmt([I["ixx"], I["iyy"], I["izz"], I["ixy"], I["ixz"], I["iyz"]])}"/>')
        if name.startswith("wheel_"):
            lines.append(f'{sp}  <geom name="{name}" type="cylinder" size="{r:.6g} {hw:.6g}" euler="1.5708 0 0" '
                         f'class="wheel"/>')
        for n, c, h in boxes(link, o):
            lines.append(f'{sp}  <geom name="{n}" type="box" pos="{fmt(c)}" size="{fmt(h)}" class="part"/>')
        if not link["parent"]:
            s = d["sensors"]
            lines.append(f'{sp}  <site name="imu" pos="{fmt(mm(s["imu_mm"]))}" size="0.008"/>')
            for n, t in s["tof"].items():
                lines.append(f'{sp}  <site name="{n}" pos="{fmt(mm(t["pos_mm"]))}" zaxis="{fmt(tof_dir(t))}" '
                             f'size="0.006"/>')
        for c in children(d, name):
            body(c, indent + 2)
        lines.append(f"{sp}</body>")

    body("body", 4)
    wheels = [n for n in L if n.startswith("wheel_")]
    corners = [n for n in L if n.startswith("corner_")]
    knees = [n for n in L if n.startswith("front_")]
    knee_rad_s = math.radians(sum(abs(v) for v in L["front_L"]["joint"]["range_deg"])) / KNEE_STROKE_S
    act = []
    for n in wheels:
        act.append(f'    <velocity name="{n}" joint="{n}" kv="2" ctrlrange="{-WHEEL_RAD_S:.6g} {WHEEL_RAD_S:.6g}" '
                   f'forcerange="{-WHEEL_NM} {WHEEL_NM}"/>')
    for n in corners:
        lo, hi = (math.radians(v) for v in L[n]["joint"]["range_deg"])
        act.append(f'    <position name="{n}" joint="{n}" kp="20" kv="0.5" ctrlrange="{lo:.6g} {hi:.6g}" '
                   f'forcerange="{-SERVO_NM} {SERVO_NM}"/>')
    for n in knees:
        lo, hi = (math.radians(v) for v in L[n]["joint"]["range_deg"])
        act.append(f'    <intvelocity name="knee_{n[-1]}" joint="{n}" kp="200" kv="5" ctrlrange="{-knee_rad_s:.6g} '
                   f'{knee_rad_s:.6g}" actrange="{lo:.6g} {hi:.6g}" forcerange="{-KNEE_NM} {KNEE_NM}"/>')
    sens = ['    <accelerometer name="imu_acc" site="imu"/>', '    <gyro name="imu_gyro" site="imu"/>',
            '    <framequat name="imu_quat" objtype="site" objname="imu"/>']
    sens += [f'    <rangefinder name="{n}" site="{n}" cutoff="{t["range_mm"] / 1000.0:.6g}"/>'
             for n, t in d["sensors"]["tof"].items()]
    sens += [f'    <jointpos name="q_{n}" joint="{n}"/>' for n in L if L[n]["parent"] and not n.startswith("wheel_")]
    sens += [f'    <jointvel name="w_{n}" joint="{n}"/>' for n in wheels]
    head = [
        "<!-- Explorer 6 (CP-V9). Generated by sim/e6_model.py from cad/rover/out/rover2_links.json: do not edit. -->",
        '<mujoco model="explorer6">',
        '  <compiler angle="radian" autolimits="true"/>',
        '  <option timestep="0.002" integrator="implicitfast"/>',
        "  <default>",
        f'    <geom contype="{ROBOT_CONTYPE}" conaffinity="{ROBOT_CONAFF}" friction="{fmt(FRICTION)}" condim="4"/>',
        '    <default class="wheel"><geom rgba="0.15 0.15 0.15 1"/></default>',
        '    <default class="part"><geom rgba="0.62 0.65 0.7 1"/></default>',
        "  </default>",
        "  <worldbody>",
    ]
    tail = ["  </worldbody>", "  <equality>",
            '    <joint name="differential" joint1="rocker_R" joint2="rocker_L" polycoef="0 -1 0 0 0"/>',
            "  </equality>", "  <actuator>", *act, "  </actuator>", "  <sensor>", *sens, "  </sensor>", "</mujoco>", ""]
    return "\n".join(head + lines + tail)


def scene():
    return "\n".join([
        "<!-- Explorer 6 on a floor (CP-V9). Generated by sim/e6_model.py: do not edit. -->",
        '<mujoco model="explorer6_scene">',
        '  <include file="explorer6.xml"/>',
        "  <worldbody>",
        '    <light pos="0 0 3" dir="0 0 -1" directional="true"/>',
        f'    <geom name="floor" type="plane" size="5 5 0.1" contype="{ROBOT_CONAFF}" conaffinity="{ROBOT_CONTYPE}" '
        f'friction="{fmt(FRICTION)}" rgba="0.8 0.8 0.75 1"/>',
        "  </worldbody>",
        "</mujoco>", ""])


# ---------------------------------------------------------------- Gazebo (CP-V13)
# Owner grill 2026-12-07: the C++ node (ros2/salbotics_explorer_sim) drives these with the firmware's rover2.h maths;
# lasers as the 25 deg cone (7 x 7 rays, the node takes the nearest), as the MuJoCo SIL.
# Velocity-mode controllers: DART drives each joint at the asked speed with its torque capped at the URDF effort
# (WHEEL_NM, SERVO_NM, KNEE_NM), as a motor does. A torque-mode speed loop (MuJoCo's kv 2) chattered on DART's light
# wheels (explicit: p dt / I must stay under 2, wheel I about 4e-4 kg.m2) and /odom read 20 % short (CP-V13 test).
GZ_SERVO_KP = 10.0       # Design: corner speed asked per rad of angle error (rad/s per rad), capped at SERVO_RAD_S
GZ_KNEE_KP = 5.0         # Design: knee speed per rad of error, capped at the L16 stroke speed (the node ramps too)
LASER_RAYS = 7           # Assumption (as sim/sil): 7 x 7 rays across the cone, the nearest return
LASER_FOV_DEG = 25.0     # Supplier-published: VL53L0X
LASER_MIN_M = 0.03       # Supplier-published: VL53L0X
BAR_K, BAR_C = 2000.0, 2.0              # Design: the differential bar as a stiff torsion spring (N.m/rad, N.m.s/rad);
                                        # c 20 was unstable (DART adds these torques explicitly: c dt / I must stay under
                                        # 2 for a rocker of about 0.005 kg.m2) and jammed the knees (CP-V13 test).
                                        # Gazebo's DART ignores <mimic> and no engine takes a closed loop (owner grill
                                        # 2026-12-07); the plugin is ros2/salbotics_explorer_sim/src/differential_bar.cpp
GZ_LASER_NAME = {"tof_F": "laser_front", "tof_FL": "laser_front_left", "tof_FR": "laser_front_right"}
# AI example (CP-13, design study: Explorer 6 has no camera; Gazebo only, in explorer6_gz_camera.urdf, launch camera:=true).
# Opt-in because any rendered camera slows the sim: real-time factor 0.28 without, 0.23 at 5 Hz, 0.20 at 15 Hz (320 x 240
# the same), on this PC, headless (Simulated, 2026-12-10). A front camera above the front laser, at the
# body's front top edge, pitched down so the floor 0.3-3 m ahead and a 150 mm kerb are in view. Massless (a sensor
# frame, like the lasers): a real camera and mount would add mass to the CAD first.
CAMERA_POS_MM = (190.0, 0.0, 268.0)   # Design: inside the body's front top corner (bbox x 193.7, z 278.5)
CAMERA_PITCH_DOWN_DEG = 15.0          # Design
CAMERA_HFOV_DEG = 70.0                # Assumption: a typical small USB / CSI camera
CAMERA_W, CAMERA_H = 640, 480         # Assumption: a common detector input size
CAMERA_HZ = 15                        # Design: enough for a detector at walking pace, light on the PC
CAMERA_CLIP_M = (0.05, 20.0)          # Design


def gz_name(name):
    return f"{name}_joint"


def gz_blocks(d, camera=False):
    L, s = d["links"], d["sensors"]
    out = []
    for n in L:
        if n.startswith("wheel_"):
            out += [f'  <gazebo reference="{n}"><mu1>{FRICTION[0]:g}</mu1><mu2>{FRICTION[0]:g}</mu2></gazebo>']
    plug = []
    for n in L:
        if n.startswith("wheel_"):
            plug.append(f'    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">'
                        f'<joint_name>{gz_name(n)}</joint_name><topic>e6/{n}/cmd_vel</topic></plugin>')
    for n in L:
        if n.startswith("corner_") or n.startswith("front_"):
            kp, cap = ((GZ_SERVO_KP, SERVO_RAD_S) if n.startswith("corner_") else
                       (GZ_KNEE_KP, math.radians(sum(abs(v) for v in L[n]["joint"]["range_deg"])) / KNEE_STROKE_S))
            topic = f"e6/{n}/cmd_pos" if n.startswith("corner_") else f"e6/knee_{n[-1]}/cmd_pos"
            plug.append(f'    <plugin filename="gz-sim-joint-position-controller-system" '
                        f'name="gz::sim::systems::JointPositionController"><joint_name>{gz_name(n)}</joint_name>'
                        f'<topic>{topic}</topic><use_velocity_commands>true</use_velocity_commands><p_gain>{kp:g}</p_gain>'
                        f'<i_gain>0</i_gain><d_gain>0</d_gain><cmd_max>{cap:.6g}</cmd_max><cmd_min>{-cap:.6g}</cmd_min>'
                        f'</plugin>')
    plug.append(f'    <plugin filename="e6_differential_bar" name="e6::DifferentialBar"><left_joint>rocker_L_joint'
                f'</left_joint><right_joint>rocker_R_joint</right_joint><stiffness>{BAR_K:g}</stiffness>'
                f'<damping>{BAR_C:g}</damping></plugin>')
    plug.append('    <plugin filename="e6_wheel_current" name="e6::WheelCurrent">' +
                "".join(f"<wheel>{n}</wheel>" for n in L if n.startswith("wheel_")) +
                f'<amps_per_nm>{3.0 / WHEEL_NM:.6g}</amps_per_nm><filter_s>0.1</filter_s></plugin>')   # CP-V14: the Kerb touch current
    plug.append('    <plugin filename="gz-sim-joint-state-publisher-system" '
                'name="gz::sim::systems::JointStatePublisher"><topic>e6/joint_states</topic></plugin>')
    plug.append('    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">'
                '<odom_frame>world</odom_frame><robot_base_frame>base_link</robot_base_frame>'
                '<odom_topic>e6/ground_truth</odom_topic><dimensions>3</dimensions>'
                '<odom_publish_frequency>50</odom_publish_frequency></plugin>')
    out += ["  <gazebo>", *plug, "  </gazebo>"]
    out += ['  <gazebo reference="imu_link"><sensor name="imu" type="imu"><always_on>1</always_on>'
            '<update_rate>1000</update_rate><topic>e6/imu</topic></sensor></gazebo>']
    half = math.radians(LASER_FOV_DEG) / 2
    ang = (f"<samples>{LASER_RAYS}</samples><resolution>1</resolution><min_angle>{-half:.6g}</min_angle>"
           f"<max_angle>{half:.6g}</max_angle>")
    for n, t in s["tof"].items():
        g = GZ_LASER_NAME[n]
        out.append(f'  <gazebo reference="{g}"><sensor name="{g}" type="gpu_lidar"><always_on>1</always_on>'
                   f'<update_rate>30</update_rate><topic>e6/{g}</topic><lidar><scan><horizontal>{ang}</horizontal>'
                   f'<vertical>{ang}</vertical></scan><range><min>{LASER_MIN_M:g}</min>'
                   f'<max>{t["range_mm"] / 1000.0:.6g}</max><resolution>0.001</resolution></range></lidar>'
                   f'</sensor></gazebo>')
    if not camera:
        return out
    near, far = CAMERA_CLIP_M
    out.append(f'  <gazebo reference="camera_link"><sensor name="camera" type="camera"><always_on>1</always_on>'
               f'<update_rate>{CAMERA_HZ}</update_rate><topic>e6/camera/image</topic>'
               f'<gz_frame_id>camera_link</gz_frame_id><camera><horizontal_fov>{math.radians(CAMERA_HFOV_DEG):.6g}'
               f'</horizontal_fov><image><width>{CAMERA_W}</width><height>{CAMERA_H}</height><format>R8G8B8</format>'
               f'</image><clip><near>{near:g}</near><far>{far:g}</far></clip></camera></sensor></gazebo>')
    return out


# ---------------------------------------------------------------- URDF
def urdf(d, gz=False, camera=False):
    L, W = d["links"], d["wheel"]
    r, w = W["d_mm"] / 2000.0, W["w_mm"] / 1000.0
    jn = gz_name if gz else (lambda n: n)
    out = ['<?xml version="1.0"?>',
           "<!-- Explorer 6 (CP-V9). Generated by sim/e6_model.py from cad/rover/out/rover2_links.json: do not edit. -->",
           '<robot name="explorer6">',
           '  <material name="part"><color rgba="0.62 0.65 0.7 1"/></material>',
           '  <material name="tyre"><color rgba="0.15 0.15 0.15 1"/></material>']
    for name, link in L.items():
        o = origin(link)
        I = inertia_si(link)
        out.append(f'  <link name="{name}">')
        out.append("    <inertial>")
        out.append(f'      <origin xyz="{fmt(rel(mm(link["com_mm"]), o))}" rpy="0 0 0"/>')
        out.append(f'      <mass value="{link["mass_g"] / 1000.0:.6g}"/>')
        out.append(f'      <inertia ixx="{I["ixx"]:.6g}" ixy="{I["ixy"]:.6g}" ixz="{I["ixz"]:.6g}" iyy="{I["iyy"]:.6g}" '
                   f'iyz="{I["iyz"]:.6g}" izz="{I["izz"]:.6g}"/>')
        out.append("    </inertial>")
        shapes = []
        if name.startswith("wheel_"):
            shapes.append(("0 0 0", "1.5708 0 0", f'<cylinder radius="{r:.6g}" length="{w:.6g}"/>', "tyre"))
        for _, c, h in boxes(link, o):
            shapes.append((fmt(c), "0 0 0", f'<box size="{fmt([2 * v for v in h])}"/>', "part"))
        for xyz, rpy, g, mat in shapes:
            out += [f"    <visual><origin xyz=\"{xyz}\" rpy=\"{rpy}\"/><geometry>{g}</geometry>"
                    f"<material name=\"{mat}\"/></visual>",
                    f"    <collision><origin xyz=\"{xyz}\" rpy=\"{rpy}\"/><geometry>{g}</geometry></collision>"]
        out.append("  </link>")
    for name, link in L.items():
        if not link["parent"]:
            continue
        j = link["joint"]
        xyz = rel(origin(link), origin(L[link["parent"]]))
        if j["type"] == "wheel":
            out.append(f'  <joint name="{jn(name)}" type="continuous">')
            lim = f'    <limit effort="{WHEEL_NM}" velocity="{WHEEL_RAD_S:.6g}"/>'
        else:
            lo, hi = (math.radians(v) for v in j["range_deg"])
            eff, vel = ((SERVO_NM, SERVO_RAD_S) if name.startswith("corner_") else
                        (KNEE_NM, math.radians(sum(abs(v) for v in j["range_deg"])) / KNEE_STROKE_S)
                        if name.startswith("front_") else (100.0, 10.0))   # rocker, bogie: passive (their stops)
            out.append(f'  <joint name="{jn(name)}" type="revolute">')
            lim = f'    <limit lower="{lo:.6g}" upper="{hi:.6g}" effort="{eff:.6g}" velocity="{vel:.6g}"/>'
        out += [f'    <parent link="{link["parent"]}"/>', f'    <child link="{name}"/>',
                f'    <origin xyz="{fmt(xyz)}" rpy="0 0 0"/>', f'    <axis xyz="{fmt(j["axis"])}"/>', lim]
        if name.startswith("bogie_"):
            out.append(f'    <dynamics damping="{d["damper_nms_rad"]:.6g}"/>')
        if j.get("mimic") and not gz:                         # Gazebo: the bar plugin instead (gz_blocks)
            out.append(f'    <mimic joint="{jn(j["mimic"]["joint"])}" multiplier="{j["mimic"]["multiplier"]:g}" offset="0"/>')
        out.append("  </joint>")
    s = d["sensors"]                                           # sensor frames (x along the beam, ROS convention)
    frames = [("imu_link", mm(s["imu_mm"]), (0.0, 0.0, 0.0))]
    frames += [((GZ_LASER_NAME[n] if gz else f"{n}_link"), mm(t["pos_mm"]), (0.0, -math.radians(t["pitch_up_deg"]), math.radians(t["yaw_deg"])))
               for n, t in s["tof"].items()]
    if camera:                                                 # CP-13 design study: the camera frame (Gazebo only)
        frames.append(("camera_link", mm(CAMERA_POS_MM), (0.0, math.radians(CAMERA_PITCH_DOWN_DEG), 0.0)))
    for n, p, rpy in frames:
        out += [f'  <link name="{n}"/>', f'  <joint name="{n}_joint" type="fixed">', '    <parent link="body"/>',
                f'    <child link="{n}"/>', f'    <origin xyz="{fmt(p)}" rpy="{fmt(rpy)}"/>', "  </joint>"]
    if gz:
        out += gz_blocks(d, camera)
    out += ["</robot>", ""]
    return "\n".join(out)


def generate():
    d = load()
    return {"explorer6.xml": mjcf(d), "scene.xml": scene(), "explorer6.urdf": urdf(d), "explorer6_gz.urdf": urdf(d, gz=True),
            "explorer6_gz_camera.urdf": urdf(d, gz=True, camera=True)}


def write():
    OUT.mkdir(parents=True, exist_ok=True)
    for n, text in generate().items():
        (OUT / n).write_text(text, encoding="utf-8", newline="\n")
    return OUT


def settle(seconds=2.0):
    """Drop the robot on the floor, actuators holding 0. Returns (model, data, wheel normal loads N by wheel)."""
    import mujoco
    import numpy as np
    m = mujoco.MjModel.from_xml_path(str(OUT / "scene.xml"))
    dt = mujoco.MjData(m)
    mujoco.mj_forward(m, dt)
    for _ in range(int(seconds / m.opt.timestep)):
        mujoco.mj_step(m, dt)
    loads = {}
    f6 = np.zeros(6)
    floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    for i in range(dt.ncon):
        c = dt.contact[i]
        other = c.geom2 if c.geom1 == floor else c.geom1 if c.geom2 == floor else None
        if other is None:
            continue
        mujoco.mj_contactForce(m, dt, i, f6)
        n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, other)
        loads[n] = loads.get(n, 0.0) + f6[0]
    return m, dt, loads


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    print("wrote", write())
    if a.check:
        m, dt, loads = settle()
        print({k: round(v, 1) for k, v in sorted(loads.items())}, "sum", round(sum(loads.values()), 1), "N")


if __name__ == "__main__":
    main()
