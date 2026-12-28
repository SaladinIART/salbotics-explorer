"""CP-V13 (D-040): Explorer 6 in Gazebo, driven from ROS 2. Checks the generated Gazebo model, the package wiring and
the last drive check (sim/out/e6_gazebo_check.json, written in WSL by ros2/salbotics_explorer_sim/scripts/drive_check.py).
Gazebo itself runs only in WSL (product/rover/ROS2.md section 2c)."""
import importlib.util
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PKG = ROOT / "ros2" / "salbotics_explorer_sim"
spec = importlib.util.spec_from_file_location("e6_model", ROOT / "sim" / "e6_model.py")
E6 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(E6)
GZ = ET.fromstring((ROOT / "sim" / "explorer6" / "explorer6_gz.urdf").read_text(encoding="utf-8"))
LINKS_KG = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_links.json").read_text(encoding="utf-8"))["totals"]["total_g"] / 1000


def plugins():
    return [p for g in GZ.findall("gazebo") for p in g.findall("plugin")]


def test_gazebo_model_matches_the_ros_model_with_unique_joint_names_and_no_mimic():
    ros = ET.fromstring((ROOT / "sim" / "explorer6" / "explorer6.urdf").read_text(encoding="utf-8"))
    moving = {j.get("name") for j in ros.findall("joint") if j.get("type") != "fixed"}
    gz = {j.get("name") for j in GZ.findall("joint") if j.get("type") != "fixed"}
    assert gz == {f"{n}_joint" for n in moving}
    links = {l.get("name") for l in GZ.findall("link")}
    assert not links & {j.get("name") for j in GZ.findall("joint")}
    assert {"laser_front", "laser_front_left", "laser_front_right", "imu_link"} <= links
    assert GZ.find(".//mimic") is None                        # DART ignores it: the bar plugin instead
    mass = sum(float(l.find("inertial/mass").get("value")) for l in GZ.findall("link") if l.find("inertial") is not None)
    assert abs(mass - LINKS_KG) < 0.001


def test_controllers_bar_and_publishers():
    ps = plugins()
    wheels = [p for p in ps if p.get("name") == "gz::sim::systems::JointController"]
    pos = [p for p in ps if p.get("name") == "gz::sim::systems::JointPositionController"]
    assert sorted(p.findtext("joint_name") for p in wheels) == sorted(f"wheel_{w}_joint" for w in
                                                                      ("RL", "ML", "FL", "RR", "MR", "FR"))
    assert len(pos) == 6 and all(p.findtext("use_velocity_commands") == "true" for p in pos)
    bar = [p for p in ps if p.get("name") == "e6::DifferentialBar"]
    assert len(bar) == 1 and float(bar[0].findtext("stiffness")) == E6.BAR_K and float(bar[0].findtext("damping")) == 2.0
    names = {p.get("name") for p in ps}
    assert {"gz::sim::systems::JointStatePublisher", "gz::sim::systems::OdometryPublisher"} <= names


def test_lasers_are_the_25_deg_cone_of_7_by_7_rays_to_1_2_m():
    lid = [s for g in GZ.findall("gazebo") for s in g.findall("sensor") if s.get("type") == "gpu_lidar"]
    assert sorted(s.get("name") for s in lid) == ["laser_front", "laser_front_left", "laser_front_right"]
    for s in lid:
        for ax in ("horizontal", "vertical"):
            a = s.find(f"lidar/scan/{ax}")
            assert a.findtext("samples") == "7"
            assert abs(float(a.findtext("max_angle")) - float(a.findtext("min_angle")) - 0.436332) < 1e-5
        assert float(s.findtext("lidar/range/max")) == 1.2


def test_the_node_uses_the_firmware_maths_and_the_robot_bridge_topic_names():
    node = (PKG / "src" / "e6_sim_node.cpp").read_text(encoding="utf-8")
    assert '#include "rover2.h"' in node and "r2::kinematics" in node and "r2::measured_twist" in node
    assert "SteerTracker" in node
    for topic in ('"odom"', '"imu/data"', '"range/" + kLaser[k]', '"cmd_vel"', '"knees"'):
        assert topic in node
    bridge = (ROOT / "ros2" / "salbotics_robot_bridge" / "salbotics_robot_bridge" / "bridge_node.py").read_text(
        encoding="utf-8")
    for topic in ('"odom"', '"imu/data"', 'f"range/{name}"', '"cmd_vel"'):
        assert topic in bridge
    cmake = (PKG / "CMakeLists.txt").read_text(encoding="utf-8")
    assert "firmware/lib/rover_core/src" in cmake


def test_bridge_config_covers_every_gazebo_topic_the_node_uses():
    cfg = (PKG / "config" / "bridge.yaml").read_text(encoding="utf-8")
    gz_topics = set(re.findall(r'gz_topic_name: "([^"]+)"', cfg))
    urdf = (ROOT / "sim" / "explorer6" / "explorer6_gz.urdf").read_text(encoding="utf-8")
    for t in re.findall(r"<topic>(e6/[^<]+)</topic>", urdf):
        assert t in gz_topics, t
    assert "clock" in gz_topics


def test_launch_sets_the_wsl_fixes():
    launch = (PKG / "launch" / "sim.launch.py").read_text(encoding="utf-8")
    assert '"FASTDDS_BUILTIN_TRANSPORTS", "SHM"' in launch and '"GALLIUM_DRIVER", "d3d12"' in launch
    assert "GZ_SIM_SYSTEM_PLUGIN_PATH" in launch
    world = (PKG / "worlds" / "flat.sdf").read_text(encoding="utf-8")
    assert "<engine>" not in world                            # DART (Bullet Featherstone could not steer)


def test_the_last_drive_check_passed():
    r = json.loads((ROOT / "sim" / "out" / "e6_gazebo_check.json").read_text(encoding="utf-8"))
    assert r["pass"]
    assert r["forward_1m"]["odom_error_m"] <= 0.03
    assert abs(r["forward_1m"]["laser_front_m"] - r["forward_1m"]["laser_expected_m"]) <= 0.03
    assert abs(r["spin"]["true_rad_s"] - 0.5) <= 0.05 and abs(r["arc"]["true_rad_s"] - 0.5) <= 0.05
    assert r["knees_up"]["up_in_s"] <= 7.25 and r["differential_bar"]["worst_rocker_sum_deg"] <= 0.5
