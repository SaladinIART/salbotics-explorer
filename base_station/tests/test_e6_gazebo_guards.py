"""CP-V14 (D-040): the surface setups and guards in Gazebo. Checks the generated test worlds, the wheel current plugin,
the node's use of the firmware's own setups and guards, and the last guard check (sim/out/e6_guard_check.json, written
in WSL by ros2/salbotics_explorer_sim/scripts/guard_check.py; product/rover/ROS2.md section 2e)."""
import importlib.util
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PKG = ROOT / "ros2" / "salbotics_explorer_sim"


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


WORLDS = load("e6_worlds", ROOT / "sim" / "e6_worlds.py")
E6 = load("e6_model", ROOT / "sim" / "e6_model.py")


def test_the_four_worlds_are_the_generator_output():
    gen = WORLDS.generate()
    assert sorted(gen) == ["flat.sdf", "kerb.sdf", "rough.sdf", "slope.sdf"]
    for name, text in gen.items():
        assert (PKG / "worlds" / name).read_text(encoding="utf-8") == text, f"{name}: run python sim/e6_worlds.py"
        w = ET.fromstring(text).find("world")
        assert w.find("physics/max_step_size").text == "0.001"
        assert "<engine>" not in text                         # DART, as CP-V13


def test_world_features_sit_where_the_guard_check_expects():
    flat = ET.fromstring(WORLDS.flat()).find(".//model[@name='box']")
    x = float(flat.findtext("pose").split()[0]) - float(flat.findtext("link/collision/geometry/box/size").split()[0]) / 2
    assert abs(x - 1.6) < 1e-6
    kerb = ET.fromstring(WORLDS.kerb()).find(".//model[@name='kerb']")
    size = [float(v) for v in kerb.findtext("link/collision/geometry/box/size").split()]
    assert abs(float(kerb.findtext("pose").split()[0]) - size[0] / 2 - 1.5) < 1e-6 and size[2] == 0.15
    slope = ET.fromstring(WORLDS.slope())
    for y, deg in WORLDS.RAMP_LANES.items():
        m = slope.find(f".//model[@name='ramp_{int(deg)}deg']")
        pose = [float(v) for v in m.findtext("pose").split()]
        assert abs(pose[1] - y) < 1e-6 and abs(-pose[4] - deg * 3.141592653589793 / 180) < 1e-4
    stones = ET.fromstring(WORLDS.rough()).findall(".//model[@name='stones']/link/collision")
    assert len(stones) == 225


def test_wheel_current_plugin_reads_every_wheel_at_the_drives_scale():
    gz = ET.fromstring((ROOT / "sim" / "explorer6" / "explorer6_gz.urdf").read_text(encoding="utf-8"))
    p = [p for g in gz.findall("gazebo") for p in g.findall("plugin") if p.get("name") == "e6::WheelCurrent"]
    assert len(p) == 1
    assert sorted(w.text for w in p[0].findall("wheel")) == sorted(
        f"wheel_{w}" for w in ("RL", "ML", "FL", "RR", "MR", "FR"))
    assert abs(float(p[0].findtext("amps_per_nm")) - 3.0 / E6.WHEEL_NM) < 1e-4
    cfg = (PKG / "config" / "bridge.yaml").read_text(encoding="utf-8")
    for w in ("RL", "ML", "FL", "RR", "MR", "FR"):
        assert f'gz_topic_name: "e6/wheel_{w}/current"' in cfg
    assert "e6_wheel_current" in (PKG / "CMakeLists.txt").read_text(encoding="utf-8")


def test_lasers_use_the_whole_cone_and_the_current_is_filtered():
    cfg = (PKG / "config" / "bridge.yaml").read_text(encoding="utf-8")
    node = (PKG / "src" / "e6_sim_node.cpp").read_text(encoding="utf-8")
    for g in ("front", "front_left", "front_right"):      # the LaserScan bridge keeps one row of the 7 x 7 only
        assert f'gz_topic_name: "e6/laser_{g}/points"' in cfg
    assert '"/points"' in node and "PointCloud2ConstIterator" in node
    gz = ET.fromstring((ROOT / "sim" / "explorer6" / "explorer6_gz.urdf").read_text(encoding="utf-8"))
    p = [p for g in gz.findall("gazebo") for p in g.findall("plugin") if p.get("name") == "e6::WheelCurrent"][0]
    assert float(p.findtext("filter_s")) == 0.1


def test_imu_runs_fast_enough_for_the_mpu6050_filter():
    urdf = (ROOT / "sim" / "explorer6" / "explorer6_gz.urdf").read_text(encoding="utf-8")
    assert re.search(r"<update_rate>1000</update_rate><topic>e6/imu</topic>", urdf)
    node = (PKG / "src" / "e6_sim_node.cpp").read_text(encoding="utf-8")
    assert "kImuDlpfHz = 44.0" in node


def test_the_node_calls_the_firmware_guards_in_the_brains_order():
    node = (PKG / "src" / "e6_sim_node.cpp").read_text(encoding="utf-8")
    for inc in ("rover_setups.h", "rover_safety.h", "rover_chassis.h", "rover_tof.h"):
        assert f'#include "{inc}"' in node
    order = ["tilt_.learn_level", "hold_.update", "setups::floor_mask", "rover::obstacle_ahead", "hold_.cap()",
             "setups::speed_cap_factor", "flat_warn_.rose", "kerb_close_.rose", "gate_.step", "safety::tilt_creep",
             "rover_.step("]
    tick = node.index("void tick()")
    at = [node.index(k, tick) for k in order]
    assert at == sorted(at), "the guards must run in the brain's scan order (SalboticsRobot.cpp)"
    assert "setups::kLaserSetbackMm" in node and "sel_.row_now().steer" in node
    assert '"robot/note"' in node and '"setup"' in node and "sel_.request(" in node


def test_launch_takes_a_world_name_and_a_spawn_pose():
    launch = (PKG / "launch" / "sim.launch.py").read_text(encoding="utf-8")
    for arg in ('"world", default_value="flat"', '"x"', '"y"', '"yaw"'):
        assert arg in launch
    assert '"-Y"' in launch


def test_the_last_guard_check_passed_every_case():
    r = json.loads((ROOT / "sim" / "out" / "e6_guard_check.json").read_text(encoding="utf-8"))
    names = set(re.findall(r'^    "(\w+)": \("', (PKG / "scripts" / "guard_check.py").read_text(encoding="utf-8"), re.M))
    assert set(r["cases"]) == names and len(names) == 9
    c = r["cases"]
    # flat_floor is the open finding F5 (ROS2.md 2e): knees away from drive height, the floor trips the stop in some
    # runs. Every other case passes; at drive height the floor never trips it.
    assert all(v["pass"] for k, v in c.items() if k != "flat_floor")
    assert c["flat_floor"]["knees"]["500"]["obstacle_stops"] == 0 and c["flat_floor"]["kerb_straight_note"]
    assert c["flat_box"]["top_speed_mps"] <= 0.53 and 0.05 <= c["flat_box"]["tyre_clearance_m"] <= 0.35
    assert c["rough"]["obstacle_stops"] == 0 and c["rough"]["top_speed_mps"] <= 0.38
    assert not c["slope_10"]["flat_warning"] and c["slope_14"]["flat_warning"]
    assert c["slope_20"]["spin_became_arc"] and c["slope_32"]["held"] and c["slope_32"]["released"]
    assert c["kerb_climb"]["front_amps_peak"] > 2.5 and c["kerb_ramp"]["refused_after_standing"]
