"""CP-P9 (D-023): the ROS 2 bridge's plain-Python core must agree with the firmware and the CAD."""
import importlib.util
import json
import math
import py_compile
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
PKG = ROOT / "ros2" / "salbotics_robot_bridge"
SRC = ROOT / "firmware" / "lib" / "rover_core" / "src"
CONFIG = (SRC / "rover_config.h").read_text(encoding="utf-8")
CONSOLE = (SRC / "rover_console.h").read_text(encoding="utf-8")
WEBH = (SRC / "rover_web.h").read_text(encoding="utf-8")
spec = importlib.util.spec_from_file_location("protocol", PKG / "salbotics_robot_bridge" / "protocol.py")
P = importlib.util.module_from_spec(spec)
spec.loader.exec_module(P)


def const(name):
    return float(re.search(rf"\b{name}\s*=\s*([\d.]+)f?;", CONFIG).group(1))


def test_constants_match_the_firmware():
    assert P.TRACK_M == const("kTrackM")
    assert P.SKID_TRACK_FACTOR == const("kSkidTrackFactor")
    assert P.WHEEL_DIAMETER_M == const("kWheelDiameterM")
    assert P.TOF_FAR_MM == const("kTofFarMm")
    assert P.REMOTE_HOLD_S == const("kRemoteHoldMs") / 1000
    rpm = const("kMotorRpmAt6V") / 6.0 * const("kMotorMaxVolts") * const("kFloorSpeedFactor")
    assert P.MAX_WHEEL_RPM == pytest.approx(rpm)
    assert P.MAX_V == pytest.approx(0.589, abs=0.005)
    m = re.search(r'!strcmp\(w, "vel"\).*?fabsf\(c\.a\) > ([\d.]+)f.*?fabsf\(c\.b\) > ([\d.]+)f', CONSOLE, re.S)
    assert (P.VEL_LIMIT_V, P.VEL_LIMIT_W) == (float(m.group(1)), float(m.group(2)))


def test_vel_lines_are_what_the_robot_accepts():
    assert P.vel_line(0.2, 0.5) == "vel 0.200 0.500"
    assert P.vel_line(0, 0) == "vel 0 0"
    v, w = map(float, P.vel_line(5.0, -20.0).split()[1:])
    assert v == pytest.approx(P.MAX_V, abs=1e-3) and w == pytest.approx(-P.MAX_W, abs=1e-3)
    assert abs(v) <= P.VEL_LIMIT_V and abs(w) <= P.VEL_LIMIT_W
    assert P.SEND_HZ * P.REMOTE_HOLD_S >= 3            # 3 lines per 300 ms hold: one lost frame never stops it


def test_cmd_vel_is_held_then_stopped_once():
    h = P.CmdHold(timeout=0.5)
    assert h.due(0.0) is None                          # nothing until the first /cmd_vel
    h.set(0.3, 0.0, 10.0)
    assert h.due(10.1) == "vel 0.300 0.000"
    assert h.due(10.49) == "vel 0.300 0.000"           # teleop sent one message: keep it alive
    assert h.due(10.6) == "vel 0 0"                    # then one stop
    assert h.due(10.7) is None                         # and silence (the robot stays stopped)
    h.set(0.0, 1.0, 11.0)
    assert h.due(11.05) == "vel 0.000 1.000"


def test_telemetry_parses_and_uses_only_keys_the_firmware_sends():
    sample = ('{"t":1200,"v":7.84,"rpm":[101,99,100,98],"x":0.512,"y":-0.020,"th":90.0,"vx":0.250,"wz":0.100,'
              '"line":null,"tof":[900,1200,240],"imu":1,"obst":1,"spid":[0.020,0.200],"lpid":[1.60,0.00,0.10],'
              '"you":1,"taken":1,"nid":4,"batt":"ok","mode":"move","note":"Done"}')
    t = P.parse_telemetry(sample)
    assert t.yaw == pytest.approx(math.pi / 2) and t.vx == 0.25 and t.wz == 0.1 and t.tof_mm == [900, 1200, 240]
    assert t.you_drive and t.imu and t.line_mm is None
    sent = set(re.findall(r'\\"(\w+)\\":', WEBH))
    proto = (PKG / "salbotics_robot_bridge" / "protocol.py").read_text(encoding="utf-8")
    used = {k for pair in re.findall(r'd\["(\w+)"\]|d\.get\("(\w+)"', proto) for k in pair if k}
    assert {"t", "v", "th", "vx", "wz", "tof", "lift", "bog"} <= used
    assert used <= sent, used - sent
    assert set(json.loads(sample)) <= sent
    assert t.lift_state is None and t.fork_mm is None and t.load is None and t.bogie_deg is None   # no forklift
    assert t.op_mode is None                                   # an older robot without "opm"
    lift_keys = set(re.findall(r'lift\.get\("(\w+)"', proto))
    assert lift_keys == {"h", "st", "homed", "loop", "load"} and lift_keys <= sent


def test_forklift_telemetry():
    """CP-F3: the "lift" and "bog" keys of CP-F1 (rover_web.h), as the robot writes them."""
    base = ('{"t":1,"v":7.9,"rpm":[0,0,0,0],"x":0,"y":0,"th":0,"vx":0,"wz":0,"line":null,"tof":[900,900,60],'
            '"imu":1,"obst":1,"spid":[0.02,0.2],"lpid":[1.6,0,0.1],"you":0,"taken":0,"nid":1,"batt":"ok",'
            '"ma":0.41,"cv":8.05,"cbatt":"ok","mode":"idle","note":""')
    t = P.parse_telemetry(base + ',"lift":{"h":null,"homed":0,"loop":1,"load":null,"st":"not homed"},"bog":null}')
    assert t.lift_state == "not homed" and not t.lift_homed and t.fork_mm is None and t.lift_loop_closed
    assert t.load is None and t.bogie_deg is None
    t = P.parse_telemetry(base + ',"lift":{"h":42.0,"homed":1,"loop":1,"load":1,"st":"moving"},"bog":-90.0}')
    assert t.lift_homed and t.fork_mm == 42.0 and t.load is True and t.lift_state == "moving"
    assert t.bogie_deg == -90.0
    t = P.parse_telemetry(base + ',"lift":null,"bog":12.5,"opm":"service"}')   # steering without the lift
    assert t.op_mode == "service"                                                # CP-F6
    t3 = P.parse_telemetry(base + ',"lift":null,"bog":null,"tilt":21.5,"slip":17,"chas":"offroad","tst":"warning"}')
    assert t3.tilt_deg == 21.5 and t3.slip == 17 and t3.chassis == "offroad"      # CP-O3
    assert t.lift_state is None and t.lift_loop_closed is None and t.bogie_deg == 12.5


def test_units_for_ros():
    for yaw in (0.0, 1.0, -2.5, 3.1):
        q = P.yaw_quaternion(yaw)
        assert math.hypot(*q) == pytest.approx(1.0)
        assert 2 * math.atan2(q[2], q[3]) == pytest.approx(yaw)
    assert P.range_m(240) == 0.24
    assert P.range_m(1200) == math.inf and P.range_m(None) == math.inf and P.range_m(0) == math.inf
    assert P.battery_fraction(8.4) == 1.0 and P.battery_fraction(6.0) == 0.0
    assert P.battery_fraction(7.4) == pytest.approx(0.5)


def test_laser_frames_match_the_cad():
    beams = json.loads((ROOT / "cad" / "rover" / "out" / "laser_checks.json").read_text(encoding="utf-8"))["beams"]
    names = {"front_left": "front-left", "front_right": "front-right", "front": "front"}
    for name, (x, y, z), yaw in P.LASERS:
        b = beams[names[name]]
        assert (x, y, z) == pytest.approx(tuple(v / 1000 for v in b["origin"]), abs=1e-4)
        assert yaw == pytest.approx(b["dir_deg"])
    # telemetry order: front-left, front-right, front (rover_tof.h)
    assert [n for n, _, _ in P.LASERS] == ["front_left", "front_right", "front"]


def test_node_and_package_are_complete():
    node = PKG / "salbotics_robot_bridge" / "bridge_node.py"
    py_compile.compile(str(node), doraise=True)
    text = node.read_text(encoding="utf-8")
    for topic in ('"cmd_vel"', '"odom"', '"imu/data"', 'f"range/{name}"', '"battery_state"', '"robot/note"'):
        assert topic in text, topic
    assert "bridge = {PKG}.bridge_node:main" in (PKG / "setup.py").read_text(encoding="utf-8")   # PKG = the package
    assert "<exec_depend>python3-websocket</exec_depend>" in (PKG / "package.xml").read_text(encoding="utf-8")
    docker = (ROOT / "ros2" / "Dockerfile").read_text(encoding="utf-8")
    assert "FROM ros:jazzy" in docker and "colcon build" in docker
    wf = (ROOT / ".github" / "workflows" / "firmware.yml").read_text(encoding="utf-8")
    assert "ros:jazzy-ros-base" in wf and "colcon build" in wf
