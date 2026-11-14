"""Salbotics robot <-> ROS 2: the plain-Python part of the bridge (no ROS imports, so it is tested without ROS).

The robot's phone dashboard WebSocket (ws://192.168.4.1/ws) is the link (owner's choice, CP-P9):
- robot -> laptop: one JSON telemetry line, 10 times a second (firmware rover_web.h telemetry_json)
- laptop -> robot: console lines. The bridge sends `take` once, then `vel <m/s> <rad/s>` 20 times a second while
  /cmd_vel is fresh. The robot stops by itself if `vel` lines stop for 300 ms (lost link), so a crashed bridge or a
  dropped Wi-Fi link stops the robot.
Numbers copied from the firmware (rover_config.h) are checked against it by base_station/tests/test_ros2_bridge.py.
"""
import json
import math
from dataclasses import dataclass, field

# --- from firmware/lib/rover_core/src/rover_config.h ---
TRACK_M = 0.200                 # kTrackM
SKID_TRACK_FACTOR = 1.5         # kSkidTrackFactor (Assumption until CP-9)
WHEEL_DIAMETER_M = 0.065        # kWheelDiameterM
MAX_WHEEL_RPM = 170.0 / 6.0 * 7.2 * 0.85    # kRpmPerVolt * kMotorMaxVolts * kFloorSpeedFactor
TOF_FAR_MM = 1200               # kTofFarMm
REMOTE_HOLD_S = 0.300           # kRemoteHoldMs
# --- from the console parser (rover_console.h `vel`) ---
VEL_LIMIT_V = 1.0
VEL_LIMIT_W = 6.0

MAX_V = MAX_WHEEL_RPM / 60.0 * math.pi * WHEEL_DIAMETER_M            # about 0.59 m/s
MAX_W = 2.0 * MAX_V / (TRACK_M * SKID_TRACK_FACTOR)                   # about 3.9 rad/s, spinning on the spot
SEND_HZ = 20.0                  # vel lines per second while /cmd_vel is fresh (3 per 300 ms hold)

# Laser sensors (VL53L0X): name, position on the robot (m, base_link at the body centre on the ground), heading (deg)
# From cad/rover/out/laser_checks.json (CP-P5); sensor order as in the telemetry "tof" list.
LASERS = [("front_left", (0.10055, 0.02655, 0.070), 45.0),
          ("front_right", (0.10055, -0.02655, 0.070), -45.0),
          ("front", (0.1116, 0.0, 0.070), 0.0)]
LASER_FOV_RAD = math.radians(25.0)   # Supplier-published VL53L0X field of view
LASER_MIN_M, LASER_MAX_M = 0.03, TOF_FAR_MM / 1000.0
IMU_XYZ = (0.0076, 0.020, 0.025)     # GY-521 on the bottom plate (rover.json imu_mount, CP-P5), m
BATT_EMPTY_V, BATT_FULL_V = 6.4, 8.4  # 2S cut-off and full (rover_config.h)


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def vel_line(v: float, w: float) -> str:
    """ROS cmd_vel (linear.x m/s, angular.z rad/s, + = left) -> the robot's console line."""
    v = clamp(v, -min(MAX_V, VEL_LIMIT_V), min(MAX_V, VEL_LIMIT_V))
    w = clamp(w, -min(MAX_W, VEL_LIMIT_W), min(MAX_W, VEL_LIMIT_W))
    if abs(v) < 1e-4 and abs(w) < 1e-4:
        return "vel 0 0"
    return f"vel {v:.3f} {w:.3f}"


class CmdHold:
    """Keeps sending the last /cmd_vel for `timeout` s (teleop tools publish only when a key moves), then one stop.

    PLC view: a retentive on-delay. Each new /cmd_vel re-triggers it; when it runs out, one stop and silence."""

    def __init__(self, timeout: float = 0.5):
        self.timeout = timeout
        self._v = self._w = 0.0
        self._t = None
        self._stopped = True

    def set(self, v: float, w: float, now: float):
        self._v, self._w, self._t = v, w, now
        self._stopped = False

    def due(self, now: float):
        """The line to send now, or None."""
        if self._t is None or self._stopped:
            return None
        if now - self._t > self.timeout:
            self._stopped = True
            return "vel 0 0"
        return vel_line(self._v, self._w)


@dataclass
class Telemetry:
    t_ms: int
    volts: float
    batt: str
    mode: str
    rpm: list
    x: float
    y: float
    yaw: float            # rad
    vx: float
    wz: float
    imu: bool
    tof_mm: list = None   # front-left, front-right, front, or None without lasers
    line_mm: float = None
    you_drive: bool = False
    taken: bool = False
    note_id: int = 0
    note: str = ""
    amps: float = None           # motor pack current, A (D-025; None without the INA219)
    control_volts: float = None  # control pack volts (D-025)
    # Forklift pack (CP-F3; firmware "lift" and "bog" keys, CP-F1). None when that part is not fitted.
    lift_state: str = None       # absent, locked, not homed, homing down, homing up, idle, moving, backing off, fault
    lift_homed: bool = False
    fork_mm: float = None        # mm above home; None until the lift is homed
    lift_loop_closed: bool = None
    load: bool = None            # a box on the forks; None without the lasers
    bogie_deg: float = None      # steered bogie angle, + = left
    op_mode: str = None          # CP-F6: start-up, manual, auto job, taken over, service (who is in charge)
    chassis: str = None          # CP-O3: std or offroad
    tilt_deg: float = None       # CP-O3: tilt from level (IMU); None without it
    slip: int = 0                # CP-O3: bit per wheel (fl, rl, fr, rr), bit 4 = the turn does not match the gyro
    extra: dict = field(default_factory=dict)


def parse_telemetry(text: str) -> Telemetry:
    d = json.loads(text)
    lift = d.get("lift") or {}
    fork = lift.get("h")
    load = lift.get("load")
    bog = d.get("bog")
    return Telemetry(t_ms=int(d["t"]), volts=float(d["v"]), batt=str(d["batt"]), mode=str(d["mode"]),
                     rpm=[float(r) for r in d["rpm"]], x=float(d["x"]), y=float(d["y"]),
                     yaw=math.radians(float(d["th"])), vx=float(d.get("vx", 0.0)), wz=float(d.get("wz", 0.0)),
                     imu=bool(d["imu"]), tof_mm=d["tof"], line_mm=d["line"], you_drive=bool(d["you"]),
                     taken=bool(d["taken"]), note_id=int(d["nid"]), note=str(d["note"]),
                     amps=d.get("ma"), control_volts=d.get("cv"),
                     lift_state=lift.get("st"), lift_homed=bool(lift.get("homed", 0)),
                     fork_mm=None if fork is None else float(fork),
                     lift_loop_closed=None if not lift else bool(lift.get("loop")),
                     load=None if load is None else bool(load), bogie_deg=None if bog is None else float(bog),
                     op_mode=d.get("opm"), chassis=d.get("chas"),
                     tilt_deg=None if d.get("tilt") is None else float(d.get("tilt")), slip=int(d.get("slip", 0)))


def yaw_quaternion(yaw: float):
    """(x, y, z, w) for a rotation about z."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def range_m(mm) -> float:
    """REP 117: nothing within reach = +inf."""
    if mm is None or mm <= 0 or mm >= TOF_FAR_MM:
        return math.inf
    return mm / 1000.0


def battery_fraction(volts: float) -> float:
    """Rough charge from the 2S pack voltage, 0..1 (Assumption: linear; real Li-ion curves are flat in the middle)."""
    return clamp((volts - BATT_EMPTY_V) / (BATT_FULL_V - BATT_EMPTY_V), 0.0, 1.0)


# Odometry covariance (Assumption until CP-9 measures it): x, y, yaw variances
POSE_VAR = (0.0025, 0.0025, 0.01)        # 5 cm, 5 cm, 0.1 rad standard deviation
TWIST_VAR = (0.0004, 0.0025)             # 2 cm/s, 0.05 rad/s
