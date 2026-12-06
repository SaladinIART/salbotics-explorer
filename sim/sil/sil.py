"""Explorer 6 software-in-the-loop (CP-V11a, D-040): the real firmware drives the MuJoCo robot.

    from sil import SilRobot
    r = SilRobot()                       # builds the DLL if a source changed, starts the brain, settles the robot
    print(r.console("reset", 0.5))       # type a console line, run 0.5 s, get what the brain printed
    r.run(2.0); print(r.speed())

Loop (owner grill 2026-12-06): physics 1 ms; the brain's robot.update() every 1 ms (it runs its own 20 ms scan);
the drive board's scan (the real drive::Board) every 10 ms. Between them the plant model of sim/e6_checks.py
(CP-V10: Pololu 37D 70:1 DC motor, gearbox drag, rotor inertia) and this hardware layer, in place of
drive_board/main.cpp and the brain's sensors:
  MDD3A: volts = duty x pack volts; duty 0 with the pack on = both inputs low = brake (motor shorted); pack off
         (e-stop) = no supply = coast.
  Encoders: 4480 counts a wheel turn, whole counts, forward positive. AS5600: 12-bit raw from the differential bar
  and bogie angles. Knee pots: 12-bit raw, the configured ends at the knee's travel ends (up = high).
  Servos: pulse -> angle by the board's scale; no pulse or no motor pack = limp. Knees: L16 at its 6.25 s stroke;
  no motor pack = held (lead screw). Pack: 3S at 11.1 V steady (Assumption: no sag), INA219 current = the wheels'.
  MPU-6050 and the three VL53L0X from MuJoCo's sensors, no noise.
PLC view: the real PLC program on a simulated machine: same scan, same I/O, only the field devices are models.
"""
from __future__ import annotations

import ctypes
import itertools
import math
import os
import shutil
import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import build as B  # noqa: E402
import e6_checks as C  # noqa: E402

COUNTS_PER_REV = 4480          # Calculated (drive_link.h Config): 64 CPR x 70:1
PACK_V = 11.1                  # Design (D-027): 3S nominal
SERVO_US_PER_DEG = 1000.0 / 90.0   # drive_core.h kServoUsPerDeg (built-in scale)
KNEE_RANGE = C.LINKS["links"]["front_L"]["joint"]["range_deg"]
KNEE_RAD_S = math.radians(KNEE_RANGE[1] - KNEE_RANGE[0]) / 6.25
_copies = itertools.count()
_TMP = Path(tempfile.mkdtemp(prefix="e6_sil_"))


def _load():
    """A fresh copy of the DLL for each robot: its globals (the brain's state, NVS) start clean."""
    src = B.build()
    p = _TMP / f"e6_sil_{os.getpid()}_{next(_copies)}.dll"
    shutil.copy(src, p)
    L = ctypes.CDLL(str(p))
    f, u16, i32, i8, u8 = (ctypes.POINTER(t) for t in (ctypes.c_float, ctypes.c_uint16, ctypes.c_int32, ctypes.c_int8,
                                                        ctypes.c_uint8))
    L.sil_set_ms.argtypes = [ctypes.c_uint32]
    L.sil_ms.restype = ctypes.c_uint32
    L.sil_nvs_uchar.argtypes = [ctypes.c_char_p, ctypes.c_uint8]
    L.sil_console.argtypes = [ctypes.c_char_p]
    L.sil_output.argtypes = [ctypes.c_char_p, ctypes.c_int]
    L.sil_set_imu.argtypes = [f, f]
    L.sil_set_tof.argtypes = [ctypes.POINTER(ctypes.c_int)]
    L.sil_link.argtypes = [ctypes.c_int, ctypes.c_int]
    L.sil_board_step.argtypes = [i32, u16, ctypes.c_float, ctypes.c_float, u16, f, u16, i8, u8]
    L.sil_board_cfg.argtypes = [u16, u16, u16, u16, u16, u8]
    return L


class SilRobot:
    def __init__(self, geoms=(), gravity_deg=0.0, mu=None, settle_s=1.0):
        self.L = _load()
        self.m = C.build(list(geoms), 0.001, mu or C.A["mu"][0], gravity_deg)
        self.r = C.Robot(self.m)                                  # the CP-V10 plant: drag, rotor inertia, ids
        self.d = self.r.d
        self.r.mode = "sil"
        m = self.m
        sid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, n)
        self.s_acc, self.s_gyro = m.sensor_adr[sid("imu_acc")], m.sensor_adr[sid("imu_gyro")]
        self.s_tof = [m.sensor_adr[sid(n)] for n in ("tof_FL", "tof_FR", "tof_F")]   # the firmware's sensor order
        jq = lambda n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]
        self.q_angles = [jq("rocker_L"), jq("bogie_L"), jq("bogie_R")]
        self.q_knee = [jq("front_L"), jq("front_R")]
        self.q_wheel = [jq(w) for w in C.WHEELS]
        self.servo_order = [C.CORNERS.index(c) for c in ("corner_FL", "corner_FR", "corner_RL", "corner_RR")]
        self.pack_v = PACK_V
        self.duty = np.zeros(6)
        self.servo_us = np.zeros(4, dtype=np.uint16)
        self.knee_dir = np.zeros(2, dtype=np.int8)
        self.faults = 0
        self.amps = np.zeros(6)
        self.t_ms = 0
        self.log = ""
        self._buf = ctypes.create_string_buffer(65536)
        self._knee_ctrl = np.zeros(2)
        self.L.sil_nvs_uchar(b"chassis", 3)                       # `chassis sixwheel` was typed once (CP-R9)
        self._sensors()
        self.L.sil_begin()
        self.t_ms = int(self.L.sil_ms())
        self.read()
        self.run(settle_s)

    # ------------------------------------------------------------ hardware layer
    def _sensors(self):
        d = self.d
        acc = (ctypes.c_float * 3)(*d.sensordata[self.s_acc:self.s_acc + 3])
        gyro = (ctypes.c_float * 3)(*d.sensordata[self.s_gyro:self.s_gyro + 3])
        self.L.sil_set_imu(acc, gyro)
        mm = [int(round(d.sensordata[a] * 1000)) if d.sensordata[a] >= 0 else 8190 for a in self.s_tof]
        self.L.sil_set_tof((ctypes.c_int * 3)(*mm))

    def _cfg(self):
        z, c, s, lo, hi = ((ctypes.c_uint16 * n)() for n in (3, 4, 4, 2, 2))
        rev = ctypes.c_uint8()
        self.L.sil_board_cfg(z, c, s, lo, hi, ctypes.byref(rev))
        return list(z), list(c), list(s), list(lo), list(hi), rev.value

    def _board(self):
        d = self.d
        z, centre, scale, lo, hi, rev = self._cfg()
        counts = (ctypes.c_int32 * 6)(*[int(round(d.qpos[q] * COUNTS_PER_REV / (2 * math.pi))) for q in self.q_wheel])
        ang = []
        for a, q in enumerate(self.q_angles):
            deg = math.degrees(d.qpos[q]) * (-1 if rev >> a & 1 else 1)
            ang.append(int(round(z[a] + deg * 4096 / 360.0)) % 4096)
        pots = []
        for k, q in enumerate(self.q_knee):                         # up (body high, q at its low end) = pot high
            up = (KNEE_RANGE[1] - math.degrees(d.qpos[q])) / (KNEE_RANGE[1] - KNEE_RANGE[0])
            pots.append(int(round(lo[k] + min(1.0, max(0.0, up)) * (hi[k] - lo[k]))))
        duty, us, kd, f = (ctypes.c_float * 6)(), (ctypes.c_uint16 * 4)(), (ctypes.c_int8 * 2)(), ctypes.c_uint8()
        pack_a = float(np.sum(np.abs(self.duty * self.amps)))
        self.L.sil_board_step(counts, (ctypes.c_uint16 * 3)(*ang), self.pack_v, pack_a, (ctypes.c_uint16 * 2)(*pots),
                              duty, us, kd, ctypes.byref(f))
        self.duty, self.servo_us, self.knee_dir, self.faults = np.array(duty), np.array(us), np.array(kd), f.value
        powered = self.pack_v > 1.0
        for i, k in enumerate(self.servo_order):                    # servo i (FL FR RL RR) drives corner k
            a = self.r.cact[k]
            if not powered or self.servo_us[i] == 0:                 # limp
                self.m.actuator_gainprm[a, 0] = 0.0
                self.m.actuator_biasprm[a, 1:3] = 0.0
                self.m.dof_frictionloss[self.r.cdof[k]] = C.A["servo_limp_nm"][0]
            else:
                self.m.actuator_gainprm[a, 0] = 20.0
                self.m.actuator_biasprm[a, 1:3] = (-20.0, -0.5)
                self.m.dof_frictionloss[self.r.cdof[k]] = 0.0
                sc = scale[i] / 100.0 if scale[i] else SERVO_US_PER_DEG
                d.ctrl[a] = math.radians((int(self.servo_us[i]) - centre[i]) / sc)
        for k, a in enumerate(self.r.kact):                          # extend (+1) = body up = joint toward its low end
            d.ctrl[a] = -float(self.knee_dir[k]) * KNEE_RAD_S if powered else 0.0

    def _motors(self):
        w = self.r.omega()
        if self.pack_v <= 1.0:
            self.amps = np.zeros(6)                                  # no supply: open circuit, the wheels coast
        else:
            v = self.duty * self.pack_v
            self.amps = (v - C.KE * w) / C.R_OHM                     # duty 0: shorted through the low-side switches
        for a, i in zip(self.r.wact, self.amps):
            self.d.ctrl[a] = C.A["kt_nm_a"][0] * i

    # ------------------------------------------------------------ running
    def step_ms(self):
        self.t_ms += 1
        self.L.sil_set_ms(self.t_ms)
        self._sensors()
        self.L.sil_update()
        if self.t_ms % 10 == 0:
            self._board()
        self._motors()
        mujoco.mj_step(self.m, self.d)

    def run(self, seconds, every=None, each=None):
        """Run; each(robot) is called every `every` seconds (a refresh, a log)."""
        n = int(round(seconds * 1000))
        k = int(round(every * 1000)) if every else 0
        for i in range(n):
            if k and i % k == 0 and each:
                each(self)
            self.step_ms()
        return self.read()

    def read(self):
        out = ""
        while True:
            n = self.L.sil_output(self._buf, len(self._buf))
            if n == 0:
                break
            out += self._buf.raw[:n].decode(errors="replace")
        self.log += out
        return out

    def console(self, line, seconds=0.2):
        self.L.sil_console(line.encode())
        return self.run(seconds)

    # ------------------------------------------------------------ the world
    def estop(self, pressed=True):
        """The mushroom: K1 cuts the motor pack (D-042). Released, the pack is back (RESET pressed on the robot)."""
        self.pack_v = 0.0 if pressed else PACK_V

    def link(self, drop_to_board=False, drop_from_board=False):
        self.L.sil_link(int(drop_to_board), int(drop_from_board))

    def pos(self):
        return self.r.pos()

    def speed(self):
        return self.r.speed()

    def vx(self):
        return float(self.d.qvel[0])

    def wheel_rpm(self):
        return self.r.omega() * 60.0 / (2 * math.pi)
