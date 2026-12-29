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
  no motor pack = held (lead screw). Pack: 3S at 11.1 V steady (Assumption: no sag), INA219 current = the wheels' (and `servo_a`, if set).
  MPU-6050 and the three VL53L0X from MuJoCo's sensors, no noise. Optional: the v1.1 VL53L5CX grid sensors (CP-N2).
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
import e6_grid as E  # noqa: E402
import e6_lidar as LD  # noqa: E402

GRID_LATE_MS = 66              # Simulated (firmware/test/test_rover_grid, CP-N7): the oldest a picture gets on the real bus, 8 ms scan
COUNTS_PER_REV = 4480          # Calculated (drive_link.h Config): 64 CPR x 70:1
PACK_V = 11.1                  # Design (D-027): 3S nominal
SERVO_US_PER_DEG = 1000.0 / 90.0   # drive_core.h kServoUsPerDeg (built-in scale)
KNEE_RANGE = C.LINKS["links"]["front_L"]["joint"]["range_deg"]
KNEE_RAD_S = math.radians(KNEE_RANGE[1] - KNEE_RANGE[0]) / 6.25
# CP-V11b sensor noise (owner grill 2026-12-06), a fixed seed so every run repeats:
IMU_ACC_SD = 400e-6 * 9.80665 * math.sqrt(260.0)   # Supplier-published: MPU-6050 400 ug/sqrt(Hz), DLPF off (260 Hz)
IMU_GYRO_SD = math.radians(0.005 * math.sqrt(256.0))   # Supplier-published: 0.005 deg/s/sqrt(Hz), 256 Hz
PACK_A_NOISE = 0.05            # Assumption: INA219 pack current +/-50 mA (uniform)
# CP-V11b laser model: the VL53L0X sees a cone, not a ray (CP-V2b's floor distances come from its lower edge)
TOF_FOV_DEG = 25.0             # Supplier-published: VL53L0X field of view
TOF_RANGE_M = 1.2              # Supplier-published: default mode range (the model's cutoff)
TOF_EVERY_MS = 33              # Design (V11a): a new reading every 33 ms
TOF_RAYS = 7                   # Assumption: 7 x 7 rays across the cone; the nearest return is the reading
_copies = itertools.count()
_TMP = Path(tempfile.mkdtemp(prefix="e6_sil_"))


def _load():
    """A fresh copy of the DLL for each robot: its globals (the brain's state, NVS) start clean."""
    src = B.build()
    p = _TMP / f"e6_sil_{os.getpid()}_{next(_copies)}{B.N.SUFFIX}"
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
    L.sil_sensor_fault.argtypes = [ctypes.POINTER(ctypes.c_int), ctypes.c_int]
    L.sil_grid_there.argtypes = [ctypes.c_int, ctypes.c_int]
    L.sil_set_grid.argtypes = [ctypes.c_int, u16, u8, ctypes.c_int]
    L.sil_board_step.argtypes = [i32, u16, ctypes.c_float, ctypes.c_float, u16, f, u16, i8, u8]
    L.sil_board_cfg.argtypes = [u16, u16, u16, u16, u16, u8]
    i16 = ctypes.POINTER(ctypes.c_int16)
    L.sil_board_status.argtypes = [i16, i16]
    return L


class SilRobot:
    def __init__(self, geoms=(), gravity_deg=0.0, mu=None, settle_s=1.0, noise=True, seed=1, stand_m=None,
                 imu_tilt_deg=0.0, tyre=False, grids=None, grid_missing=(), start_z=0.0, start_x=0.0, crooked=(0.0, 0.0),
                 lidar=False):
        """noise: CP-V11b sensor noise (fixed seed). stand_m: the body held this far up (wheels off the ground, the
        bench stand). imu_tilt_deg: the IMU reads as if pitched this much more (a fault-injection tilt). tyre: CP-V10's
        tyre spring in place of MuJoCo's default contact. grids: "dark" (a room) or "sun" (5 klux of daylight) adds the
        v1.1 grid sensors (CP-N2, sim/e6_grid.py), read by the firmware as if `grid on` was saved (CP-N4); the last frames are
        in self.grid. grid_missing: names that do not answer at start-up. grid_fault: see _send_grids.
        crooked: (sideways, down) deg the brackets are off, which the firmware does not know.
        start_z, start_x: where it starts (m). lidar: carries the optional map pack's lidar (D-049, sim/e6_lidar.py); its finished
        turns are in self.lidar.take(). The firmware does not know it."""
        self.L = _load()
        self.rng = np.random.default_rng(seed) if noise else None
        self.imu_tilt_deg = imu_tilt_deg
        self._hold = None
        self.m = C.build(list(geoms), 0.001, mu or C.A["mu"][0], gravity_deg, tyre=tyre)
        self.knee_override = None                                 # rad/s for both knee joints (a test hand), or None
        self.r = C.Robot(self.m, z0=start_z, x0=start_x)                                  # the CP-V10 plant: drag, rotor inertia, ids
        self.d = self.r.d
        self.r.mode = "sil"
        m = self.m
        sid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, n)
        self.s_acc, self.s_gyro = m.sensor_adr[sid("imu_acc")], m.sensor_adr[sid("imu_gyro")]
        self.s_tof = [m.sensor_adr[sid(n)] for n in ("tof_FL", "tof_FR", "tof_F")]   # the firmware's sensor order
        self.tof_site = [m.sensor_objid[sid(n)] for n in ("tof_FL", "tof_FR", "tof_F")]
        self.tof_mm = [8190, 8190, 8190]
        self.tof_cone = True                                      # False: MuJoCo's single ray (V11a)
        h = math.radians(TOF_FOV_DEG / 2)
        a = np.linspace(-h, h, TOF_RAYS)
        self._cone = [(x, y) for x in a for y in a if x * x + y * y <= h * h + 1e-9]
        self._ray_geom = np.zeros(1, dtype=np.int32)
        jq = lambda n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]
        self.grids, self.grid, self._grid_next, self._grid_due = {}, {}, {}, []
        if grids:
            g_rng = [np.random.default_rng([seed, 48, k]) if noise else None for k in range(4)]   # own noise: old runs repeat
            pairs = [E.mount(m, {**p, "yaw_out": p["yaw_out"] + crooked[0], "pitch": p["pitch"] + crooked[1]}, s, 2, light=grids) for p, s in ((E.FRONT, 1), (E.REAR, -1))]
            for k, (name, g) in enumerate(zip(("front_L", "front_R", "rear_1", "rear_2"), pairs[0] + pairs[1])):
                self.grids[name] = g.with_noise(g_rng[k])
            self.grid_light, self.grid_fault = grids, {}
            for k, name in enumerate(self.grids):
                self.L.sil_grid_there(k, int(name not in grid_missing))
            self.L.sil_nvs_uchar(b"grid", 1)
            self.grid_every_ms = int(round(1000 * E.A["frame_s"][0][E.FRONT["n"]]))
        self.lidar = LD.Lidar(m, rng=np.random.default_rng([seed, 49]) if noise else None) if lidar else None   # own noise: old runs repeat
        self.q_angles = [jq("rocker_L"), jq("bogie_L"), jq("bogie_R")]
        self.q_knee = [jq("front_L"), jq("front_R")]
        self.q_wheel = [jq(w) for w in C.WHEELS]
        self.servo_order = [C.CORNERS.index(c) for c in ("corner_FL", "corner_FR", "corner_RL", "corner_RR")]
        self.pack_v = PACK_V
        self.dead_motors = set()                                  # wheels (link order) whose motor wire is broken
        self.motor_r, self.motor_ke = np.ones(6), np.ones(6)      # each motor's resistance and back-EMF against the model
        self.servo_a, self._servo_walk = 0.0, 0.0                 # A: the servos' average draw from the same pack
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
        if stand_m is not None:
            self._hold = self.d.qpos[:7].copy()
            self._hold[2] += stand_m
            self.d.qpos[:7] = self._hold
            mujoco.mj_forward(self.m, self.d)
        self.run(settle_s)

    # ------------------------------------------------------------ hardware layer
    def _sensors(self):
        d = self.d
        a = np.array(d.sensordata[self.s_acc:self.s_acc + 3], dtype=float)
        g = np.array(d.sensordata[self.s_gyro:self.s_gyro + 3], dtype=float)
        if self._hold is not None:              # held on the stand: still, so the IMU reads gravity, not free fall
            a = d.xmat[self.r.body].reshape(3, 3).T @ (-self.m.opt.gravity)
            g = np.zeros(3)
        if self.imu_tilt_deg:                                       # a pitch about the robot's y axis
            t = math.radians(self.imu_tilt_deg)
            a = np.array([a[0] * math.cos(t) - a[2] * math.sin(t), a[1], a[0] * math.sin(t) + a[2] * math.cos(t)])
        if self.rng is not None:
            a = a + self.rng.normal(0.0, IMU_ACC_SD, 3)
            g = g + self.rng.normal(0.0, IMU_GYRO_SD, 3)
        acc = (ctypes.c_float * 3)(*a)
        gyro = (ctypes.c_float * 3)(*g)
        self.L.sil_set_imu(acc, gyro)
        if self.t_ms % TOF_EVERY_MS == 0 or self.t_ms == 0:
            if self.tof_cone:
                self.tof_mm = [self._cone_mm(k) for k in range(3)]
            else:
                self.tof_mm = [int(round(d.sensordata[a] * 1000)) if d.sensordata[a] >= 0 else 8190
                               for a in self.s_tof]
        self.L.sil_set_tof((ctypes.c_int * 3)(*self.tof_mm))
        if self.grids and self.t_ms % self.grid_every_ms == 0:       # a frame is read out while the next is taken
            self._grid_due.append((self.t_ms + GRID_LATE_MS, self._grid_next))
            self._grid_next = {n: g.frame(d) for n, g in self.grids.items()}
        while self._grid_due and self.t_ms >= self._grid_due[0][0]:  # and then it has to come over the bus
            self.grid = self._grid_due.pop(0)[1]
            self._send_grids()

    def _send_grids(self):
        """grid_fault[name]: "silent", "frozen" (the same frame again and again), "covered" (a hand), "dark" (nothing answers)."""
        for k, (name, (mm, ok)) in enumerate(self.grid.items()):
            f = self.grid_fault.get(name)
            if f == "silent":
                continue
            if f == "frozen":
                mm, ok = self.__dict__.setdefault("_stuck", {}).setdefault(name, (mm, ok))
            elif f == "covered":
                mm, ok = 25 + np.arange(64) % 5 + self.t_ms % 3, np.ones(64, bool)
            elif f == "dark":
                mm, ok = np.zeros(64), np.zeros(64, bool)
            a, b = np.ascontiguousarray(mm, np.uint16), np.ascontiguousarray(ok, np.uint8)
            self.L.sil_set_grid(k, a.ctypes.data_as(ctypes.POINTER(ctypes.c_uint16)), b.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)),
                                int(self.grid_light == "sun"))

    def _cone_mm(self, k):
        """The nearest return across the laser's cone (its own body excluded), or 8190 past its range."""
        d, s = self.d, self.tof_site[k]
        R = d.site_xmat[s].reshape(3, 3)
        body = self.m.site_bodyid[s]
        best = TOF_RANGE_M + 1.0
        for ax, ay in self._cone:                                  # small angles about the site's x and y axes
            v = R @ np.array([math.tan(ay), math.tan(ax), 1.0])
            v /= np.linalg.norm(v)
            r = mujoco.mj_ray(self.m, d, d.site_xpos[s], v, None, 1, body, self._ray_geom)
            if 0 <= r < best:
                best = r
        return int(round(best * 1000)) if best <= TOF_RANGE_M else 8190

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
        pack_a = float(np.sum(self.duty * self.amps)) + self.other_amps()   # signed: a motor driven by the slope gives current back
        if self.rng is not None:
            pack_a += float(self.rng.uniform(-PACK_A_NOISE, PACK_A_NOISE))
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
            if self.knee_override is not None:
                d.ctrl[a] = self.knee_override

    def other_amps(self):
        """The servos' share of the pack current: restless (a slow random walk), like four working MG996R. 0 unless set."""
        if not self.servo_a or self.rng is None:
            return 0.0
        self._servo_walk += -0.1 * self._servo_walk + float(self.rng.normal(0.0, 0.45 * self.servo_a))
        return max(0.0, self.servo_a + self._servo_walk)

    def _motors(self):
        w = self.r.omega()
        if self.pack_v <= 1.0:
            self.amps = np.zeros(6)                                  # no supply: open circuit, the wheels coast
        else:
            v = self.duty * self.pack_v
            self.amps = (v - self.motor_ke * C.KE * w) / (self.motor_r * C.R_OHM)   # duty 0: shorted through the low-side switches
            for i in self.dead_motors:                               # a broken wire: dragged along, its encoder still turns
                self.amps[i] = 0.0
        for a, i, k in zip(self.r.wact, self.amps, self.motor_ke):
            self.d.ctrl[a] = C.A["kt_nm_a"][0] * k * i

    # ------------------------------------------------------------ running
    def step_ms(self, brain=True):
        """brain=False: the brain is busy with something else for this ms; the drive board and the physics go on."""
        self.t_ms += 1
        self.L.sil_set_ms(self.t_ms)
        self._sensors()
        if brain:
            self.L.sil_update()
        if self.t_ms % 10 == 0:
            self._board()
        self._motors()
        if self.lidar:
            self.lidar.step(self.d, self.t_ms)
        if self._hold is not None:                                   # on the stand: the body does not move
            self.d.qpos[:7], self.d.qvel[:6] = self._hold, 0.0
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

    def tilt_world(self, deg):
        """Tilt gravity about y by deg after start-up (+ = driving +x is downhill): the robot is now on a slope, and
        its start-up level was learnt on the flat (as if `level` had been saved there)."""
        t = math.radians(deg)
        self.m.opt.gravity[:] = [C.G * math.sin(t), 0.0, -C.G * math.cos(t)]
        self.r.up = -np.array(self.m.opt.gravity) / np.linalg.norm(self.m.opt.gravity)

    def sensor_fault(self, tof=(0, 0, 0), imu=0):
        """tof: front-left, front-right, front: 1 = silent, 2 = every read fails. imu: 1 = no answer, 2 = all zeros."""
        self.L.sil_sensor_fault((ctypes.c_int * 3)(*tof), imu)

    def link(self, drop_to_board=False, drop_from_board=False):
        self.L.sil_link(int(drop_to_board), int(drop_from_board))

    def status(self):
        """The board's last Status: measured wheel rpm and model currents (A), link order rl ml fl rr mr fr."""
        r, c = (ctypes.c_int16 * 6)(), (ctypes.c_int16 * 6)()
        self.L.sil_board_status(r, c)
        return np.array(r) / 10.0, np.array(c) / 1000.0

    def pos(self):
        return self.r.pos()

    def speed(self):
        return self.r.speed()

    def vx(self):
        return float(self.d.qvel[0])

    def wheel_rpm(self):
        return self.r.omega() * 60.0 / (2 * math.pi)
