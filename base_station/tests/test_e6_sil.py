"""CP-V11a (D-040): the real brain firmware (SalboticsRobot.cpp) and drive board logic (drive::Board) drive the
MuJoCo robot through sim/sil (software-in-the-loop). Needs mujoco and ziglang (the native-test compiler)."""
import importlib.util
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
pytest.importorskip("mujoco")
if importlib.util.find_spec("ziglang") is None:
    pytest.skip("ziglang not installed (pip install ziglang)", allow_module_level=True)
sys.path.insert(0, str(ROOT / "sim" / "sil"))
import build as B  # noqa: E402
import sil as S  # noqa: E402

V = 0.30                                                     # m/s, a Flat speed well inside the 0.50 limit


def keep(r):
    r.L.sil_console(f"vel {V} 0".encode())                   # an operator (or ROS) refreshing the command


def moving(seconds=2.0):
    r = S.SilRobot()
    assert "Reset: motion allowed." in r.console("reset", 0.3)
    r.run(seconds, every=0.2, each=keep)
    return r


def until_rest(r, max_s=3.0, refresh=False):
    x0 = r.pos().copy()
    for i in range(int(max_s * 1000)):
        if refresh and i % 200 == 0:
            keep(r)
        r.step_ms()
        if r.speed() < 0.005:
            r.read()
            return i / 1000.0, float(math.hypot(*(r.pos() - x0)[:2]))
    r.read()
    return None, float(math.hypot(*(r.pos() - x0)[:2]))


def test_built_from_the_firmware_sources_unchanged():
    assert B.SOURCES[0] == ROOT / "firmware" / "lib" / "SalboticsRobot" / "src" / "SalboticsRobot.cpp"
    assert B.build().exists()


def test_start_up_finds_the_simulated_parts_and_nothing_moves_before_reset():
    r = S.SilRobot()
    assert "IMU found (MPU6050)" in r.log and "Laser sensors: 3 of 3 found" in r.log
    assert "Six-wheel: drive board answering." in r.log and "Start-up done: manual." in r.log
    assert "Refused: reset needed" in r.console(f"vel {V} 0", 1.0)
    assert r.speed() < 0.005 and abs(r.duty).max() == 0.0


def test_vel_drives_straight_at_the_commanded_speed():
    r = moving(2.0)
    x0 = r.pos().copy()
    speeds = []
    r.run(1.0, every=0.05, each=lambda s: (speeds.append(s.vx()), keep(s) if len(speeds) % 4 == 0 else None))
    assert sum(speeds) / len(speeds) == pytest.approx(V, rel=0.10)
    dx, dy = (r.pos() - x0)[:2]
    assert abs(dy) < 0.02 * abs(dx) + 0.005                  # straight: under 2 % sideways
    assert r.faults == 0


def test_stop_brakes_to_rest():
    r = moving()
    r.L.sil_console(b"stop")
    t, d = until_rest(r)
    assert "STOP: stop command" in r.log
    assert t is not None and t < 0.5 and d < 0.05


def test_estop_coasts_and_needs_reset_and_RESET():
    r = moving()
    v0 = r.speed()
    r.estop(True)
    t, d = until_rest(r, refresh=True)
    assert abs(r.amps).max() == 0.0                          # no supply: the motors carry no current, they coast
    # the coast as CP-V10's hand sum: drag force against the robot plus the rotors seen at the wheels
    C = S.C
    drag = 6 * C.Robot(C.build([], 0.002, 0.8)).drag / C.R_W
    m_eff = C.LINKS["totals"]["total_g"] / 1000.0 + 6 * C.A["rotor_kgm2"][0] * C.NO_LOAD_GEAR ** 2 / C.R_W ** 2
    assert d == pytest.approx(v0 ** 2 / (2 * drag / m_eff), rel=0.25)
    out = r.run(0.5)
    assert "motor power off (e-stop)" in r.log and "Motor pack: off" in r.log
    r.estop(False)                                           # RESET on the robot: the pack is back...
    r.run(0.5)
    assert "Refused: reset needed" in r.console(f"vel {V} 0", 1.0) and r.speed() < 0.005   # ...not yet moving
    assert "Reset: motion allowed." in r.console("reset", 0.3)
    r.run(2.0, every=0.2, each=keep)
    assert r.speed() == pytest.approx(V, rel=0.10)


def test_link_to_the_board_lost_the_board_brakes_on_its_watchdog():
    r = moving()
    r.link(drop_to_board=True)
    hit = None
    for i in range(300):
        if i % 200 == 0:
            keep(r)
        r.step_ms()
        if hit is None and abs(r.duty).max() == 0.0:
            hit = i
    assert hit is not None and hit <= 120                    # the 100 ms watchdog plus one 10 ms board scan
    t, _ = until_rest(r, refresh=True)
    assert t is not None and "the drive board lost our frames" in r.log


def test_link_from_the_board_lost_the_brain_stops_everything():
    r = moving()
    r.link(drop_from_board=True)
    t, _ = until_rest(r, max_s=1.5, refresh=True)
    assert t is not None and t < 1.0
    assert "STOP: drive board not answering" in r.log


def test_cp_v11c_after_a_link_loss_the_old_command_is_dropped_and_a_fresh_one_moves_it():
    r = moving()
    r.link(drop_to_board=True)
    r.run(0.5, every=0.2, each=keep)                         # the operator still refreshing during the loss
    r.link()
    r.run(1.0)                                               # frames back, nobody sends anything new
    assert r.speed() < 0.005
    assert "STOP: the drive board lost our frames" in r.log
    r.run(2.0, every=0.2, each=keep)                         # a fresh command
    assert r.speed() == pytest.approx(V, rel=0.10)


def test_cp_v11c_motion_is_refused_while_the_drive_board_is_silent():
    r = S.SilRobot()
    r.console("reset", 0.3)
    r.link(drop_from_board=True)
    r.run(0.5)
    assert "Refused: the drive board is not answering" in r.console(f"vel {V} 0", 0.3)
    assert abs(r.duty).max() == 0.0 and "STOP: drive board not answering" not in r.log.split("Refused")[-1]


def test_cp_v11d_start_up_says_the_boards_counts_and_no_false_link_alarm():
    r = S.SilRobot()
    assert "lost our frames" not in r.log
    assert "Six-wheel: 4480 counts per wheel turn on the drive board" in r.log and "3080 counts" not in r.log


def test_cp_v11d_bstep_rows_advance_by_10_ms():
    r = S.SilRobot(stand_m=0.08)
    r.console("reset", 0.3)
    r.console("service", 0.3)
    out = r.console("bstep ml 60 500", 1.0)
    t = [int(ln.split(",")[0]) for ln in out.splitlines() if ln.count(",") == 4 and ln.split(",")[0].isdigit()]
    assert len(t) > 30 and t[:4] == [0, 10, 20, 30] and len(set(t)) == len(t)


def test_the_brain_measures_its_own_scan_time():
    """Normal driving: a scan every 20 ms, none late, nothing said."""
    r = moving(3.0)
    assert "scan 20 ms, longest 20 ms (work 0 ms), late 0" in r.console("status", 0.1)   # the simulated clock stands still in a scan
    assert "The brain was busy" not in r.log


def test_a_late_brain_says_so_and_drives_on():
    r = moving()
    for _ in range(70):
        r.step_ms(brain=False)
    r.run(1.0, every=0.2, each=keep)
    assert r.log.count("The brain was busy for") == 1 and "braked the wheels" not in r.log
    assert r.speed() == pytest.approx(V, rel=0.10)
    assert ", late 1" in r.console("status", 0.1)


def test_a_brain_busy_past_the_watchdog_names_the_reason_for_the_brake():
    r = moving()
    braked = False
    for _ in range(150):
        r.step_ms(brain=False)
        braked = braked or abs(r.duty).max() == 0.0
    assert braked                                            # the drive board, by itself
    r.run(0.3)
    assert ": the drive board braked the wheels." in r.log
