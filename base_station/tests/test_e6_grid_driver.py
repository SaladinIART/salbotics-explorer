"""CP-N7: what the host test (firmware/test/test_rover_grid) cannot see: the order in the robot's start-up, ST's licence, the bench checks."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "firmware" / "lib" / "SalboticsRobot" / "src"


def read(*p):
    return ROOT.joinpath(*p).read_text(encoding="utf-8")


def test_the_hub_is_closed_before_the_lasers_get_their_addresses():
    setup = (SRC / "SalboticsRobot.cpp").read_text(encoding="utf-8").split("void core_setup()")[1]
    order = [setup.index(s) for s in ("Wire.begin(", "gridhw::close_hub()", "tof_setup()", "grid_setup()")]
    assert order == sorted(order)


def test_st_licence_and_changes_are_told():
    assert "Redistributions" in (SRC / "st_vl53l5cx" / "LICENSE.md").read_text(encoding="utf-8")
    assert "st_vl53l5cx" in read("references", "THIRD_PARTY.md")
    api = (SRC / "st_vl53l5cx" / "vl53l5cx_api.cpp").read_text(encoding="utf-8")
    assert "STMicroelectronics" in api and api.count("SALBOTICS") == 2


def test_the_simulator_uses_a_delay_the_driver_test_measures():
    late = int(re.search(r"^GRID_LATE_MS = (\d+)", read("sim", "sil", "sil.py"), re.M).group(1))
    limit = float(re.search(r"s\.oldest_us <= (\d+)e3", read("firmware", "test", "test_rover_grid", "test_rover_grid.cpp")).group(1))
    assert late == limit


def test_every_open_question_has_a_bench_check():
    page = read("product", "rover", "BENCH_2A_STAGES.md")
    assert all(f"S5.{n}" in page for n in (10, 11, 12, 13))
