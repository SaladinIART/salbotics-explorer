"""The one-wheel bench test: the laptop program, and the wiring page against the Pico program and bench stage 2."""
import csv
import importlib.util
import re
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("one_wheel", ROOT / "firmware" / "tools" / "one_wheel.py")
ow = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ow)

PAGE = (ROOT / "product" / "rover" / "BENCH_ONE_WHEEL.md").read_text(encoding="utf-8")
MAIN = (ROOT / "firmware" / "one_wheel" / "main.cpp").read_text(encoding="utf-8")
CORE = (ROOT / "firmware" / "lib" / "rover_core" / "src" / "one_wheel.h").read_text(encoding="utf-8")
STAGES = (ROOT / "product" / "rover" / "BENCH_2A_STAGES.md").read_text(encoding="utf-8")
PICO_PIN = {2: 4, 3: 5, 14: 19, 15: 20, 26: 31}      # GPIO to Pico header pin (Raspberry Pi's pinout)


def num(name, text=CORE):
    return float(re.search(rf"\b{name}\s*=\s*([\d.]+)f?", text).group(1))


class FakePort:
    """Answers with the given lines, then silence; keeps what was written."""

    def __init__(self, lines, lost_after=None):
        self.lines, self.sent, self.reads, self.lost_after = list(lines), b"", 0, lost_after

    def reset_input_buffer(self):
        pass

    def write(self, b):
        self.sent += b

    def readline(self):
        self.reads += 1
        if self.lost_after is not None and self.reads > self.lost_after:
            raise OSError("gone")
        return (self.lines.pop(0) + "\r\n").encode() if self.lines else b""


def clock():
    clock.t += 0.05
    return clock.t


clock.t = 0.0


def run(port, text="speed 60 3", stop=lambda: False):
    return ow.command(port, text, stop=stop, clock=clock, show=lambda s: None)


ROWS = [f"{t},60.0,{min(61.0, t / 2)},{t * 4},12.0,6.0,0.3" for t in range(0, 3000, 10)]


def test_a_run_is_read_to_its_end():
    p = FakePort(["# start speed 60.0 rpm 3.0 s", ",".join(ow.COLUMNS), *ROWS, "3000,0.0,60.0,1,12.0,0.0,0.0", "# end time limit"])
    rows, ended = run(p)
    assert ended == "time limit" and len(rows) == len(ROWS) + 1 and p.sent == b"speed 60 3\n"
    s = ow.summary(rows)
    assert s["mean_rpm"] == 61.0 and s["rise_s"] == 0.11 and s["overshoot_pct"] == 1.7 and s["max_current_est_a"] == 0.3


def test_a_key_sends_a_stop_and_a_lost_port_keeps_the_rows():
    p = FakePort(["# start speed 60.0 rpm 3.0 s", *ROWS[:5], "# end stopped by a key"])
    assert run(p, stop=lambda: True)[1] == "stopped by a key"
    assert b" " in p.sent[len(b"speed 60 3\n"):]
    rows, ended = run(FakePort(["# start speed 60.0 rpm 3.0 s", *ROWS], lost_after=11))
    assert ended == "USB lost" and len(rows) == 10


def test_a_plain_answer_is_not_a_run_and_silence_ends_one():
    assert run(FakePort(["# refused: supply reads 24.0 V, set it to 12 V (11 to 13)"]), "speed 20") is None
    assert run(FakePort(["# start speed 60.0 rpm 3.0 s", *ROWS[:3]]))[1] == "no answer"


def test_backward_runs_give_the_same_figures():
    rows = [[t, -60.0, -min(61.0, t / 2), -t, 12.0, -6.0, -0.3] for t in range(0, 3000, 10)]
    s = ow.summary(rows)
    assert s["mean_rpm"] == -61.0 and s["rise_s"] == 0.11 and s["max_current_est_a"] == 0.3


def test_runs_and_readings_are_saved(tmp_path):
    answers = iter(["2.9", "0,72", "", "x", "arm slipped a little"])
    extra = ow.ask_readings(lambda q: next(answers))
    assert extra == {"clamp_a": 2.9, "scale_kg": 0.72, "torque_kgcm": 14.4, "note": "arm slipped a little"}
    rows = [ow.parse_row(r) for r in ROWS]
    for minute in (1, 2):
        path = ow.save_run(tmp_path, "stall -1", "time limit", rows, extra, datetime(2026, 12, 25, 10, minute))
    assert path.name == "2026-12-25_100200_stall_-1.csv"
    assert len(list(csv.reader(path.open(encoding="utf-8")))) == len(ROWS) + 1
    log = list(csv.DictReader((tmp_path / "runs.csv").open(encoding="utf-8")))
    assert len(log) == 2 and log[1]["torque_kgcm"] == "14.4" and log[1]["ended"] == "time limit"


def test_the_wiring_table_matches_the_program():
    pins = {int(num("kEncA", MAIN)), int(num("kEncA", MAIN)) + 1, int(num("kPwmA", MAIN)), int(num("kPwmA", MAIN)) + 1,
            int(num("kSupplyAdc", MAIN))}
    table = {int(g): int(p) for g, p in re.findall(r"GPIO (\d+) \(pin (\d+)\)", PAGE)}
    assert table == {g: PICO_PIN[g] for g in pins}
    assert "(47.0f + 10.0f) / 10.0f" in MAIN and "47k in series, then 10k" in PAGE
    assert 16.0 * 10 / 57 < 3.3                       # the driver's highest supply still reads inside the ADC's range


def test_the_page_states_the_program_limits():
    assert f"{num('kMaxRpm'):.0f} rpm and {num('kRunMaxS'):.0f} seconds" in PAGE
    assert f"for {num('kRunDefaultS'):.0f} seconds; `speed -20`" in PAGE
    assert f"held shaft for {num('kStallS'):.0f} seconds" in PAGE and f"run for {num('kStallRestS'):.0f} seconds" in PAGE
    assert f"more than {num('kStallMoveDeg'):.0f} degrees" in PAGE
    assert f"leaves {num('kSupplyRunLo'):.0f} to {num('kSupplyRunHi'):.0f} V" in PAGE
    assert f"outside {num('kSupplyStartLo'):.0f} to {num('kSupplyStartHi'):.0f} V" in PAGE


def test_the_steps_follow_bench_stage_2():
    rows = re.findall(r"^\| (S2\.\d) \|", STAGES, re.M)
    steps = PAGE[PAGE.index("## Steps"):]
    assert rows and all(r in steps for r in rows)
    for figure in ("4480", "2.75 A", "0.72 kg", "14.3 kg.cm", "0.87 kg", "1.31 A", "2.4 to 3.5 A", "under 0.4 A"):
        assert figure in steps and figure in STAGES, figure
