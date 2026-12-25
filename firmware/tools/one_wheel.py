"""Laptop side of the one-wheel bench test (product/rover/BENCH_ONE_WHEEL.md): type commands, save every run.

    python firmware/tools/one_wheel.py [--port COM5] [--out FOLDER]
Any key stops a run. Every run becomes one CSV file, and one line in runs.csv with the meter readings you type in.
The motor also stops if this program closes, if the USB cable comes out, and when the run's time is up.
"""
from __future__ import annotations

import argparse
import csv
import re
import sys
import time
from datetime import datetime
from pathlib import Path

COLUMNS = ["t_ms", "target_rpm", "rpm", "count", "supply_v", "volts", "current_a"]
ARM_CM = 20.0                    # Design: the torque arm presses the scale 200 mm from the shaft
PICO_VID = 0x2E8A                # Raspberry Pi's USB vendor number
READINGS = [("clamp_a", "Clamp meter on the motor wire, A"), ("scale_kg", "Scale, kg"), ("motor_c", "Motor, C"),
            ("driver_c", "Driver chip, C")]
RUN_FIELDS = ["time", "command", "ended", "file", "seconds", "mean_rpm", "rise_s", "overshoot_pct", "max_current_est_a",
              *(k for k, _ in READINGS), "torque_kgcm", "note"]


def parse_row(line: str):
    parts = line.strip().split(",")
    if len(parts) != len(COLUMNS):
        return None
    try:
        return [float(p) for p in parts]
    except ValueError:
        return None


def summary(rows) -> dict:
    """What a run shows: mean speed after 0.5 s, time to 90 % of the target, overshoot, highest estimated current."""
    on = [r for r in rows if r[1] != 0.0]
    if not on:
        return {}
    target, sign = abs(on[0][1]), 1.0 if on[0][1] > 0 else -1.0
    speed = [(r[0] / 1000.0, r[2] * sign) for r in on]
    late = [v for t, v in speed if t >= 0.5]
    rise = next((t for t, v in speed if v >= 0.9 * target), None)
    out = {"seconds": round(on[-1][0] / 1000.0, 2), "max_current_est_a": round(max(abs(r[6]) for r in on), 2)}
    if late:
        out["mean_rpm"] = round(sign * sum(late) / len(late), 1)
    if rise is not None:
        out["rise_s"] = round(rise, 2)
        out["overshoot_pct"] = round(max(0.0, 100.0 * (max(v for _, v in speed) / target - 1.0)), 1)
    return out


def number(text: str):
    try:
        return float(text.strip().replace(",", "."))
    except ValueError:
        return None


def file_name(command: str, when: datetime) -> str:
    return f"{when:%Y-%m-%d_%H%M%S}_{re.sub(r'[^A-Za-z0-9.-]+', '_', command).strip('_')}.csv"


def save_run(folder: Path, command: str, ended: str, rows, extra: dict, when: datetime) -> Path:
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / file_name(command, when)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        w.writerows(rows)
    log = folder / "runs.csv"
    new = not log.exists()
    with log.open("a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, RUN_FIELDS)
        if new:
            w.writeheader()
        w.writerow({"time": f"{when:%Y-%m-%d %H:%M:%S}", "command": command, "ended": ended, "file": path.name,
                    **summary(rows), **extra})
    return path


def key_pressed() -> bool:
    if sys.platform == "win32":
        import msvcrt
        hit = False
        while msvcrt.kbhit():
            msvcrt.getwch()
            hit = True
        return hit
    import select
    if select.select([sys.stdin], [], [], 0)[0]:
        sys.stdin.readline()
        return True
    return False


def ask_readings(ask) -> dict:
    print("Meter readings (Enter to skip):")
    out = {}
    for key, text in READINGS:
        v = number(ask(f"  {text}: "))
        if v is not None:
            out[key] = v
    if "scale_kg" in out:
        out["torque_kgcm"] = round(out["scale_kg"] * ARM_CM, 2)
        print(f"  torque {out['torque_kgcm']} kg.cm")
    out["note"] = ask("  Note: ").strip()
    return out


def command(ser, text: str, stop=key_pressed, clock=time.monotonic, show=print):
    """Send one line. Returns (rows, ended) for a run, or None for a command that only answers.

    ended says why; it is "USB lost" if the port goes away and "no answer" if the Pico falls silent."""
    ser.reset_input_buffer()
    ser.write((text + "\n").encode("ascii", "replace"))
    rows, running, last, shown = [], False, clock(), clock()
    while True:
        try:
            line = ser.readline().decode("ascii", "replace").strip()
            if running and stop():
                ser.write(b" ")
        except OSError:                    # pyserial's SerialException is one
            show("The USB connection was lost. The motor has stopped if the 10k pull-downs are fitted.")
            return rows, "USB lost"
        now = clock()
        if not line:
            if now - last > (1.5 if running else 0.5):
                return (rows, "no answer") if running else None
            continue
        last = now
        if line.startswith("# end"):
            return rows, line[5:].strip()
        if line.startswith("# start"):
            running = True
            show(line[2:] + "   (any key stops it)")
        elif line.startswith("#"):
            show(line[2:])
        elif running and (row := parse_row(line)):
            rows.append(row)
            if now - shown >= 0.5:
                shown = now
                show(f"  {row[0] / 1000:6.1f} s  {row[2]:7.1f} rpm  about {row[6]:5.2f} A  supply {row[4]:.1f} V")


def find_port():
    from serial.tools import list_ports
    found = [p.device for p in list_ports.comports() if p.vid == PICO_VID]
    return found[0] if len(found) == 1 else None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port")
    ap.add_argument("--out", type=Path, default=Path.home() / "Documents" / "Explorer 6 one wheel")
    a = ap.parse_args()
    import serial
    port = a.port or find_port()
    if not port:
        print("No single Pico found on USB. Plug it in, or name its port: --port COM5")
        return 1
    with serial.Serial(port, 115200, timeout=0.05, write_timeout=1) as ser:
        print(f"Connected to {port}. Runs are saved in {a.out}\nType help for the commands, quit to leave.")
        time.sleep(0.2)
        last_stall = ""                    # a stall run is started by "yes": save it under its own name
        while True:
            try:
                text = input("> ").strip()
            except (EOFError, KeyboardInterrupt):
                break
            if text in ("quit", "exit"):
                break
            if not text:
                continue
            when = datetime.now()
            run = command(ser, text)
            if run is None:
                last_stall = text if text.startswith("stall") else ""
                continue
            rows, ended = run
            print(f"Ended: {ended}")
            for k, v in summary(rows).items():
                print(f"  {k.replace('_', ' ')}: {v}")
            name = (last_stall if text == "yes" and last_stall else text)
            path = save_run(a.out, name, ended, rows, ask_readings(input), when)
            print(f"Saved {path.name}")
            if ended == "USB lost":
                return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
