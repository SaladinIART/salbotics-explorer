"""Explorer 6 map pack (D-049, CP-L6): the lidar module's electronics on paper, and their rating checks. Writes `e6_map_module.json`.

An option of the kit: nothing here is on the base robot's lists. The robot gives the module power and nothing else.

    motor pack + -- main switch (20 A DC) --+-- K1 contact 30-87 -- drive board        (as before)
                                            +-- F2 1 A -- e-stop circuit               (as before)
                                            +-- FM 1 A -- plug -- D1 -- regulator 5 V --+-- lidar (5 V, GND)
                                                                                        +-- D2 -- Wi-Fi board (5V pin)
    GND: K1 terminal 85 (the coils' return) -- plug -- regulator -- lidar and Wi-Fi board
    lidar Tx -- Wi-Fi board D7 (RX)          lidar PWM -- GND (it then turns by itself, 10 turns a second)

The tap is the main switch's output tab, before K1: the module stays on when the e-stop is pressed (owner, 2026-12-28), like the
brain, so the map goes on while the robot coasts. The main switch turns it off. It does not go round the e-stop: K1 still
opens the only way from the pack to the motors, and no wire of the module touches the coil circuit's nodes A and B.
PLC view: an instrument on the supply side of the drives' contactor, with its own fuse and no output to the machine.
"""
import json
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / "e6_map_module.json"
SHEET = "Supplier-published (LDROBOT STL-19P datasheet V1.0, read 2026-12-28)"
WAVE = "Supplier-published (Waveshare wiki, D500 LiDAR Kit, read 2026-12-28)"
SEEED = "Supplier-published (Seeed wiki, XIAO ESP32-S3, read 2026-12-28)"
POLOLU = "Supplier-published (Pololu 2831, read 2026-12-28)"

LIDAR = {"part": "LDROBOT D500 kit (STL-19P)",
         "supply_v": ((4.5, 5.0, 5.5), SHEET), "run_a": (0.290, SHEET),
         "start_a": (0.6, "Assumption: twice the running current; the maker's sheet says TBD. Measure it"),
         "serial": ("230400 baud, 8N1, one way, 3.3 V typical", SHEET),
         "pwm": ("must be grounded: it then controls its own speed, 10 turns a second", SHEET + ". The seller's wiki says it may stay open: the maker's sheet counts"),
         "temp_c": ((-10, 45), SHEET), "laser": ("IEC 60825 Class 1", SHEET)}
BOARD = {"part": "Seeed XIAO ESP32-S3 (plain), with its plug-in antenna", "pio_board": "seeed_xiao_esp32s3",
         "size_mm": ((21.0, 17.8), SEEED), "wifi_a": (0.100, SEEED + ", typical with Wi-Fi"),
         "peak_a": (0.35, "Assumption: short peaks while sending; the maker gives no peak"),
         "rx_pin": ("D7", SEEED), "diode": ("feeding the 5V pin needs a diode, or a USB cable and the regulator push against each other", SEEED)}
REG = {"part": "Pololu D24V10F5, 5 V 1 A step-down", "in_v": ((5.8, 36.0), POLOLU + "; 5.8 V is the least at 1 A"), "out_v": (5.0, POLOLU),
       "out_a": (1.0, POLOLU + ", typical maximum"), "efficiency": (0.80, POLOLU + ": 80 to 93 %; the low end is used"),
       "protection": ("over-current and heat: yes; reversed supply: no", POLOLU)}
D1 = {"part": "1N5819 in the + lead: the regulator does not survive a reversed supply", "a": (1.0, "Assumption: typical 1 A Schottky"),
      "drop_v": (0.45, "Assumption: typical at 0.5 A")}
D2 = {"part": "1N5819 before the Wi-Fi board's 5V pin", "a": D1["a"], "drop_v": D1["drop_v"]}
CAP = ("47 uF 50 V beside the regulator's input", "Design: Pololu asks for 33 uF or more, 50 V or more, with long leads")
FM_A = (1.0, "Design: inline blade fuse, the same as F2, so one spare fits both; within 50 mm of the switch")
PACK_V = (9.0, 12.6, "Design (drive_board.json)")
PACK_NOMINAL_V = (11.1, "Design (3 cells)")
FUSE_MARGIN = (1.25, "Design: a blade fuse carries at most 80 % of its rating for long")
TAP_FEED = ("main switch output tab, before K1", "Owner, 2026-12-28: the module stays on at an e-stop")
WIFI = {"network": ("the robot's own hotspot: the module and the laptop are two of its guests", "Design"),
        "bytes_per_reading": (3, "Assumption: 2 for the distance, 1 for the strength; the angle from the first and last"),
        "readings_per_s": (5000, WAVE), "turns_per_s": (10, WAVE), "bytes_per_packet": (1400, "Design: under one Wi-Fi packet")}


def sums():
    run_5v = LIDAR["run_a"][0] + BOARD["wifi_a"][0]
    worst_5v = LIDAR["start_a"][0] + BOARD["peak_a"][0]
    eff = REG["efficiency"][0]
    avg_w = run_5v * REG["out_v"][0] / eff * PACK_NOMINAL_V[0] / (PACK_NOMINAL_V[0] - D1["drop_v"][0])
    low_v = PACK_V[0] - D1["drop_v"][0]
    limit_a = REG["out_a"][0] * REG["out_v"][0] / eff / low_v     # the regulator at its limit, the pack empty
    robot = json.loads((ROOT / "sim" / "out" / "rover2_check.json").read_text(encoding="utf-8"))
    bat = next(v for v in walk(robot) if isinstance(v, dict) and "avg_motor_pack_w" in v)
    wh, p = bat["pack_wh_usable"], bat["avg_motor_pack_w"]
    net = WIFI["readings_per_s"][0] * WIFI["bytes_per_reading"][0]
    return {"run_5v_a": round(run_5v, 3), "worst_5v_a": round(worst_5v, 3), "avg_pack_w": round(avg_w, 2),
            "avg_pack_a": round(avg_w / PACK_NOMINAL_V[0], 2), "worst_pack_a": round(limit_a, 2), "regulator_in_low_v": round(low_v, 2),
            "board_5v_pin_v": round(REG["out_v"][0] - D2["drop_v"][0], 2), "regulator_heat_w": round(run_5v * REG["out_v"][0] * (1 / eff - 1), 2),
            "robot_avg_w": p, "pack_wh": wh, "run_h_without": round(wh / p, 1), "run_h_with": round(wh / (p + avg_w), 1),
            "module_alone_h": round(wh / avg_w, 0), "wifi_bytes_per_s": net,
            "wifi_packets_per_s": WIFI["turns_per_s"][0] * -(-net // WIFI["turns_per_s"][0] // WIFI["bytes_per_packet"][0])}


def walk(v):
    yield v
    for w in (v.values() if isinstance(v, dict) else v if isinstance(v, list) else ()):
        yield from walk(w)


def checks():
    s = sums()
    limits = {k: float(v) for k, v in re.findall(r'"(\d\d)": ([\d.]+)', re.search(r'"wire_limit_a": \(\{(.*?)\}', (HERE / "e6_harness.py").read_text(
        encoding="utf-8")).group(1))}
    rows = [("Regulator output against the worst moment", REG["out_a"][0], ">=", s["worst_5v_a"], "A"),
            ("Regulator input with an empty pack", s["regulator_in_low_v"], ">=", REG["in_v"][0][0], "V"),
            ("Regulator input against a full pack", REG["in_v"][0][1], ">=", PACK_V[1], "V"),
            ("Fuse FM against the most the module can take", FM_A[0], ">=", round(s["worst_pack_a"] * FUSE_MARGIN[0], 2), "A"),
            ("24 AWG wire against fuse FM", limits["24"], ">=", FM_A[0], "A"),
            ("Diode D1 against the most the module can take", D1["a"][0], ">=", s["worst_pack_a"], "A"),
            ("Main switch and pack fuse limit against motors, coils and module", 20.0, ">=", round(18.0 + 0.18 + s["worst_pack_a"], 2), "A")]
    out = [{"check": n, "have": h, "need": q, "unit": u, "ok": h >= q} for n, h, _, q, u in rows]
    return {"rows": out, "all_ok": all(r["ok"] for r in out)}


def build():
    return json.loads(json.dumps({
        "_comment": "Generated by product/rover/e6_map_module.py (CP-L6, D-049); do not edit by hand.", "lidar": LIDAR, "board": BOARD,
        "regulator": REG, "d1": D1, "d2": D2, "capacitor": CAP, "fm_a": FM_A, "tap": TAP_FEED, "pack_v": PACK_V, "wifi": WIFI,
        "sums": {"label": "Calculated", **sums()}, "checks": checks()}))


if __name__ == "__main__":
    b = build()
    OUT.write_text(json.dumps(b, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(b["sums"], indent=1))
    for r in b["checks"]["rows"]:
        print("ok  " if r["ok"] else "FAIL", r["check"], r["have"], ">=", r["need"], r["unit"])
