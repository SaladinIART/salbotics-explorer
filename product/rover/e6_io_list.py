"""CP-V2 (D-040): Explorer 6's I/O list, like a PLC panel's: every motor, sensor, signal and control variable once.

    python product/rover/e6_io_list.py     # writes e6_io_list.json and E6_IO_LIST.md, prints the mismatches

Nothing here is typed from memory: the rows are read from
- the drive board pin map (`drive_board.json`) and its schematic (`pcb/drive.py`, servo and angle-sensor channels),
- the cable list (`e6_harness.json`), for which device sits on which connector,
- the CAD parts map (`cad/rover/out/rover2_parts_map.json`), for what is actually drawn on the robot,
- the firmware: the link frames and fault bits (`drive_link.h`), the drive board's servo channel map (`main.cpp`)
  and the brain's pins (`rover_config.h`, `SalboticsRobot.cpp`).
Items D-040 adds (the hardware e-stop, the surface setup) are marked Design. Concept: nobody has wired one yet.
"""
import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE / "pcb"))
import drive as D  # noqa: E402

OUT_JSON = HERE / "e6_io_list.json"
ESTOP = json.loads((HERE / "e6_estop.json").read_text(encoding="utf-8"))   # CP-V3 (D-042)
OUT_MD = HERE / "E6_IO_LIST.md"
FW = ROOT / "firmware"
LINK_H = FW / "lib" / "rover_core" / "src" / "drive_link.h"
CONFIG_H = FW / "lib" / "rover_core" / "src" / "rover_config.h"
BRAIN_CPP = FW / "lib" / "SalboticsRobot" / "src" / "SalboticsRobot.cpp"
DRIVE_MAIN = FW / "drive_board" / "main.cpp"
PARTS_MAP = ROOT / "cad" / "rover" / "out" / "rover2_parts_map.json"
HARNESS = HERE / "e6_harness.json"

WHEEL = ["RL", "ML", "FL", "RR", "MR", "FR"]          # link order (drive_link.h kWheels6)
WHEEL_NAME = dict(zip(WHEEL, D.WHEEL))
LINK_SERVO = ["FL", "FR", "RL", "RR"]                 # link order (drive_link.h kServos)
ANGLE = ["balance bar", "left bogie", "right bogie"]  # link order (drive_link.h kAngles)
SURFACES = ["Flat", "Rough", "Slope", "Kerb"]         # D-040


def read(p: Path) -> str:
    return p.read_text(encoding="utf-8")


def const(text: str, name: str):
    """A constexpr value or array from C++ source: int, or a list of ints."""
    m = re.search(rf"\b{name}\b(?:\[[^\]]*\])?\s*=\s*(\{{[^}}]*\}}|[^;,]+)", text)
    assert m, f"{name} not found"
    v = m.group(1).strip()
    nums = [int(x, 0) for x in re.findall(r"0x[0-9A-Fa-f]+|\d+", v)]
    return nums if v.startswith("{") else nums[0]


def structs(text: str) -> dict:
    """struct name -> [(field, c_type, count expr or '', default, comment)] for the link frames."""
    out = {}
    for name in ("Drive", "Config", "Status"):
        body = re.search(rf"struct {name} \{{(.*?)\n\}};", text, re.S).group(1)
        rows = []
        for line in body.splitlines():
            m = re.match(r"\s*(u?int\d+_t)\s+(.*?);\s*(?://\s*(.*))?$", line)
            if not m:
                continue
            for decl in re.split(r",\s*(?=\w+(?:\[\w+\])?\s*=)", m.group(2)):   # "a = 0, b = 0" -> two fields
                f = re.match(r"(\w+)(?:\[(\w+)\])?\s*=\s*(.*)", decl.strip())
                rows.append((f.group(1), m.group(1), f.group(2) or "", f.group(3).strip(), (m.group(3) or "").strip()))
        out[name] = rows
    return out


def faults(text: str) -> list:
    body = re.search(r"enum Fault : uint8_t \{(.*?)\};", text, re.S).group(1)
    return [{"bit": int(b), "name": n, "meaning": c.strip()}
            for n, b, c in re.findall(r"(k\w+)\s*=\s*1 << (\d+),\s*//\s*(.*)", body)]


def cad_counts(parts: dict) -> dict:
    keys = list(parts)
    has = lambda pat: [k for k in keys if re.fullmatch(pat, k)]   # noqa: E731
    return {
        "wheel_motors": has(r"motor_[RMF]_(L|Rt)"),
        "steering_servos": has(r"servo_[RF]_(L|Rt)"),
        "knee_actuators": has(r"actuator_(L|Rt)"),
        "knee_home_switches": has(r"knee_home_sw_\w+"),
        "angle_sensor_caps": has(r"sensor_cap_\w+"),
        "imu": has(r"imu"),                                      # CP-V2b: the GY-521 on the floor
        "laser_sensors": has(r"tof_(F|FL|FR)"),                   # CP-V2b: the 3 VL53L0X on the front-wall bracket
        "floor_sensors": has(r"grid_[FR][LR]"),                   # CP-N6: the 4 VL53L5CX outside the end walls
        "e_stop": [k for k in keys if re.search(r"e_?stop|estop", k, re.I)],
        "switches": has(r"switch_\w+"),
    }


def row(tag, device, kind, board, pin, rng, units, rate, evidence, note=""):
    return {"tag": tag, "device": device, "type": kind, "board": board, "pin": pin, "range": rng, "units": units,
            "rate": rate, "evidence": evidence, "note": note}


def build() -> dict:
    board = D.load_board()
    g = D.gpio_of(board)
    nets = D.nets()
    harness = json.loads(read(HARNESS))
    cables = {c["tag"]: c for c in harness["cables"]}
    parts = json.loads(read(PARTS_MAP))
    link_h, cfg_h, brain, main = read(LINK_H), read(CONFIG_H), read(BRAIN_CPP), read(DRIVE_MAIN)
    st = structs(link_h)
    cfg_default = {f: d for f, _, _, d, _ in st["Config"]}
    cpr = const(link_h, "counts_per_rev")
    servo_ch = const(main, "kServoChannel")
    pwm_hz = board["pwm_hz"]
    rate_hz = board["link"]["rate_hz"]

    def jack(net):                               # the J-connector pin on a schematic net
        return next(n for n in nets[net] if n.startswith("J"))

    def device_on(pin):                          # the harness cable whose core lands on a board pin
        return next((c["tag"] for c in harness["cables"] for w in c["cores"] if w["to"] == pin), None)

    rows = []
    # ---------------- drive board (RP2040): wheels
    for m, w in enumerate(WHEEL):
        cab = f"MOT-{w}"
        assert cab in cables
        for c, ch in enumerate("AB"):
            rows.append(row(f"ENC-{w}-{ch}", f"{WHEEL_NAME[w]} wheel encoder, channel {ch}", "counter in (PIO x4)",
                            "drive", f"GPIO {g['enc'][m][c]} ({jack(f'ENC{m}_{ch}_5V')}, cable {cab})",
                            f"{cpr} counts a wheel turn", "counts", "PIO, every edge",
                            "Supplier-published (64 CPR x 70:1, Pololu 37D)", "5 V encoder, divided to 3.3 V on the board"))
        for c, ch in enumerate("AB"):
            rows.append(row(f"PWM-{w}-{ch}", f"{WHEEL_NAME[w]} wheel motor, driver input {ch}", "PWM out", "drive",
                            f"GPIO {g['pwm'][m][c]} ({jack(f'PWM{m}_{ch}')})", "0-100 % duty", "%",
                            f"{pwm_hz} Hz", "Supplier-published (MDD3A up to 20 kHz)",
                            "both low = brake (10 k pull-downs hold it braked at reset)"))
    # ---------------- drive board: steering servos on the PCA9685
    for s, corner in enumerate(LINK_SERVO):
        ch = servo_ch[s]
        j = jack(f"SRV{ch}")
        rows.append(row(f"SRV-{corner}", f"{corner} corner steering servo (MG996R)", "servo pulse out (PCA9685)",
                        "drive", f"PCA9685 0x40 channel {ch} ({j}, cable {device_on(j)})",
                        "+/-60 deg (D-028); centre 1500 us, about 11.1 us a deg", "us", "50 Hz",
                        "Owner (range) / Assumption (scale)", "no position feedback: a hobby servo is open loop to us"))
    # ---------------- drive board: knees
    knee_l = [w["to"] for w in cables["KNEE-L"]["cores"] if w["signal"] in ("M+", "M-")]
    knee_r = [w["to"] for w in cables["KNEE-R"]["cores"] if w["signal"] in ("M+", "M-")]
    for k, side in enumerate(("L", "R")):
        name = "left" if side == "L" else "right"
        a, b = nets[f"KNEE_{side}_A"], nets[f"KNEE_{side}_B"]
        led = [x.split(".")[1] for x in (a + b) if x.startswith("U4.")]
        drv = [w["to"] for w in cables[f"KNEE-{side}"]["cores"] if w["signal"] in ("M+", "M-")]
        rows.append(row(f"KNEE-{side}-DIR", f"{name} knee actuator (Actuonix L16), its own driver channel",
                        "on / off + direction out", "drive",
                        f"PCA9685 0x40 {led[0]} / {led[1]} -> {jack(f'KNEE_{side}_A')} / {jack(f'KNEE_{side}_B')} -> "
                        f"{' / '.join(drv)}", "extend / stop / retract", "-", f"{rate_hz} Hz (link)", "Design (D-041)",
                        "10k pull-downs: stopped at reset"))
        pot = {w["signal"]: w["to"] for w in cables[f"KNEE-{side}"]["cores"] if w["signal"].startswith("POT")}
        wired = all(v != "capped" for v in pot.values())
        rows.append(row(f"KNEE-POT-{side}", f"{name} knee position pot (in the L16)",
                        "analog in (ADC)" if wired else "analog in (not wired)", "drive" if wired else "none",
                        f"GPIO {g['adc'][k]} (ADC{g['adc'][k] - 26}, {pot['POT wiper']}, cable KNEE-{side})" if wired
                        else ", ".join(f"{s}: {v}" for s, v in pot.items()),
                        "0-100 % stroke (ends set by calibration)", "%", f"{rate_hz} Hz (link)",
                        "Supplier-published (L16 -P has a pot) / Design (D-041 wiring)",
                        "10k + 100 nF filter (1 ms); out of its calibrated ends = broken wire, knee stops"))
    if "SW-HOME" in cables:
        sw = cables["SW-HOME"]
        on_board = any(x.startswith(sw["cores"][0]["to"]) for v in nets.values() for x in v)
        rows.append(row("KNEE-HOME", "knee home reed switch (closed = knees fully down)",
                        "digital in" if on_board else "none (removed from the board, D-041)", "drive" if on_board else "none",
                        f"{sw['cores'][0]['to']} (cable SW-HOME, side {sw['side']})", "closed / open", "-", "-",
                        "Design (D-029; removed D-041)", "the pots replace homing; CP-V2b takes it out of the CAD and harness"))
    # ---------------- drive board: angle sensors and pack monitor
    for a, name in enumerate(ANGLE):
        j = jack(f"MUX{a}_SDA").split(".")[0]
        rows.append(row(f"ANG-{a}", f"{name} angle sensor (AS5600 module)", "I2C in (behind the TCA9548A mux)",
                        "drive", f"mux 0x71 channel {a} -> AS5600 0x36 ({j}, cable {device_on(j + '.SDA')})",
                        "0-4095 raw (12 bit) = 0-360 deg", "raw / 0.01 deg", f"{rate_hz} Hz (link)",
                        "Supplier-published (AS5600)", "zero set by calibration (Config.angle_zero_raw)"))
    rows.append(row("PACK-V", "motor pack voltage (INA219)", "I2C in", "drive", "INA219 0x41, bus voltage",
                    "9.0-12.6 V (3S2P)", "mV", f"{rate_hz} Hz (link)", "Design (CP-R3)"))
    rows.append(row("PACK-I", "motor pack current, all motors together (INA219)", "I2C in", "drive",
                    "INA219 0x41 across the 0.002 ohm shunt R1", "0-20 A (fuse)", "mA", f"{rate_hz} Hz (link)",
                    "Design (CP-R5)", "the only measured motor current: per-motor currents are model estimates"))
    rows.append(row("I2C1", "drive board I2C bus: PCA9685 0x40, INA219 0x41, mux 0x71 (AS5600s behind it)", "I2C bus",
                    "drive", f"GPIO {g['i2c1_sda']} SDA, GPIO {g['i2c1_scl']} SCL", "-", "-", "-",
                    "Design (CP-R5)", "a stuck bus stops servos, knees, angles and pack readings together"))
    led = next(x for x in nets["LED_DRV"] if x.startswith(("U1.", "U4.")))
    rows.append(row("LED-HB", "drive board heartbeat LED", "digital out", "drive",
                    (f"PCA9685 0x40 {led.split('.')[1]} (D3)" if led.startswith("U4.") else f"GPIO {led[7:]} (D3)"),
                    "on / off", "-", "1 Hz blink", "Design (D-041: on the PCA9685)",
                    "a stuck I2C bus stops it too; the brain still sees faults over the link"))
    rows.append(row("LINK-UART", "link to the brain", "UART", "drive",
                    f"GPIO {g['uart0_tx']} TX, GPIO {g['uart0_rx']} RX (J18, cable LINK)",
                    f"{board['link']['baud']} baud, frames at {rate_hz} Hz", "-", f"{rate_hz} Hz",
                    "Design (CP-R4)", f"timeout {board['link']['timeout_ms']} ms -> wheels braked, knees stop"))
    # ---------------- brain (ESP32-S3 on the carrier)
    xshut = const(cfg_h, "kTofXshutPins")
    tof = const(cfg_h, "kTofAddr")
    rows += [
        row("LINK-UART-B", "link to the drive board (brain end)", "UART", "brain",
            f"GPIO {const(brain, 'kLinkTxPin')} TX, GPIO {const(brain, 'kLinkRxPin')} RX (carrier J18)",
            f"{board['link']['baud']} baud", "-", f"{rate_hz} Hz", "Design (CP-R9)"),
        row("IMU", "IMU, MPU6050 (GY-521): gyro for heading, accelerometer for tilt and tipped-over", "I2C in", "brain",
            f"I2C 0x{const(cfg_h, 'kImuAddr'):02X} on GPIO {const(cfg_h, 'kI2cSda')} / {const(cfg_h, 'kI2cScl')} "
            "(carrier J13)", "+/-500 deg/s gyro; tilt from gravity", "deg/s, deg", "brain loop",
            "Supplier-published (MPU6050)", "level is learnt at start-up: start it on level ground"),
        row("TOF-1", "laser distance, front-left (VL53L0X)", "I2C in", "brain",
            f"I2C 0x{tof[0]:02X}, XSHUT GPIO {xshut[0]} (carrier J15)", "about 0-1.2 m", "mm", "brain loop",
            "Supplier-published (VL53L0X)", "GPIO 0 is a boot pin: open-drain only"),
        row("TOF-2", "laser distance, front-right (VL53L0X)", "I2C in", "brain",
            f"I2C 0x{tof[1]:02X}, XSHUT GPIO {xshut[1]} (carrier J16)", "about 0-1.2 m", "mm", "brain loop",
            "Supplier-published (VL53L0X)", "GPIO 3 is a boot pin: open-drain only"),
        row("TOF-3", "laser distance, front (VL53L0X)", "I2C in", "brain", f"I2C 0x{tof[2]:02X}, always on (carrier J17)",
            "about 0-1.2 m", "mm", "brain loop", "Supplier-published (VL53L0X)"),
        *[row(f"GRID-{i + 1}", f"floor sensor, {what} (VL53L5CX, 8 x 8 distances)", "I2C in", "brain",
              f"I2C 0x29 on channel {i} of the hub (0x71, carrier J14)", "about 0.05-4 m, less in daylight", "mm", "15 Hz",
              "Supplier-published (VL53L5CX)", "D-048; off until `grid on`; driver written (CP-N7), not tried on a real one")
          for i, what in enumerate(("front-left", "front-right", "rear-left", "rear-right"))],
        row("CTRL-V", "control pack voltage (2S)", "analog in (divider 100k / 33k)", "brain",
            f"GPIO {const(cfg_h, 'kBatteryPin')} (ADC1)", "6.4-8.4 V", "V", "brain loop", "Calculated (divider)"),
        row("BUZZER", "buzzer", "digital out", "brain", f"GPIO {const(cfg_h, 'kBuzzerPin')} (NPN on the carrier)",
            "on / off", "-", "-", "Design (CP-P3)"),
        row("SPARE-47", "spare pin on the carrier's J18 header", "spare", "brain", "GPIO 47 (carrier J18)", "-", "-",
            "-", "Design", "the only free brain pin on J18 today; kept free (D-042: the e-stop is sensed from PACK-V)"),
    ]
    # ---------------- switches and D-040 additions
    rows += [
        row("SW-MOTOR", "motor pack switch (20 A DC, rear wall)", "power switch (not sensed)", "harness",
            "in the BAT lead to drive board J1", "on / off", "-", "-", "Design (CP-H1)",
            "the brain cannot tell it is off except by PACK-V"),
        row("SW-CTRL", "control pack switch", "power switch (not sensed)", "harness", "CTRL lead to carrier J20",
            "on / off", "-", "-", "Design (D-025)"),
        row("ESTOP", "hardware emergency stop, latching mushroom (fixed deck, rear): its NC contact feeds the relay "
            "coils", "safety contact (NEW)", "harness", "coil circuit of K2 (hold-in) and K1 (in the motor pack + lead), "
            "e6_estop.py", "pressed / released", "-", f"about {ESTOP['K1']['release_ms'][0]:.0f} ms (relay release)",
            "Design (D-042)", "single channel; drawn and cabled (CP-V3a)" if cad_counts(parts)["e_stop"] and "ESTOP" in
            cables else "single channel; in the wiring design and parts list; CAD and cables in CP-V3a"),
        row("RESET", "RESET push button (rear wall, beside the motor switch): restores motor power after an e-stop",
            "momentary contact (NEW)", "harness", "K2 coil feed, e6_estop.py", "pressed / released", "-", "-",
            "Design (D-042)", "twisting the e-stop out never restores power on its own"),
        row("MOTOR-OFF", "motor power off (e-stop, main switch, fuse or flat pack), seen by the brain",
            "derived from PACK-V (no new pin)", "brain", "Status pack_mv from the drive board's INA219",
            f"under {ESTOP['sense_mv'][0]} mV = off", "mV", "100 Hz", "Design (D-042)",
            "cannot tell the e-stop from the main switch: both mean stopped, reset needed"),
    ]

    # ---------------- control variables
    link_vars = []
    for frame, fields in st.items():
        for f, ctype, count, default, comment in fields:
            link_vars.append({"frame": frame, "field": f, "c_type": ctype, "count": count or "1", "default": default,
                              "meaning": comment,
                              "role": {"Drive": "command, brain -> drive board, every frame",
                                       "Config": "calibration / setting, brain -> drive board, every 2 s",
                                       "Status": "feedback, drive board -> brain, every frame"}[frame]})
    new_vars = [
        {"name": "surface_setup", "type": "enum " + " / ".join(SURFACES), "where": "brain (from the phone or ROS 2)",
         "default": "Flat", "evidence": "Design (D-040)",
         "meaning": "operator's choice; one input so an automatic detector can feed it later"},
        {"name": "motor_power_off", "type": "bool", "where": "brain (MOTOR-OFF)", "default": "-",
         "evidence": "Design (D-042)", "meaning": "true while the drive board reads the motor pack under 5 V"},
        {"name": "reset_needed", "type": "bool", "where": "brain", "default": "true at power-up",
         "evidence": "Design (D-042)", "meaning": "set at power-up and when motor power returns; motion refused until "
                                              "`reset` or the phone's Reset"},
    ]

    # ---------------- counts: CAD, harness, firmware
    cad = cad_counts(parts)
    knee_channels = len({tuple(knee_l), tuple(knee_r)})
    fw_knee_channels = 2 if re.search(r"knee_dir\s*\[", main) else 1            # one direction for both, or one each
    fw_pots = 2 if "adc_read" in main else 0
    pots_wired = sum(1 for t in ("KNEE-L", "KNEE-R")
                     if all(w["to"] != "capped" for w in cables[t]["cores"] if w["signal"].startswith("POT")))
    counts = [
        ("wheel motors with encoders", len(cad["wheel_motors"]), sum(t.startswith("MOT-") for t in cables),
         const(link_h, "kWheels6")),
        ("steering servos", len(cad["steering_servos"]), sum(t.startswith("SRV-") for t in cables),
         const(link_h, "kServos")),
        ("knee actuators (separate drive channels)", len(cad["knee_actuators"]),
         f"{sum(t.startswith('KNEE-') for t in cables)} on {knee_channels} channel(s)",
         f"{const(link_h, 'kKnees')} in the link, {fw_knee_channels} channel(s)"),
        ("knee position pots (in the actuators) / wired / read", len(cad["knee_actuators"]), pots_wired, fw_pots),
        ("knee home switches", len(cad["knee_home_switches"]), int("SW-HOME" in cables),
         int(bool(re.search(r"kKneeHome\s*=", main)))),
        ("angle sensors", len(cad["angle_sensor_caps"]), sum(t.startswith("ANG-") for t in cables),
         const(link_h, "kAngles")),
        ("IMU", len(cad["imu"]), int("IMU" in cables), 1),
        ("laser distance sensors", len(cad["laser_sensors"]), sum(t.startswith("LAS-") for t in cables), len(tof)),
        ("floor sensors", len(cad["floor_sensors"]), sum(bool(re.fullmatch("FLR-[FR][LR]", t)) for t in cables),
         const(read(ROOT / "firmware/lib/rover_core/src/rover_lookout.h"), "kEyes")),
        ("hardware e-stop", len(cad["e_stop"]), int("ESTOP" in cables),
         int(bool(re.search(r"reset_needed|motor_power_off", brain)))),
    ]

    # ---------------- mismatches, each found from the sources above
    mm = []

    def add(sev, what, why, where):
        mm.append({"severity": sev, "what": what, "why_it_matters": why, "decide_in": where})

    if knee_l == knee_r:
        add("high", "Both knee actuators share one driver channel (" + ", ".join(sorted(set(knee_l))) + ").",
            "The knees cannot move separately, and if one jams or runs slower the other keeps going, twisting the body "
            "between the rockers. The Slope and Kerb setups may want different knee positions per side.", "CP-V3, CP-V6")
    elif fw_knee_channels < knee_channels:
        add("high", "The schematic and harness give each knee its own channel (D-041), but the drive board firmware "
            "still drives both knees with one direction.",
            "Until CP-V2c the firmware cannot move or stop one knee alone, so the fix is only on paper.", "CP-V2c")
    if pots_wired < 2:
        add("high", "The knee pots are capped: knee position is a time estimate (fault bit kKneeEstimated).",
            "D-029 chose L16 actuators with pots, but nothing reads them. A time estimate drifts and cannot see a stall "
            "between the ends. The sims need a real knee angle to compare against.", "CP-V6 (PCB rev 2 later)")
    elif fw_pots < 2:
        add("high", "The knee pots are wired to GPIO 28 / 29 (D-041), but the firmware does not read them yet: knee "
            "position is still a time estimate (kKneeEstimated).",
            "A time estimate drifts and cannot see a stall between the ends; CP-V2c adds the reading, the position loop "
            "and the broken-wire check.", "CP-V2c")
    home_wired = "SW-HOME" in cables and any(x == cables["SW-HOME"]["cores"][0]["to"] for v in nets.values() for x in v)
    if cad["knee_home_switches"] and not home_wired:
        add("medium", "The knee home switch is still drawn in the CAD and listed in the harness, but D-041 took it off "
            "the board (J22 not connected).",
            "A part that is drawn but not wired gets bought and fitted for nothing; the pots replace homing.", "CP-V2b")
    elif len(cad["knee_home_switches"]) == 1:
        add("medium", "One knee home switch, on the left knee only (CAD and harness).",
            "The right knee is never homed on its own; with the shared channel it is assumed to be where the left is.",
            "CP-V6")
    if not cad["knee_home_switches"] and re.search(r"kKneeHome\s*=", main):
        add("high", "The drive board firmware still homes the knees on a switch that is no longer fitted (kKneeHome; "
            "D-041 removed the switch, its cable and J22).",
            "On a built robot the first knee move would run to the stroke timer and stop with kKneeFault; CP-V2c "
            "replaces homing with the pots.", "CP-V2c")
    if not cad["imu"] or not cad["laser_sensors"]:
        add("high", "The IMU and the three laser sensors are in the firmware, the brain board and the parts list, but "
            "not drawn on the Explorer 6 CAD.",
            "The Slope setup's tilt guard and tipped-over check need the IMU fixed level to the body; the lasers need a "
            "clear view forward. Their place, mounting and cables are not designed.", "CP-V3 (safety), CAD later")
    if not ESTOP["checks"]["all_ok"]:
        add("high", "The e-stop circuit fails a rating check (e6_estop.json).", "Pick parts that pass.", "CP-V3")
    if not cad["e_stop"] or "ESTOP" not in cables:
        add("medium", "The e-stop, RESET and their two relays are in the wiring design and the parts list "
            "(e6_estop.py, D-042) but not drawn in the CAD, and their cables are not cut or routed.",
            "Their holes in the deck and the rear wall, the relays' place in the tray and the cable lengths are open.",
            "CP-V3a")
    if not re.search(r"reset_needed|motor_power_off", brain):
        add("high", "The brain has no 'motor power off, reset needed' state yet (D-042).",
            "After RESET restores motor power, a phone or script still sending a drive command would start the wheels "
            "at once (E6_SAFETY.md H16).", "CP-V8")
    used = {p["gpio"] for p in board["pins"]}
    if len(used) == board["mcu"]["gpio_count"]:
        free_out = sorted(int(x[6:]) for x in D.NO_CONNECT if x.startswith("U4.LED"))
        add("medium", f"The drive board uses all {len(used)} RP2040 pins; the brain has one spare on J18 (GPIO 47).",
            "A new input on the drive board needs a board change (an I2C expander or ADC); outputs can still use the "
            f"PCA9685's free channels ({free_out[0]}-{free_out[-1]}). The e-stop needs no pin: it is sensed from "
            "PACK-V (D-042).", "CP-V6")
    if any("lift" in p["use"] for p in board["pins"]) or "lift" in board["i2c_devices"][0]["use"]:
        add("low", "The drive board's pin map and schematic still call the knee channel and switch 'lift'.",
            "Two names for one thing cause wiring and reading mistakes at the bench.", "CP-V8 (rename only)")
    if cfg_default.get("kp_x1000") == "0" and cfg_default.get("ki_x1000") == "0":
        add("medium", "The speed loop gains default to 0 (Config.kp_x1000, ki_x1000).",
            "Untuned: the wheels run open loop until someone tunes them. CP-V4 writes the tuning procedure; CP-V11 tunes "
            "on the simulated motor first.", "CP-V4, CP-V11")
    if "estimated motor currents" in link_h:
        add("medium", "Per-motor currents are model estimates; only the pack total is measured (PACK-I).",
            "A stalled or dragging wheel is seen only through speed error and the pack total, not its own current.",
            "CP-V5, CP-V6")
    add("info", "Steering order differs between the link (FL, FR, RL, RR) and the PCB (J23-J26 = RL, FL, RR, FR).",
        f"Already handled: drive board main.cpp maps it (kServoChannel = {servo_ch}), and a test checks it. Listed so "
        "nobody 'fixes' one side at the bench.", "-")
    add("info", "Steering servos (MG996R) have no position feedback.",
        "A blocked corner is not detected; the brain assumes it reached its angle at about 0.2 s per 60 deg.", "CP-V6")

    return {
        "_label": "Generated by product/rover/e6_io_list.py (CP-V2, D-040). Concept: nobody has wired one yet.",
        "counts": [{"what": a, "cad": b, "harness": c, "firmware": d} for a, b, c, d in counts],
        "io": rows,
        "link_variables": link_vars,
        "fault_bits": faults(link_h),
        "new_variables": new_vars,
        "mismatches": mm,
    }


def markdown(d: dict) -> str:
    L = ["# Explorer 6 I/O list (CP-V2, D-040)", "",
         "Every motor, sensor, signal and control variable, once, like a PLC panel's I/O list. Generated by "
         "`product/rover/e6_io_list.py` from the drive board pin map, its schematic, the cable list, the CAD parts map "
         "and the firmware; do not edit by hand. Internal page. Concept: nobody has wired one yet.", "",
         "PLC view: the brain (ESP32-S3) is the PLC; the drive board (RP2040) is a remote I/O and drive rack on a "
         "fieldbus (the UART link); the link variables below are the fieldbus tags.", "",
         "## 1. What exists where", "", "| Item | In the CAD | In the harness | In the firmware |", "|---|---|---|---|"]
    L += [f"| {c['what']} | {c['cad']} | {c['harness']} | {c['firmware']} |" for c in d["counts"]]
    L += ["", "## 2. Mismatches to settle", "", "| Severity | What | Why it matters | Decide in |", "|---|---|---|---|"]
    L += [f"| {m['severity']} | {m['what']} | {m['why_it_matters']} | {m['decide_in']} |" for m in d["mismatches"]]
    L += ["", "## 3. Physical I/O", "", "| Tag | Device | Type | Board | Pin | Range | Units | Rate | Evidence | Note |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    L += ["| " + " | ".join(str(r[k]) for k in ("tag", "device", "type", "board", "pin", "range", "units", "rate",
                                                 "evidence", "note")) + " |" for r in d["io"]]
    L += ["", "## 4. Link variables (the fieldbus tags)", "",
          "Drive = command, Config = calibration and settings (what CP-V4's procedures set), Status = feedback. "
          "Read from `firmware/lib/rover_core/src/drive_link.h`.", "",
          "| Frame | Field | C type | Count | Default | Meaning |", "|---|---|---|---|---|---|"]
    L += [f"| {v['frame']} | `{v['field']}` | {v['c_type']} | {v['count']} | `{v['default']}` | {v['meaning']} |"
          for v in d["link_variables"]]
    L += ["", "## 5. Fault bits (Status.faults)", "", "| Bit | Name | Meaning |", "|---|---|---|"]
    L += [f"| {f['bit']} | `{f['name']}` | {f['meaning']} |" for f in d["fault_bits"]]
    L += ["", "## 6. New variables (D-040)", "", "| Name | Type | Where | Default | Evidence | Meaning |",
          "|---|---|---|---|---|---|"]
    L += [f"| `{v['name']}` | {v['type']} | {v['where']} | {v['default']} | {v['evidence']} | {v['meaning']} |"
          for v in d["new_variables"]]
    return "\n".join(L) + "\n"


def main():
    d = build()
    OUT_JSON.write_text(json.dumps(d, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    OUT_MD.write_text(markdown(d), encoding="utf-8")
    print(f"{len(d['io'])} I/O rows, {len(d['link_variables'])} link variables, {len(d['fault_bits'])} fault bits")
    for c in d["counts"]:
        print(f"  {c['what']}: CAD {c['cad']}, harness {c['harness']}, firmware {c['firmware']}")
    for m in d["mismatches"]:
        print(f"  [{m['severity']}] {m['what']}")


if __name__ == "__main__":
    main()
