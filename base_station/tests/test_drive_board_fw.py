"""CP-R8: the drive board firmware's pins and I2C addresses (firmware/drive_board/main.cpp) match the board's pin
map (product/rover/drive_board.json), and the build pieces are in place."""
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BOARD = json.loads((ROOT / "product" / "rover" / "drive_board.json").read_text(encoding="utf-8"))
MAIN = (ROOT / "firmware" / "drive_board" / "main.cpp").read_text(encoding="utf-8")
FW = ROOT / "firmware"


def const(name):
    m = re.search(rf"\b{name}\s*(?:\[[^\]]*\])?\s*=\s*\{{([^}}]*)\}}", MAIN) or re.search(rf"\b{name}\s*=\s*(\w+)", MAIN)
    return [int(v, 0) for v in re.findall(r"0x[0-9A-Fa-f]+|\d+", m.group(1))]


def pins(kind):
    return [p for p in BOARD["pins"] if p["kind"] == kind]


def test_encoder_and_pwm_pins_match_the_pin_map():
    enc = {p["motor"]: [] for p in pins("encoder")}
    for p in pins("encoder"):
        enc[p["motor"]].append(p["gpio"])
    assert const("kEncA") == [min(enc[m]) for m in range(6)]
    pwm = {p["motor"]: [] for p in pins("pwm")}
    for p in pins("pwm"):
        pwm[p["motor"]].append(p["gpio"])
    assert const("kPwmA") == [min(pwm[m]) for m in range(6)]
    assert all(g % 2 == 0 for g in const("kPwmA"))              # channel A of a slice, B = A + 1


def test_bus_switch_led_and_uart_pins():
    g = {p["kind"]: p["gpio"] for p in BOARD["pins"] if p["kind"] not in ("encoder", "pwm")}
    assert const("kSda") == [g["i2c1_sda"]] and const("kScl") == [g["i2c1_scl"]]
    assert const("kUartTx") == [g["uart0_tx"]] and const("kUartRx") == [g["uart0_rx"]]
    assert BOARD["pwm_hz"] == const("kPwmHz")[0]


def test_knee_pot_pins_match_and_the_old_switch_and_led_pins_are_gone():
    # D-041 (CP-V2c): the knee pots on GPIO 28 / 29, the LED on PCA9685 LED8, each knee on its own channel
    adc = sorted((p["knee"], p["gpio"]) for p in BOARD["pins"] if p["kind"] == "adc")
    assert const("kKneePot") == [g for _, g in adc]
    assert "kKneeHome =" not in MAIN and "kLed =" not in MAIN
    pca = next(d["use"] for d in BOARD["i2c_devices"] if d["part"].startswith("PCA9685"))
    assert "ch 4-5" in pca and "ch 6-7" in pca and "ch 8" in pca
    assert const("kKneeChannel") == [4, 6] and const("kHeartbeatChannel") == [8]
    assert "hardware_adc" in (FW / "drive_board" / "CMakeLists.txt").read_text(encoding="utf-8")


def test_i2c_addresses_match():
    addr = {d["part"].split()[0]: int(d["addr"], 16) for d in BOARD["i2c_devices"]}
    assert const("kPca") == [addr["PCA9685"]] and const("kIna") == [addr["INA219"]]
    assert const("kMux") == [addr["TCA9548A"]] and const("kAs5600") == [addr["AS5600"]]


def test_build_pieces_and_host_tests_exist():
    for p in ("drive_board/CMakeLists.txt", "drive_board/quad4.pio", "drive_board/quad4.pio.h", "drive_board/README.md",
              "tools/build_drive_board.py", "lib/rover_core/src/drive_core.h", "test/test_drive_core/test_drive_core.cpp",
              "test/test_drive_quad/test_drive_quad.cpp"):
        assert (FW / p).exists(), p
    assert "PICO_NO_PICOTOOL" in (FW / "drive_board" / "CMakeLists.txt").read_text(encoding="utf-8")


def test_servo_channels_follow_the_pcb_plugs():
    """CP-R13 found it: the link's servo order (FL, FR, RL, RR) is not the PCB's channel order (J23-J26 = RL, FL,
    RR, FR on PCA9685 channels 0-3): main.cpp maps it."""
    drive_py = (ROOT / "product" / "rover" / "pcb" / "drive.py").read_text(encoding="utf-8")
    pcb_order = re.search(r"Steering servo \{\[([^\]]*)\]", drive_py).group(1)
    pcb = [w.strip().strip("'") for w in pcb_order.split(",")]
    link = ["front-left", "front-right", "rear-left", "rear-right"]
    assert const("kServoChannel") == [pcb.index(n) for n in link]
