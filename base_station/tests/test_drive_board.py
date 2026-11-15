"""CP-R4 (D-027): the drive board's pin map obeys the RP2040's rules, and the doc and link header agree with it."""
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BOARD = json.loads((ROOT / "product" / "rover" / "drive_board.json").read_text(encoding="utf-8"))
DOC = (ROOT / "product" / "rover" / "DRIVE_BOARD.md").read_text(encoding="utf-8")
LINK = (ROOT / "firmware" / "lib" / "rover_core" / "src" / "drive_link.h").read_text(encoding="utf-8")
PINS = BOARD["pins"]


def test_every_gpio_used_once():
    gpios = [p["gpio"] for p in PINS]
    assert sorted(gpios) == list(range(BOARD["mcu"]["gpio_count"]))      # all 30, none twice


def test_uart_and_i2c_sit_on_pins_that_can_carry_them():
    """RP2040 function table: UART0 TX on GPIO 0/12/16/28, RX on 1/13/17/29; I2C1 SDA on 2+4k, SCL on 3+4k."""
    by = {p["kind"]: p["gpio"] for p in PINS if p["kind"] in ("uart0_tx", "uart0_rx", "i2c1_sda", "i2c1_scl")}
    assert by["uart0_tx"] in (0, 12, 16, 28) and by["uart0_rx"] in (1, 13, 17, 29)
    assert (by["i2c1_sda"] - 2) % 4 == 0 and (by["i2c1_scl"] - 3) % 4 == 0


def test_encoders_fit_the_pio_and_pwm_pairs_share_a_slice():
    """Each quadrature encoder needs its A and B on two consecutive pins (one PIO state machine; 6 of the 8). Each
    motor's two PWM inputs sit on one PWM slice (slice = (gpio / 2) mod 8), so A and B switch together at 20 kHz."""
    for m in range(6):
        enc = sorted(p["gpio"] for p in PINS if p["kind"] == "encoder" and p["motor"] == m)
        pwm = sorted(p["gpio"] for p in PINS if p["kind"] == "pwm" and p["motor"] == m)
        assert len(enc) == 2 and enc[1] == enc[0] + 1, m
        assert len(pwm) == 2 and pwm[0] % 2 == 0 and pwm[1] == pwm[0] + 1, m
    slices = [(g // 2) % 8 for g in sorted(p["gpio"] for p in PINS if p["kind"] == "pwm")][::2]
    assert len(set(slices)) == 6                                              # no two motors on one slice
    assert BOARD["pwm_hz"] <= 20000                                           # the MDD3A's limit


def test_i2c_addresses_do_not_clash_and_the_angle_sensors_use_the_mux():
    addrs = [d["addr"] for d in BOARD["i2c_devices"] if "behind the mux" not in d["part"]]
    assert len(addrs) == len(set(addrs))
    assert "0x41" in addrs and "0x40" in addrs                                # INA219 moved off the PCA9685's 0x40


def test_link_numbers_match_the_header():
    assert f"kBaud = {BOARD['link']['baud']}" in LINK
    assert f"kTimeoutMs = {BOARD['link']['timeout_ms']}" in LINK
    assert "counts_per_rev = 4480" in LINK                                   # 64 CPR x 70:1 (CP-R3's motor)
    assert "stall_a = 5.5f" in LINK and "no_load_wheel_rpm = 150.0f" in LINK   # the Pololu 12 V table


def test_doc_covers_the_board():
    for gp in PINS:
        assert f"| {gp['gpio']} | {gp['use']} |" in DOC, gp["gpio"]
    for words in ("watchdog", "460800", "CRC-16", "current limit", "pull-down", "D-025", "kLinkLost"):
        assert words in DOC, words
    for t in re.findall(r"k(Drive|Config|Status) = (0x[0-9A-F]+|\d+)", LINK):
        assert t[0] in DOC
