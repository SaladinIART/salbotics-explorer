"""Carrier PCB rev 1 schematic as a scripted netlist (CP-P3, D-023). Source of truth for the board's connections.

    python product/rover/pcb/carrier.py          # check the rules, write carrier.net and CARRIER.md
The schematic is this file (written before KiCad was installed). `carrier.net` is a KiCad netlist; `layout.py`
(CP-P4) places and routes the board from it. `CARRIER.md` lists every plug's pins, the nets, the parts and the
current check. Rev 1: the ESP32-S3-DevKitC-1 plugs into 2 sockets; the two Cytron MDD3A boards sit on standoffs above
the carrier, each joined by a 6-wire cable to J5 / J6. The motor leads go to the MDD3A screw terminals (motor current
never crosses the board); each motor's 4 encoder wires come to a keyed plug here.
"""
import math
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
CONFIG = ROOT / "firmware" / "lib" / "rover_core" / "src" / "rover_config.h"
NET_FILE = HERE / "carrier.net"
DOC_FILE = HERE / "CARRIER.md"

# ESP32-S3-DevKitC-1 headers, pin 1 to 22 (Assumption: from Espressif's board pinout, check on the real board).
DEVKIT_J1 = ["3V3", "3V3", "RST", "GPIO4", "GPIO5", "GPIO6", "GPIO7", "GPIO15", "GPIO16", "GPIO17", "GPIO18",
             "GPIO8", "GPIO3", "GPIO46", "GPIO9", "GPIO10", "GPIO11", "GPIO12", "GPIO13", "GPIO14", "5V", "GND"]
DEVKIT_J3 = ["GND", "TX", "RX", "GPIO1", "GPIO2", "GPIO42", "GPIO41", "GPIO40", "GPIO39", "GPIO38", "GPIO37",
             "GPIO36", "GPIO35", "GPIO0", "GPIO45", "GPIO48", "GPIO47", "GPIO21", "GPIO20", "GPIO19", "GND", "GND"]
# Pins the board must not use: octal PSRAM 35-37, UART0 43/44 (TX/RX), strapping 45/46, USB 19/20, RGB LED 38/48.
FORBIDDEN = {"GPIO35", "GPIO36", "GPIO37", "TX", "RX", "GPIO45", "GPIO46", "GPIO19", "GPIO20", "GPIO38", "GPIO48"}
STRAPPING_OK = {"GPIO0", "GPIO3"}  # only as open-drain XSHUT lines with a pull-up (D-023 CP-P3 amendment)
# MDD3A input header order, Supplier-published (Cytron MDD3A datasheet rev 1.0, figure 2). The pins point up from the
# MDD3A's top face, so the MDD3A sits on 4 standoffs above the carrier and a 6-wire cable joins it to J5 / J6.
MDD3A = ["M1A", "M1B", "5VO", "GND", "M2A", "M2B"]
# Wheel order as in rover_config.h (kFL, kRL, kFR, kRR): driver socket, channel, encoder plug.
WHEELS = [("FL", "J5", "M1", "J9"), ("RL", "J5", "M2", "J10"), ("FR", "J6", "M1", "J11"), ("RR", "J6", "M2", "J12")]
PACK = ["VBAT_PACK", "VBAT_PACK", "GND", "GND", "5V", "3V3", "SDA", "SCL", "GPIO41", "GPIO42", "GPIO47", "GND"]

# ref: (value, footprint (KiCad 10 library names, checked at CP-P4), pin names in pin-number order, note).
# KiCad diode footprints: pin 1 is the cathode (K).
PARTS = {
    "J1": ("XT30PW-M", "Connector_AMASS:AMASS_XT30PW-M_1x02_P2.50mm_Horizontal", ["BAT-", "BAT+"],
           "Battery in, from the protection board's P+ / P- (KiCad footprint: pad 2 is +)"),
    "F1": ("10 A blade fuse", "Fuse:FuseHolder_Blade_ATO_Littelfuse_FLR_178.6165", ["1", "2"], "Main fuse"),
    "J2": ("Screw terminal 2P 5.08", "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal", ["IN", "OUT"],
           "Power switch on the rear flange (2 wires)"),
    "J3": ("Screw terminal 2P 5.08", "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal", ["VB+", "VB-"],
           "Left MDD3A power (VB+ / VB-)"),
    "J4": ("Screw terminal 2P 5.08", "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal", ["VB+", "VB-"],
           "Right MDD3A power (VB+ / VB-)"),
    "J5": ("JST-XH 6P", "Connector_JST:JST_XH_B6B-XH-A_1x06_P2.50mm_Vertical", MDD3A,
           "Cable to the left MDD3A input pins (FL = M1, RL = M2); MDD3A on 4 standoffs above the carrier"),
    "J6": ("JST-XH 6P", "Connector_JST:JST_XH_B6B-XH-A_1x06_P2.50mm_Vertical", MDD3A,
           "Cable to the right MDD3A input pins (FR = M1, RR = M2); MDD3A on 4 standoffs above the carrier"),
    "J7": ("Socket 1x22 2.54", "Connector_PinSocket_2.54mm:PinSocket_1x22_P2.54mm_Vertical", DEVKIT_J1,
           "ESP32-S3-DevKitC-1 header J1"),
    "J8": ("Socket 1x22 2.54", "Connector_PinSocket_2.54mm:PinSocket_1x22_P2.54mm_Vertical", DEVKIT_J3,
           "ESP32-S3-DevKitC-1 header J3"),
    "U2": ("LM2596 module, set to 5.2 V", "Salbotics:LM2596_module", ["IN+", "IN-", "OUT+", "OUT-"],
           "Buck module soldered on 4 pin legs (corner pads: Assumption, measure the module)"),
    "D1": ("1N5819", "Diode_THT:D_DO-41_SOD81_P10.16mm_Horizontal", ["K", "A"],
           "5 V diode: USB and the regulator cannot feed each other"),
    "C1": ("470 uF 16 V", "Capacitor_THT:CP_Radial_D8.0mm_P3.50mm", ["+", "-"], "Battery bus bulk capacitor"),
    "C2": ("100 uF 10 V", "Capacitor_THT:CP_Radial_D6.3mm_P2.50mm", ["+", "-"], "5 V bulk capacitor"),
    "C3": ("100 nF", "Capacitor_THT:C_Disc_D5.0mm_W2.5mm_P5.00mm", ["1", "2"], "Battery sense filter"),
    "R1": ("100k", "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal", ["1", "2"], "Divider top"),
    "R2": ("33k", "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal", ["1", "2"], "Divider bottom"),
    "J9": ("JST-XH 4P", "Connector_JST:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical", ["GND", "3V3", "A", "B"],
           "Front-left encoder"),
    "J10": ("JST-XH 4P", "Connector_JST:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical", ["GND", "3V3", "A", "B"],
            "Rear-left encoder"),
    "J11": ("JST-XH 4P", "Connector_JST:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical", ["GND", "3V3", "A", "B"],
            "Front-right encoder"),
    "J12": ("JST-XH 4P", "Connector_JST:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical", ["GND", "3V3", "A", "B"],
            "Rear-right encoder"),
    "J13": ("JST-XH 4P", "Connector_JST:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical", ["GND", "3V3", "SDA", "SCL"],
            "I2C port 1: MPU6050 IMU (0x68)"),
    "J14": ("JST-XH 4P", "Connector_JST:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical", ["GND", "3V3", "SDA", "SCL"],
            "I2C port 2: spare; with the forklift pack, the PCA9685 steering servo board (0x40, D-024)"),
    "J15": ("JST-XH 5P", "Connector_JST:JST_XH_B5B-XH-A_1x05_P2.50mm_Vertical",
            ["GND", "3V3", "SDA", "SCL", "XSHUT"], "Laser sensor 1 (front-left), switched by GPIO 0"),
    "J16": ("JST-XH 5P", "Connector_JST:JST_XH_B5B-XH-A_1x05_P2.50mm_Vertical",
            ["GND", "3V3", "SDA", "SCL", "XSHUT"], "Laser sensor 2 (front-right), switched by GPIO 3"),
    "J17": ("JST-XH 5P", "Connector_JST:JST_XH_B5B-XH-A_1x05_P2.50mm_Vertical",
            ["GND", "3V3", "SDA", "SCL", "XSHUT"], "Laser sensor 3 (front), always on"),
    "R3": ("10k", "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal", ["1", "2"], "SDA pull-up"),
    "R4": ("10k", "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal", ["1", "2"], "SCL pull-up"),
    "R5": ("10k", "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal", ["1", "2"],
           "XSHUT 1 pull-up (also holds GPIO 0 high for a normal boot)"),
    "R6": ("10k", "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal", ["1", "2"], "XSHUT 2 pull-up"),
    "R7": ("10k", "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal", ["1", "2"], "XSHUT 3 pull-up"),
    "R8": ("330R", "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal", ["1", "2"],
           "GPIO 0 series resistor: limits current to 10 mA if firmware drives high while BOOT is pressed"),
    "R9": ("330R", "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal", ["1", "2"],
           "GPIO 3 series resistor"),
    "Q1": ("S8050 NPN", "Package_TO_SOT_THT:TO-92_Inline_Wide", ["E", "B", "C"], "Buzzer switch"),
    "R10": ("1k", "Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal", ["1", "2"], "Q1 base"),
    "BZ1": ("Active buzzer 5 V", "Buzzer_Beeper:Buzzer_12x9.5RM7.6", ["+", "-"], "Alarm"),
    "D2": ("1N4148", "Diode_THT:D_DO-35_SOD27_P7.62mm_Horizontal", ["K", "A"], "Buzzer coil clamp"),
    "F2": ("PTC 1.1 A hold (Bourns MF-R110 or equal)", "Fuse:Fuse_Bourns_MF-RHT100", ["1", "2"], "Pack header battery feed"),
    "F3": ("PTC 1.1 A hold (Bourns MF-R110 or equal)", "Fuse:Fuse_Bourns_MF-RHT100", ["1", "2"],
           "Servo supply feed (D-024): trips on a long servo stall"),
    "J19": ("Screw terminal 2P 5.08", "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal",
            ["SRV+", "GND"], "Fused battery out to the forklift pack's 6 V servo module (D-024); unused otherwise"),
    "J18": ("Box header 2x6 2.54", "Connector_IDC:IDC-Header_2x06_P2.54mm_Vertical", PACK,
            "Pack header (top deck): packs bring their own regulator"),
    # D-025 (CP-B2): separate control pack, and motor-pack volts and current
    "J20": ("Screw terminal 2P 5.08", "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal", ["VIN", "GND"],
            "Control pack in (D-025): + through the control switch on the rear flange, - straight from the pack"),
    "F4": ("PTC 1.1 A hold (Bourns MF-R110 or equal)", "Fuse:Fuse_Bourns_MF-RHT100", ["1", "2"],
           "Control pack fuse (D-025): 1.9x the controllers' peak (sim/power_split.py)"),
    "R11": ("0.01 ohm 2 W shunt, 1 %", "Resistor_THT:R_Axial_DIN0414_L11.9mm_D4.5mm_P5.08mm_Vertical", ["1", "2"],
            "Motor current shunt (D-025), standing: every amp of the motor pack passes through it"),
    "U3": ("INA219 module (its 0.1 ohm shunt removed; A0 bridged: 0x41)",
           "Connector_PinSocket_2.54mm:PinSocket_1x06_P2.54mm_Vertical", ["VCC", "GND", "SCL", "SDA", "VIN-", "VIN+"],
           "Motor pack volts and current over I2C (D-025); the module stands in this socket and reads R11. Pin order "
           "Assumption (Adafruit-style header): check yours"),
}

GND_PINS = ["J1.BAT-", "J20.GND", "U3.GND", "J3.VB-", "J4.VB-", "J5.GND", "J6.GND", "U2.IN-", "U2.OUT-", "R2.2", "C1.-", "C2.-", "C3.2",
            "Q1.E", "J7.GND", "J8.GND"] + [f"{j}.GND" for j in ("J9", "J10", "J11", "J12", "J13", "J14", "J15",
                                                                "J16", "J17", "J18")] + ["J19.GND"]
V33_PINS = ["J7.3V3"] + [f"{j}.3V3" for j in ("J9", "J10", "J11", "J12", "J13", "J14", "J15", "J16", "J17",
                                              "J18")] + ["R3.1", "R4.1", "R5.1", "R6.1", "R7.1", "U3.VCC"]
I2C_PORTS = ("J13", "J14", "J15", "J16", "J17", "J18")
NETS = {
    "BAT_IN": ["J1.BAT+", "F1.1"],
    "BAT_FUSED": ["F1.2", "J2.IN"],
    # Motor pack (D-025): switched, then through the shunt R11 to the drivers, the servo feed and the pack header
    "VMOT_SW": ["J2.OUT", "R11.1", "U3.VIN+"],
    "VMOT": ["R11.2", "U3.VIN-", "J3.VB+", "J4.VB+", "C1.+", "F2.1", "F3.1"],
    # Control pack (D-025): its own switch and fuse, then the 5.2 V regulator and the battery divider
    "CTRL_IN": ["J20.VIN", "F4.1"],
    "VCTRL": ["F4.2", "U2.IN+", "R1.1"],
    "VBAT_SERVO": ["F3.2", "J19.SRV+"],
    "GND": GND_PINS,
    "5V_REG": ["U2.OUT+", "D1.A"],
    "+5V": ["D1.K", "J7.5V", "C2.+", "BZ1.+", "D2.K", "J18.5V"],
    "+3V3": V33_PINS,
    "VBAT_SENSE": ["R1.2", "R2.1", "C3.1", "J8.GPIO1"],
    "BUZ": ["J8.GPIO2", "R10.1"],
    "BUZ_BASE": ["R10.2", "Q1.B"],
    "BUZ_LOW": ["Q1.C", "BZ1.-", "D2.A"],
    "SDA": ["J8.GPIO39", "R3.2"] + [f"{j}.SDA" for j in I2C_PORTS] + ["U3.SDA"],
    "SCL": ["J8.GPIO40", "R4.2"] + [f"{j}.SCL" for j in I2C_PORTS] + ["U3.SCL"],
    "XSHUT1_GPIO": ["J8.GPIO0", "R8.1"],
    "TOF1_XSHUT": ["R8.2", "R5.2", "J15.XSHUT"],
    "XSHUT2_GPIO": ["J7.GPIO3", "R9.1"],
    "TOF2_XSHUT": ["R9.2", "R6.2", "J16.XSHUT"],
    "TOF3_XSHUT": ["R7.2", "J17.XSHUT"],
    "VBAT_PACK": ["F2.2", "J18.VBAT_PACK"],
    "PACK_IO1": ["J8.GPIO41", "J18.GPIO41"],
    "PACK_IO2": ["J8.GPIO42", "J18.GPIO42"],
    "PACK_IO3": ["J8.GPIO47", "J18.GPIO47"],
}
# Motor driver inputs and encoders, per wheel: GPIO numbers come from rover_config.h (read below).
NO_CONNECT = {"J5.5VO", "J6.5VO", "J7.RST"}  # MDD3A 5 V outputs stay off our 5 V rail


def esp_ref(gpio: int) -> str:
    name = f"GPIO{gpio}"
    if name in DEVKIT_J1:
        return f"J7.{name}"
    if name in DEVKIT_J3:
        return f"J8.{name}"
    raise ValueError(f"GPIO {gpio} is not on the DevKitC-1 headers")


def read_config(path: Path = CONFIG) -> dict:
    """Pins from rover_config.h, so the board and the firmware cannot drift apart."""
    h = path.read_text(encoding="utf-8")

    def arr(name):
        m = re.search(rf"{name}[^=]*=\s*\{{(.*?)\}};", h, re.S)
        assert m, f"{name} not found in {path.name}"
        return [int(v) for v in re.findall(r"\d+", m.group(1))]

    def one(name):
        m = re.search(rf"constexpr uint8_t {name} = (\d+);", h)
        assert m, f"{name} not found in {path.name}"
        return int(m.group(1))

    motors, encoders = arr("kMotorPins"), arr("kEncoderPins")
    return {"motor": [motors[i:i + 2] for i in (0, 2, 4, 6)], "encoder": [encoders[i:i + 2] for i in (0, 2, 4, 6)],
            "battery": one("kBatteryPin"), "buzzer": one("kBuzzerPin"), "sda": one("kI2cSda"),
            "scl": one("kI2cScl"), "pack": arr("kPackGpio"), "xshut": arr("kTofXshutPins")}


def nets(cfg: dict | None = None) -> dict:
    cfg = cfg or read_config()
    out = {k: list(v) for k, v in NETS.items()}
    for w, (code, drv, ch, enc) in enumerate(WHEELS):
        a, b = cfg["motor"][w]
        out[f"{code}_A"] = [esp_ref(a), f"{drv}.{ch}A"]
        out[f"{code}_B"] = [esp_ref(b), f"{drv}.{ch}B"]
        ea, eb = cfg["encoder"][w]
        out[f"ENC_{code}_A"] = [esp_ref(ea), f"{enc}.A"]
        out[f"ENC_{code}_B"] = [esp_ref(eb), f"{enc}.B"]
    return out


def pin_numbers(ref: str, name: str) -> list[int]:
    """All pin numbers of a part with this name (the DevKit has 2-3 GND pins, the pack header 2 VBAT)."""
    nums = [i + 1 for i, n in enumerate(PARTS[ref][2]) if n == name]
    assert nums, f"{ref} has no pin {name}"
    return nums


def check(n: dict, cfg: dict | None = None) -> list[str]:
    """Design rules. Returns a list of problems (empty = pass)."""
    cfg = cfg or read_config()
    bad, seen = [], {}
    for net, nodes in n.items():
        if len(nodes) < 2:
            bad.append(f"net {net} has one pin")
        for node in nodes:
            ref, name = node.split(".", 1)
            if ref not in PARTS or name not in PARTS[ref][2]:
                bad.append(f"{net}: {node} is not a part pin")
                continue
            for num in pin_numbers(ref, name):
                key = (ref, num)
                if key in seen and seen[key] != net:
                    bad.append(f"{node} is on {seen[key]} and {net}")
                seen[key] = net
            if ref in ("J7", "J8") and name in FORBIDDEN:
                bad.append(f"{net} uses forbidden ESP32 pin {name}")
    used_names = {f"{r}.{PARTS[r][2][num - 1]}" for r, num in seen}
    for ref, (_, _, pins, _) in PARTS.items():
        for name in pins:
            node = f"{ref}.{name}"
            if node not in used_names and node not in NO_CONNECT and not (ref in ("J7", "J8")):
                bad.append(f"{node} is not connected and not marked no-connect")
    for gpio in ("GPIO0", "GPIO3"):
        net = next(k for k, v in n.items() if any(x.endswith("." + gpio) for x in v))
        if not net.startswith("XSHUT"):
            bad.append(f"strapping pin {gpio} is on {net}, not an XSHUT line")
    if [esp_ref(p).split(".")[1] for p in cfg["xshut"]] != ["GPIO0", "GPIO3"]:
        bad.append("rover_config.h kTofXshutPins differs from the board (GPIO 0, 3)")
    taken = {}
    for dev, addrs in I2C_ADDRS.items():
        for a in addrs:
            if a in taken:
                bad.append(f"I2C address 0x{a:02X} used by {taken[a]} and {dev}")
            taken[a] = dev
    return bad


# Every device on the one I2C bus and the addresses it answers (D-025 adds the INA219; it must not clash)
I2C_ADDRS = {
    "VL53L0X laser sensors (after start-up)": [0x2A, 0x2B, 0x2C],
    "VL53L5CX floor sensors (Explorer 6, all four behind the hub, one at a time)": [0x29],
    "TCA9548A floor sensor hub (Explorer 6, A0 high)": [0x71],
    "PCA9685 servo board (forklift; and its all-call address)": [0x40, 0x70],
    "INA219 motor-pack monitor (A0 bridged)": [0x41],
    "ADS1115 line pack": [0x48],
    "MPU6050 IMU": [0x68],
}


# ---- current check (IPC-2221 outer layer, 10 C rise) ----
def trace_width_mm(amps: float, oz: float = 1.0, rise_c: float = 10.0) -> float:
    area_mil2 = (amps / (0.048 * rise_c ** 0.44)) ** (1 / 0.725)
    return area_mil2 / (1.378 * oz) * 0.0254


# (path, design current A, label, part limiting it, rating A, rating label)
CURRENTS = [
    ("Motor pack in, fuse, switch, shunt, motor bus", 8.2, "Calculated (CP-1: all 4 motors stalled)",
     "10 A fuse; XT30 15 A; fuse holder; switch", 10.0, "fuse value; switch must be 10 A DC or more (BOM check)"),
    ("Motor current shunt R11 (0.01 ohm, 2 W)", 8.2, "Calculated (all 4 motors stalled: 0.67 W in the shunt)",
     "R11 power rating", 14.1, "Calculated: sqrt(2 W / 0.01 ohm)"),
    ("Control pack in (J20, F4)", 0.57, "Calculated (sim/power_split.py: controllers' peak at the 6.4 V cut-off)",
     "F4 PTC hold current", 1.1, "Supplier-published (Bourns MF-R110)"),
    ("Each MDD3A supply terminal (J3, J4)", 4.1, "Calculated (2 motors stalled)",
     "5.08 mm screw terminal", 15.0, "Assumption (typical listing)"),
    ("Motor leads", 2.1, "Calculated (one motor stalled)", "MDD3A screw terminals, not on this board", 3.0,
     "Supplier-published (MDD3A 3 A continuous)"),
    ("Regulator input (control pack)", 0.4, "Calculated (0.6 A at 5 V, 85 % efficient, 8.4 V in)", "LM2596 module", 3.0,
     "Supplier-published"),
    ("5 V rail through D1", 0.6, "Assumption (ESP32 with Wi-Fi, buzzer, pack logic)", "1N5819", 1.0,
     "Supplier-published (1 A)"),
    ("3.3 V rail (from the DevKit's regulator)", 0.15,
     "Assumption (4 encoders, IMU, 3 laser sensors, line pack sensors)", "DevKitC-1 3.3 V regulator", 0.5,
     "Assumption: leaves room for the ESP32 itself"),
    ("Pack header battery feed", 1.1, "Design (PTC hold current)", "2 header pins in parallel", 2.0,
     "Assumption (1 A per 2.54 mm pin)"),
    ("Servo supply out (F3, J19)", 1.1, "Design (PTC hold current; servo stall about 2.1 A from the battery trips it)",
     "5.08 mm screw terminal", 15.0, "Assumption (typical listing)"),
    ("Encoder or sensor plug, per pin", 0.05, "Assumption", "JST-XH", 3.0, "Supplier-published (JST)"),
    ("Buzzer", 0.03, "Assumption (typical 5 V active buzzer)", "S8050", 0.5, "Supplier-published"),
]


def current_rows():
    rows = []
    for path, amps, lab, part, rating, rlab in CURRENTS:
        rows.append((path, amps, lab, part, rating, rlab, trace_width_mm(amps, 1.0), trace_width_mm(amps, 2.0),
                     amps <= rating))
    return rows


# ---- outputs ----
def kicad_netlist(n: dict) -> str:
    q = lambda s: '"' + str(s).replace('"', "'") + '"'
    out = ['(export (version "E")', '  (design (source "carrier.py") (tool "product/rover/pcb/carrier.py"))',
           "  (components"]
    for ref, (value, fp, _, note) in PARTS.items():
        out.append(f"    (comp (ref {q(ref)}) (value {q(value)}) (footprint {q(fp)})"
                   f" (fields (field (name \"Note\") {q(note)})))")
    out.append("  )")
    out.append("  (nets")
    for code, (net, nodes) in enumerate(sorted(n.items()), start=1):
        parts = []
        for node in nodes:
            ref, name = node.split(".", 1)
            for num in pin_numbers(ref, name):
                parts.append(f"(node (ref {q(ref)}) (pin {q(num)}) (pinfunction {q(name)}))")
        out.append(f"    (net (code {q(code)}) (name {q(net)})")
        out.extend("      " + p for p in parts)
        out.append("    )")
    out.append("  )")
    out.append(")")
    return "\n".join(out) + "\n"


def markdown(n: dict) -> str:
    net_of = {}
    for net, nodes in n.items():
        for node in nodes:
            net_of[node] = net
    L = ["# Carrier PCB rev 1: schematic (CP-P3, D-023)", "",
         "Generated by `product/rover/pcb/carrier.py`; do not edit by hand. Concept, not built or tested.",
         "KiCad netlist: `carrier.net`; layout and fab files: `LAYOUT.md` (CP-P4). The MDD3A pin order and size are",
         "Supplier-published (Cytron datasheet); the DevKitC-1 pin order and connector ratings are Assumptions until",
         "checked against the real parts.", "",
         "## What plugs in where", "",
         "| Ref | Part | Pins (1 to n) | What it is for |", "|---|---|---|---|"]
    for ref, (value, _, pins, note) in PARTS.items():
        if ref in ("J7", "J8"):
            continue
        L.append(f"| {ref} | {value} | {', '.join(pins)} | {note} |")
    L += ["", "J7 / J8: sockets for the ESP32-S3-DevKitC-1, rows 25.4 mm apart (USB ports to the left side). Pins used:", "",
          "| GPIO | Net | Goes to |", "|---|---|---|"]
    rows = []
    for ref in ("J7", "J8"):
        for name in PARTS[ref][2]:
            node = f"{ref}.{name}"
            if name.startswith("GPIO") and node in net_of:
                net = net_of[node]
                others = [x for x in n[net] if x != node]
                rows.append((int(name[4:]), net, ", ".join(others)))
    for g, net, others in sorted(rows):
        L.append(f"| {g} | {net} | {others} |")
    L += ["", "## Power path", "",
          "Two identical packs (2 x 18650 each, own protection board, own switch; D-025):", "",
          "- **Motor pack** -> **J1** -> **F1** 10 A fuse -> **J2** motor switch -> VMOT_SW -> **R11** 0.01 ohm "
          "shunt -> motor bus VMOT -> J3 / J4 (MDD3A supplies), F2 -> pack header VBAT (lift), F3 -> J19 (the "
          "forklift pack's 6 V servo module, D-024). **U3** INA219 (I2C 0x41) reads the shunt (current) and VMOT "
          "(volts); VMOT reads 0 V with the motor switch off.",
          "- **Control pack** -> control switch (rear flange) -> **J20** -> **F4** 1.1 A PTC -> VCTRL -> U2 regulator "
          "(5.2 V) -> D1 -> 5 V rail (ESP32 5 V pin, buzzer, pack header), divider R1 / R2 -> GPIO 1 (control pack "
          "volts). The ESP32 board makes the 3.3 V rail for encoders, sensors, U3 and I2C pull-ups.",
          "- **Ground:** one plane. Each MDD3A joins its signal ground to its motor ground inside the board, so the "
          "grounds meet at the drivers anyway; the layout keeps the paths apart instead: motor return current "
          "stays in the power block (J1, J3, J4), and the control pack enters at the front-left, by the regulator.",
          "",
          "- F1 sizing: all 4 motors stalled draw 8.2 A. If the lift motor and the steering servo also stall at the "
          "same time, the total (up to about 10.4 A at the PTC hold currents) can blow F1: that is its job.",
          "- Motor leads go from each motor straight to the MDD3A screw terminals; motor current never crosses the "
          "board. The 2 motor wires are split from each motor's 6-pin cable; its 4 encoder wires go to J9-J12.",
          "- The MDD3A supply current (VMOT) does cross the board, from J1 through F1, J2 and R11 to J3 / J4: keep that "
          "copper wide and short, with J3 / J4 next to J1 so motor return current stays out of the logic ground.",
          "- MDD3A 5 V outputs (5VO) are not connected.", "",
          "## Laser sensor start-up (3 x VL53L0X, all start at 0x29)", "",
          "1. Firmware holds GPIO 0 and GPIO 3 low (sensors 1 and 2 off). Sensor 3 is always on.",
          "2. Sensor 3 alone answers at 0x29: change it to 0x2A.",
          "3. Release GPIO 0 (set it as an input; R5 pulls XSHUT high): sensor 1 at 0x29, change it to 0x2B.",
          "4. Release GPIO 3: sensor 2 at 0x29, change it to 0x2C. Nothing on this bus stays at 0x29: Explorer 6's four floor "
          "sensors (VL53L5CX) use it behind their hub (0x71), whose channels stay closed until this is done.",
          "",
          "GPIO 0 and 3 are boot pins. They are safe here because R5 / R6 hold them high at power-up (normal boot), "
          "and the firmware only pulls them low or lets them float, never drives them high. R8 / R9 limit the "
          "current to 10 mA if a bug drives GPIO 0 high while the BOOT button is pressed.", "",
          "## Current check", "",
          "Trace widths: IPC-2221 outer layer, 10 C rise (Calculated).", "",
          "| Path | Design current (A) | Label | Limited by | Rating (A) | Rating label | Width 1 oz (mm) | "
          "Width 2 oz (mm) | OK |", "|---|---:|---|---|---:|---|---:|---:|---|"]
    for path, amps, lab, part, rating, rlab, w1, w2, ok in current_rows():
        L.append(f"| {path} | {amps:g} | {lab} | {part} | {rating:g} | {rlab} | {w1:.2f} | {w2:.2f} | "
                 f"{'yes' if ok else 'NO'} |")
    L += ["", "Battery bus copper: about 6 mm on 1 oz, or order 2 oz copper and use 3 mm, or a pour on both layers.",
          "", "## Nets", "", "| Net | Pins |", "|---|---|"]
    for net in sorted(n):
        L.append(f"| {net} | {', '.join(n[net])} |")
    L += ["", f"No-connect: {', '.join(sorted(NO_CONNECT))}; DevKit pins not listed above are unused.", ""]
    return "\n".join(L)


def main():
    n = nets()
    problems = check(n)
    if problems:
        raise SystemExit("carrier.py rule check failed:\n  " + "\n  ".join(problems))
    bad = [r[0] for r in current_rows() if not r[-1]]
    if bad:
        raise SystemExit(f"current over rating: {bad}")
    NET_FILE.write_text(kicad_netlist(n), encoding="utf-8", newline="\n")
    DOC_FILE.write_text(markdown(n), encoding="utf-8", newline="\n")
    print(f"{len(PARTS)} parts, {len(n)} nets, rules pass; wrote {NET_FILE.name}, {DOC_FILE.name}")


if __name__ == "__main__":
    main()
