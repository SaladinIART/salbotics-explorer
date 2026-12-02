"""Rover 2A drive board schematic as a scripted netlist (CP-R5, D-027; rev 2 changes D-041). Source of truth for its
connections.

    python product/rover/pcb/drive.py          # check the rules (ERC), write drive.net and DRIVE.md
The GPIO map comes from `product/rover/drive_board.json` (CP-R4), so the board and the firmware's pin map cannot drift
apart. `drive_layout.py` places and routes the board from this file with KiCad 10 and Freerouting.

Built as the owner chose at CP-R5 (2026-11-16): the bare RP2040 chip, its flash, crystal and 3.3 V regulator, the
PCA9685, INA219 and TCA9548A are small SMT parts that JLCPCB solders; the connectors, fuse holder, big capacitors and
buttons are through-hole, soldered by hand. A Raspberry Pi Pico would not do: it brings out 26 of the 30 GPIO
(23, 24, 25 and 29 are used on the Pico itself) and this board needs all 30.
D-041 (CP-V2a, 2026-12-02): the right knee gets its own MDD3A channel (MDD3A 4 M2 from PCA9685 LED6 / LED7), the two
knee pots are read on GPIO 28 / 29 (ADC2 / ADC3), the heartbeat LED moves to PCA9685 LED8, and the knee home switch
goes (its plug J22 stays unconnected until CP-V2b takes it out of the CAD and harness). The rev 1 layout and fab pack
(`drive_layout.py`, `fab_drive/`) are superseded: re-routed once the hardware hold (D-040) lifts.
Chip pin names and numbers are KiCad 10's symbol library (Supplier-published: each maker's datasheet);
`base_station/tests/test_drive_pcb.py` re-reads that library when KiCad is installed.
"""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
BOARD_JSON = ROOT / "product" / "rover" / "drive_board.json"
NET_FILE = HERE / "drive.net"
DOC_FILE = HERE / "DRIVE.md"

R0603, C0603, C0805 = ("Resistor_SMD:R_0603_1608Metric", "Capacitor_SMD:C_0603_1608Metric",
                       "Capacitor_SMD:C_0805_2012Metric")
JST = "Connector_JST:JST_XH_B{n}B-XH-A_1x0{n}_P2.50mm_Vertical"
TERM = "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal"

# RP2040 (QFN-56), pins 1-57 (57 = the exposed pad). KiCad: MCU_RaspberryPi:RP2040.
RP2040 = (["IOVDD"] + [f"GPIO{i}" for i in range(8)] + ["IOVDD"] + [f"GPIO{i}" for i in range(8, 16)]
          + ["TESTEN", "XIN", "XOUT", "IOVDD", "DVDD", "SWCLK", "SWDIO", "RUN"]
          + [f"GPIO{i}" for i in range(16, 22)] + ["IOVDD"] + [f"GPIO{i}" for i in range(22, 30)]
          + ["IOVDD", "ADC_AVDD", "VREG_VIN", "VREG_VOUT", "USB_DM", "USB_DP", "USB_VDD", "IOVDD", "DVDD",
             "QSPI_SD3", "QSPI_SCLK", "QSPI_SD0", "QSPI_SD2", "QSPI_SD1", "QSPI_SS", "GND"])
W25Q16 = ["CS", "IO1", "IO2", "GND", "IO0", "CLK", "IO3", "VCC"]                  # Memory_Flash:W25Q16JVSS
AP2112 = ["VIN", "GND", "EN", "NC", "VOUT"]                                       # Regulator_Linear:AP2112K-3.3
PCA9685 = (["A0", "A1", "A2", "A3", "A4"] + [f"LED{i}" for i in range(8)] + ["VSS"]
           + [f"LED{i}" for i in range(8, 16)] + ["OE", "A5", "EXTCLK", "SCL", "SDA", "VDD"])  # Driver_LED:PCA9685PW
INA219 = ["IN+", "IN-", "GND", "VS", "SCL", "SDA", "A0", "A1"]                    # Sensor_Energy:INA219AxDCN
TCA9548 = (["A0", "A1", "RESET"] + [f"S{d}{i}" for i in range(4) for d in "DC"] + ["GND"]
           + [f"S{d}{i}" for i in range(4, 8) for d in "DC"] + ["A2", "SCL", "SDA", "VCC"])  # TCA9548APWR
# ERC pin types (KiCad symbol library): pins that need a supply, and pins that make one
POWER_IN = {"U1": {"IOVDD", "DVDD", "ADC_AVDD", "VREG_VIN", "USB_VDD", "GND"}, "U2": {"VCC", "GND"},
            "U3": {"VIN", "GND"}, "U4": {"VDD", "VSS"}, "U5": {"VS", "GND"}, "U6": {"VCC", "GND"}}
POWER_OUT = {"U1": {"VREG_VOUT"}, "U3": {"VOUT"}}
OUTPUTS = {"U1": {"XOUT", "QSPI_SCLK", "QSPI_SS"}, "U4": {f"LED{i}" for i in range(16)},
           "U6": {f"SC{i}" for i in range(8)}}

MDD3A = ["M1A", "M1B", "5VO", "GND", "M2A", "M2B"]     # Supplier-published (Cytron MDD3A datasheet, as carrier.py)
WHEEL = ["rear-left", "middle-left", "front-left", "rear-right", "middle-right", "front-right"]
SUPPLIES = {"GND", "+3V3", "+1V1", "+5V", "+6V", "VMOT"}
# A supply is made by a power_out pin or comes in on one of these connector pins
SUPPLY_SOURCES = {"+5V": ["D1.K", "D2.K"], "+6V": ["J27.6V"], "VMOT": ["R1.2"], "GND": ["J1.BAT-"]}


def load_board(path: Path = BOARD_JSON) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def gpio_of(board: dict) -> dict:
    """kind -> gpio; per motor its encoder A / B and PWM A / B (A = the lower GPIO); per knee its pot's ADC pin."""
    g = {"enc": {}, "pwm": {}, "adc": {}}
    for p in board["pins"]:
        if p["kind"] in ("encoder", "pwm"):
            g["enc" if p["kind"] == "encoder" else "pwm"].setdefault(p["motor"], []).append(p["gpio"])
        elif p["kind"] == "adc":
            g["adc"][p["knee"]] = p["gpio"]
        else:
            g[p["kind"]] = p["gpio"]
    for k in ("enc", "pwm"):
        g[k] = {m: sorted(v) for m, v in g[k].items()}
    return g


def parts() -> dict:
    """ref: (value, footprint, pin names in pad-number order, note)."""
    P = {
        "U1": ("RP2040", "Package_DFN_QFN:QFN-56-1EP_7x7mm_P0.4mm_EP3.2x3.2mm_ThermalVias", RP2040,
               "Drive board MCU: 6 encoders (PIO), 12 PWM, UART to the brain, I2C, 2 knee pots (ADC)"),
        "U2": ("W25Q16JVSSIQ", "Package_SO:SOIC-8_5.3x5.3mm_P1.27mm", W25Q16, "2 MB QSPI flash (program)"),
        "Y1": ("12 MHz crystal, 3225, CL 10 pF", "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm", ["X1", "GND", "X2", "GND"],
               "RP2040 clock (Raspberry Pi's minimal design: ABM8-272-T3 or equal)"),
        "U3": ("AP2112K-3.3", "Package_TO_SOT_SMD:SOT-23-5", AP2112, "3.3 V, 600 mA LDO from the brain's 5 V"),
        "U4": ("PCA9685PW", "Package_SO:TSSOP-28_4.4x9.7mm_P0.65mm", PCA9685,
               "16-channel PWM at I2C 0x40: 4 steering servos (50 Hz), knee motors on/off (left ch 4-5, right ch 6-7), heartbeat LED (ch 8)"),
        "U5": ("INA219AIDCNR", "Package_TO_SOT_SMD:SOT-23-8", INA219,
               "Motor pack volts and current over I2C (A0 to VS: address 0x41), reads shunt R1"),
        "U6": ("TCA9548APWR", "Package_SO:TSSOP-24_4.4x7.8mm_P0.65mm", TCA9548,
               "I2C mux at 0x71 (A0 high: the PCA9685 answers its all-call address 0x70 after reset)"),
        "J1": ("XT60PW-M", "Connector_AMASS:AMASS_XT60PW-M_1x02_P7.20mm_Horizontal", ["BAT-", "BAT+"],
               "Motor pack in (3S2P, 9.0-12.6 V); its 20 A DC switch is in the battery lead (pad 2 is +)"),
        "F1": ("20 A ATO blade fuse", "Fuse:FuseHolder_Blade_ATO_Littelfuse_FLR_178.6165", ["1", "2"],
               "Main fuse: the 3S2P pack's 20 A limit (2 cells x 10 A)"),
        "R1": ("0.002 ohm 2512, 2 W, 1 %", "Resistor_SMD:R_2512_6332Metric", ["1", "2"],
               "Motor current shunt: every amp of the motor pack passes through it (0.65 W at 18 A)"),
        "C1": ("470 uF 25 V", "Capacitor_THT:CP_Radial_D10.0mm_P5.00mm", ["+", "-"], "Motor bus bulk, left drivers"),
        "C2": ("470 uF 25 V", "Capacitor_THT:CP_Radial_D10.0mm_P5.00mm", ["+", "-"], "Motor bus bulk, right drivers"),
        "C3": ("470 uF 16 V", "Capacitor_THT:CP_Radial_D8.0mm_P3.50mm", ["+", "-"], "6 V servo bus bulk"),
        "F2": ("PTC 3 A hold (Bourns MF-RHT300 or equal)", "Fuse:Fuse_Bourns_MF-RHT300", ["1", "2"],
               "Servo BEC feed: 30 W of servos at the pack's 9 V low"),
        "J27": ("Screw terminal 2P 5.08", TERM, ["6V", "GND"], "6 V 5 A BEC output in (servo supply)"),
        "J28": ("Screw terminal 2P 5.08", TERM, ["VOUT", "GND"], "Fused motor pack out to the 6 V BEC input"),
        "J16": ("USB micro-B", "Connector_USB:USB_Micro-B_Molex-105017-0001", ["VBUS", "D-", "D+", "ID", "GND"],
                "Flashing (UF2 drag and drop) and bench power; not used on the robot"),
        "D1": ("SS14", "Diode_SMD:D_SMA", ["K", "A"], "Brain's 5 V in: USB and the brain cannot feed each other"),
        "D2": ("SS14", "Diode_SMD:D_SMA", ["K", "A"], "USB 5 V in"),
        "D3": ("LED green 0603", "LED_SMD:LED_0603_1608Metric", ["K", "A"], "Heartbeat (PCA9685 LED8)"),
        "SW1": ("Tact switch 6 mm", "Button_Switch_THT:SW_PUSH_6mm", ["1", "2"], "BOOTSEL: hold at reset for USB flashing"),
        "SW2": ("Tact switch 6 mm", "Button_Switch_THT:SW_PUSH_6mm", ["1", "2"], "RESET (RUN to ground)"),
        "J17": ("Pin header 1x3 2.54", "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical",
                ["SWCLK", "GND", "SWDIO"], "SWD debug (Raspberry Pi Debug Probe)"),
        "J18": ("JST-XH 6P", JST.format(n=6), ["5V", "GND", "B_TX", "B_RX", "SP1", "SP2"],
                "Link to the brain: its 5 V and ground, its TX into GPIO 1, GPIO 0 out to its RX, 2 spare"),
        "J22": ("JST-XH 2P", JST.format(n=2), ["SW", "GND"],
                "Old knee home switch plug: not connected (D-041; CP-V2b removes it with the switch)"),
        "J29": ("JST-XH 3P", JST.format(n=3), ["3V3", "WIPER", "GND"], "Left knee pot (L16 -P: POT +, wiper, POT -)"),
        "J30": ("JST-XH 3P", JST.format(n=3), ["3V3", "WIPER", "GND"], "Right knee pot (L16 -P: POT +, wiper, POT -)"),
        "C4": ("10 uF 16 V X5R", C0805, ["1", "2"], "LDO in"), "C5": ("10 uF 10 V X5R", C0805, ["1", "2"], "LDO out"),
        "C6": ("15 pF C0G", C0603, ["1", "2"], "Crystal load"), "C7": ("15 pF C0G", C0603, ["1", "2"], "Crystal load"),
        "R2": ("27R", R0603, ["1", "2"], "USB D- series"), "R3": ("27R", R0603, ["1", "2"], "USB D+ series"),
        "R4": ("1k", R0603, ["1", "2"], "Crystal drive limit (XOUT)"),
        "R5": ("1k", R0603, ["1", "2"], "BOOTSEL: pulls QSPI_SS low through the button"),
        "R6": ("1k", R0603, ["1", "2"], "Heartbeat LED (PCA9685 output, 3.3 V push-pull)"),
        "R7": ("4.7k", R0603, ["1", "2"], "Main I2C SDA pull-up"), "R8": ("4.7k", R0603, ["1", "2"], "Main I2C SCL pull-up"),
        "R9": ("100R", R0603, ["1", "2"], "Left knee pot supply: limits the current if its wire is shorted"),
        "R10": ("10k", R0603, ["1", "2"], "Left knee pot wiper series: limits the current into GPIO 28 if the wiper touches a motor wire in the shared L16 lead"),
        "R14": ("100R", R0603, ["1", "2"], "Right knee pot supply"),
        "R15": ("10k", R0603, ["1", "2"], "Right knee pot wiper series (GPIO 29)"),
        "R12": ("10k", R0603, ["1", "2"], "RUN pull-up"), "R13": ("10k", R0603, ["1", "2"], "Mux RESET pull-up"),
        "C26": ("100 nF", C0603, ["1", "2"], "Left knee pot filter (1 ms with R10)"),
        "C27": ("100 nF", C0603, ["1", "2"], "Right knee pot filter (1 ms with R15)"),
        "C18": ("1 uF", C0603, ["1", "2"], "VREG_VIN"), "C19": ("1 uF", C0603, ["1", "2"], "VREG_VOUT (1.1 V core)"),
    }
    for i, what in enumerate(["IOVDD pin 1", "IOVDD pin 10", "IOVDD pin 22", "IOVDD pin 33", "IOVDD pin 42",
                              "IOVDD pin 49"]):
        P[f"C{10 + i}"] = ("100 nF", C0603, ["1", "2"], what)
    P["C16"] = ("100 nF", C0603, ["1", "2"], "USB_VDD")
    P["C17"] = ("100 nF", C0603, ["1", "2"], "ADC_AVDD")
    P["C20"] = ("100 nF", C0603, ["1", "2"], "DVDD pin 23")
    P["C21"] = ("100 nF", C0603, ["1", "2"], "DVDD pin 50")
    for ref, what in (("C22", "flash"), ("C23", "PCA9685"), ("C24", "INA219"), ("C25", "mux")):
        P[ref] = ("100 nF", C0603, ["1", "2"], f"{what} supply")
    for k in range(4):                                  # MDD3A boards: supply terminal and signal cable each
        use = ("left knee (M1) and right knee (M2)" if k == 3 else
               f"{WHEEL[2 * k]} (M1) and {WHEEL[2 * k + 1]} (M2)")
        P[f"J{2 + k}"] = ("Screw terminal 2P 5.08", TERM, ["VB-", "VB+"], f"MDD3A {k + 1} supply: {use}")
        P[f"J{6 + k}"] = ("JST-XH 6P", JST.format(n=6), MDD3A, f"Cable to MDD3A {k + 1} input pins: {use}")
    for m in range(6):
        P[f"J{10 + m}"] = ("JST-XH 4P", JST.format(n=4), ["GND", "5V", "A", "B"],
                           f"Encoder {WHEEL[m]} (Pololu 37D: Vcc 3.5-20 V, 10 mA; A / B swing 0 V to Vcc)")
        for c, ch in enumerate("AB"):
            P[f"R{40 + 2 * m + c}"] = ("10k", R0603, ["1", "2"], f"Encoder {WHEEL[m]} {ch} divider top")
            P[f"R{60 + 2 * m + c}"] = ("15k", R0603, ["1", "2"], f"Encoder {WHEEL[m]} {ch} divider bottom")
        for c, ch in enumerate("AB"):
            P[f"R{20 + 2 * m + c}"] = ("10k", R0603, ["1", "2"], f"PWM {ch} {WHEEL[m]} pull-down (braked at reset)")
    P["R32"] = ("10k", R0603, ["1", "2"], "Left knee A pull-down")
    P["R33"] = ("10k", R0603, ["1", "2"], "Left knee B pull-down")
    P["R34"] = ("10k", R0603, ["1", "2"], "Right knee A pull-down")
    P["R35"] = ("10k", R0603, ["1", "2"], "Right knee B pull-down")
    for s in range(3):
        P[f"J{19 + s}"] = ("JST-XH 4P", JST.format(n=4), ["GND", "3V3", "SDA", "SCL"],
                           f"AS5600 angle sensor on mux channel {s}: " + ["differential bar", "left bogie",
                                                                           "right bogie"][s])
        P[f"R{90 + 2 * s}"] = ("4.7k", R0603, ["1", "2"], f"Mux channel {s} SDA pull-up")
        P[f"R{91 + 2 * s}"] = ("4.7k", R0603, ["1", "2"], f"Mux channel {s} SCL pull-up")
    for s in range(4):
        P[f"J{23 + s}"] = ("Pin header 1x3 2.54", "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical",
                           ["SIG", "V+", "GND"], f"Steering servo {['rear-left', 'front-left', 'rear-right', 'front-right'][s]}"
                           " (MG996R; signal, 6 V, ground)")
        P[f"R{80 + s}"] = ("220R", R0603, ["1", "2"], f"Servo {s} signal series")
    return P


PARTS = parts()
NO_CONNECT = ({"U3.NC", "J16.ID", "J18.SP1", "J18.SP2", "J22.SW"}
              | {f"U4.LED{i}" for i in range(9, 16)} | {f"U6.S{d}{i}" for i in range(3, 8) for d in "DC"}
              | {f"J{6 + k}.5VO" for k in range(4)})


def nets(board: dict | None = None) -> dict:
    board = board or load_board()
    g = gpio_of(board)
    U = lambda gpio: f"U1.GPIO{gpio}"
    gnd = ["J1.BAT-", "U1.GND", "U1.TESTEN", "U2.GND", "U3.GND", "U4.VSS", "U4.OE", "U4.EXTCLK", "U5.GND",
           "U5.A1", "U6.GND", "U6.A1", "U6.A2", "Y1.GND", "C1.-", "C2.-", "C3.-", "J27.GND", "J28.GND", "J16.GND",
           "SW1.2", "SW2.2", "J17.GND", "J18.GND", "J22.GND", "D3.K", "J29.GND", "J30.GND"]
    gnd += [f"U4.A{i}" for i in range(6)] + [f"J{2 + k}.VB-" for k in range(4)] + [f"J{6 + k}.GND" for k in range(4)]
    gnd += [f"J{10 + m}.GND" for m in range(6)] + [f"J{19 + s}.GND" for s in range(3)]
    gnd += [f"J{23 + s}.GND" for s in range(4)] + ["R32.2", "R33.2", "R34.2", "R35.2"]
    gnd += [f"R{20 + i}.2" for i in range(12)] + [f"R{60 + i}.2" for i in range(12)]
    gnd += [f"C{i}.2" for i in (4, 5, 6, 7, 26, 27)] + [f"C{i}.2" for i in range(10, 26)]
    v33 = ["U3.VOUT", "C5.1", "U1.ADC_AVDD", "U1.VREG_VIN", "U1.USB_VDD", "U1.IOVDD", "U2.VCC", "U4.VDD", "U5.VS",
           "U5.A0", "U6.VCC", "U6.A0", "R7.1", "R8.1", "R9.1", "R14.1", "R12.1", "R13.1"]
    v33 += [f"C{i}.1" for i in list(range(10, 19)) + [22, 23, 24, 25]] + [f"J{19 + s}.3V3" for s in range(3)]
    v33 += [f"R{90 + i}.1" for i in range(6)]
    n = {
        "GND": gnd, "+3V3": v33,
        "+1V1": ["U1.VREG_VOUT", "U1.DVDD", "C19.1", "C20.1", "C21.1"],
        "+5V": ["D1.K", "D2.K", "U3.VIN", "U3.EN", "C4.1"] + [f"J{10 + m}.5V" for m in range(6)],
        "5V_LINK": ["J18.5V", "D1.A"], "VBUS": ["J16.VBUS", "D2.A"],
        # motor pack: plug -> fuse -> shunt -> motor bus (drivers, bulk capacitors, the servo BEC feed)
        "BAT_IN": ["J1.BAT+", "F1.1"], "VBAT_F": ["F1.2", "R1.1", "U5.IN+"],
        "VMOT": ["R1.2", "U5.IN-", "C1.+", "C2.+", "F2.1"] + [f"J{2 + k}.VB+" for k in range(4)],
        "BEC_IN": ["F2.2", "J28.VOUT"], "+6V": ["J27.6V", "C3.+"] + [f"J{23 + s}.V+" for s in range(4)],
        "XIN": ["U1.XIN", "Y1.X1", "C6.1"], "XOUT": ["U1.XOUT", "R4.1"], "XTAL2": ["R4.2", "Y1.X2", "C7.1"],
        "USB_DM_C": ["J16.D-", "R2.1"], "USB_DM": ["R2.2", "U1.USB_DM"],
        "USB_DP_C": ["J16.D+", "R3.1"], "USB_DP": ["R3.2", "U1.USB_DP"],
        "QSPI_SS": ["U1.QSPI_SS", "U2.CS", "R5.1"], "BOOT_BTN": ["R5.2", "SW1.1"],
        "QSPI_SCLK": ["U1.QSPI_SCLK", "U2.CLK"], "QSPI_SD0": ["U1.QSPI_SD0", "U2.IO0"],
        "QSPI_SD1": ["U1.QSPI_SD1", "U2.IO1"], "QSPI_SD2": ["U1.QSPI_SD2", "U2.IO2"],
        "QSPI_SD3": ["U1.QSPI_SD3", "U2.IO3"],
        "RUN": ["U1.RUN", "R12.2", "SW2.1"], "SWCLK": ["U1.SWCLK", "J17.SWCLK"], "SWDIO": ["U1.SWDIO", "J17.SWDIO"],
        "LINK_TX": [U(g["uart0_tx"]), "J18.B_RX"], "LINK_RX": [U(g["uart0_rx"]), "J18.B_TX"],
        "SDA": [U(g["i2c1_sda"]), "R7.2", "U4.SDA", "U5.SDA", "U6.SDA"],
        "SCL": [U(g["i2c1_scl"]), "R8.2", "U4.SCL", "U5.SCL", "U6.SCL"],
        "MUX_RST": ["U6.RESET", "R13.2"],
        # knee pots (D-041): 3.3 V through 100R, wiper through 10k into a 100 nF at the ADC pin (ratiometric to ADC_AVDD)
        "KNEE_POT_L_V": ["R9.2", "J29.3V3"], "KNEE_POT_L_IN": ["J29.WIPER", "R10.1"],
        "KNEE_POT_L": [U(g["adc"][0]), "R10.2", "C26.1"],
        "KNEE_POT_R_V": ["R14.2", "J30.3V3"], "KNEE_POT_R_IN": ["J30.WIPER", "R15.1"],
        "KNEE_POT_R": [U(g["adc"][1]), "R15.2", "C27.1"],
        "LED_DRV": ["U4.LED8", "R6.1"], "LED_A": ["R6.2", "D3.A"],
        "KNEE_L_A": ["U4.LED4", "J9.M1A", "R32.1"], "KNEE_L_B": ["U4.LED5", "J9.M1B", "R33.1"],
        "KNEE_R_A": ["U4.LED6", "J9.M2A", "R34.1"], "KNEE_R_B": ["U4.LED7", "J9.M2B", "R35.1"],
    }
    for m in range(6):
        drv, ch = 6 + m // 2, "M1" if m % 2 == 0 else "M2"
        for c, chan in enumerate("AB"):
            n[f"ENC{m}_{chan}_5V"] = [f"J{10 + m}.{chan}", f"R{40 + 2 * m + c}.1"]
            n[f"ENC{m}_{chan}"] = [f"R{40 + 2 * m + c}.2", f"R{60 + 2 * m + c}.1", U(g["enc"][m][c])]
            n[f"PWM{m}_{chan}"] = [U(g["pwm"][m][c]), f"J{drv}.{ch}{chan}", f"R{20 + 2 * m + c}.1"]
    for s in range(3):
        n[f"MUX{s}_SDA"] = [f"U6.SD{s}", f"R{90 + 2 * s}.2", f"J{19 + s}.SDA"]
        n[f"MUX{s}_SCL"] = [f"U6.SC{s}", f"R{91 + 2 * s}.2", f"J{19 + s}.SCL"]
    for s in range(4):
        n[f"SRV{s}_PWM"] = [f"U4.LED{s}", f"R{80 + s}.1"]
        n[f"SRV{s}"] = [f"R{80 + s}.2", f"J{23 + s}.SIG"]
    return n


def pin_numbers(ref: str, name: str) -> list[int]:
    nums = [i + 1 for i, nm in enumerate(PARTS[ref][2]) if nm == name]
    assert nums, f"{ref} has no pin {name}"
    return nums


def check(n: dict) -> list[str]:
    """ERC and design rules. Returns problems (empty = pass)."""
    bad, seen = [], {}
    for net, nodes in n.items():
        if len(nodes) < 2:
            bad.append(f"net {net} has one pin")
        outs = []
        for node in nodes:
            ref, name = node.split(".", 1)
            if ref not in PARTS or name not in PARTS[ref][2]:
                bad.append(f"{net}: {node} is not a part pin")
                continue
            for num in pin_numbers(ref, name):
                if (ref, num) in seen and seen[(ref, num)] != net:
                    bad.append(f"{node} is on {seen[(ref, num)]} and {net}")
                seen[(ref, num)] = net
            if name in POWER_IN.get(ref, ()) and net not in SUPPLIES:
                bad.append(f"ERC: power input {node} is on {net}, not a supply")
            if name in OUTPUTS.get(ref, ()) or name in POWER_OUT.get(ref, ()):
                outs.append(node)
        if len(outs) > 1:
            bad.append(f"ERC: {net} is driven by {outs}")
    for ref, (_, _, pins, _) in PARTS.items():
        for num, name in enumerate(pins, start=1):
            if (ref, num) not in seen and f"{ref}.{name}" not in NO_CONNECT:
                bad.append(f"ERC: {ref}.{name} (pin {num}) is not connected and not marked no-connect")
            if (ref, num) in seen and f"{ref}.{name}" in NO_CONNECT:
                bad.append(f"ERC: {ref}.{name} is marked no-connect but is on {seen[(ref, num)]}")
    for net in SUPPLIES:                                   # every supply has a source
        src = [x for x in n.get(net, []) if x.split(".")[1] in POWER_OUT.get(x.split(".")[0], ())]
        src += [x for x in SUPPLY_SOURCES.get(net, []) if x in n.get(net, [])]
        if not src:
            bad.append(f"ERC: supply {net} has no source")
    return bad


def i2c_map(board: dict | None = None) -> dict:
    """Address -> device on the main bus, as wired here (A pins), for the test against drive_board.json."""
    n = nets(board)
    ina = 0x40 + (1 if "U5.A0" in n["+3V3"] else 0) + (4 if "U5.A1" in n["+3V3"] else 0)
    pca = 0x40 + sum(1 << i for i in range(6) if f"U4.A{i}" in n["+3V3"])
    mux = 0x70 + sum(1 << i for i in range(3) if f"U6.A{i}" in n["+3V3"])
    return {pca: "PCA9685", ina: "INA219", mux: "TCA9548A", 0x70: "PCA9685 all-call (after reset)"} \
        if mux != 0x70 else {pca: "PCA9685", ina: "INA219", mux: "TCA9548A and PCA9685 all-call: CLASH"}


# ---- current check (IPC-2221 outer layer); the board's motor copper is 1 oz on both outer layers ----
def trace_width_mm(amps: float, oz: float = 1.0, rise_c: float = 10.0) -> float:
    area_mil2 = (amps / (0.048 * rise_c ** 0.44)) ** (1 / 0.725)
    return area_mil2 / (1.378 * oz) * 0.0254


MOTOR_LIMIT_A = 3.0          # Design (CP-R4 limit_volts: the MDD3A's continuous rating)
KNEE_A = 1.0                 # Assumption: one L16 12 V at stall (as e6_harness knee_stall_a; measure at bench stage 4)
# (path, design current A, label, part limiting it, rating A, rating label)
CURRENTS = [
    ("Motor pack in: XT60, fuse, shunt", 6 * MOTOR_LIMIT_A, "Calculated (all 6 wheels held at the 3 A limit)",
     "F1 20 A fuse; XT60 30 A", 20.0, "fuse value; the pack's 2P limit (Assumption: 10 A cells)"),
    ("Shunt R1 (0.002 ohm, 2 W)", 6 * MOTOR_LIMIT_A, "Calculated (0.65 W in the shunt at 18 A)",
     "R1 power rating", 31.6, "Calculated: sqrt(2 W / 0.002 ohm)"),
    ("Each wheel MDD3A supply terminal (J2-J4)", 2 * MOTOR_LIMIT_A, "Calculated (2 wheels at the limit)",
     "5.08 mm screw terminal", 15.0, "Assumption (typical listing)"),
    ("Knee MDD3A supply terminal (J5)", 2 * KNEE_A, "Assumption (both knees at stall)", "5.08 mm screw terminal", 15.0,
     "Assumption (typical listing)"),
    ("Servo BEC feed (F2, J28)", 3.0, "Design (PTC hold current)", "F2 PTC hold", 3.0,
     "Supplier-published (Bourns MF-R300)"),
    ("6 V servo bus (J27 to the 4 headers)", 5.0, "Design (the BEC's 5 A rating)", "BEC output", 5.0,
     "Assumption (6 V 5 A BEC)"),
    ("One servo header V+ pin", 2.5, "Assumption (MG996R stall at 6 V)", "2.54 mm header pin", 3.0,
     "Assumption (typical)"),
    ("Brain's 5 V over the link", 0.15, "Calculated (6 encoders x 10 mA + RP2040, sensors and chips about 90 mA)",
     "D1 SS14", 1.0, "Supplier-published (1 A)"),
    ("3.3 V rail", 0.1, "Assumption (RP2040 40 mA, 3 AS5600 x 6.5 mA, chips)", "AP2112K", 0.6,
     "Supplier-published (600 mA)"),
]


def current_rows():
    return [(p, a, lab, part, r, rl, trace_width_mm(a / 2, 1.0), a <= r) for p, a, lab, part, r, rl in CURRENTS]


# ---- outputs ----
def kicad_netlist(n: dict) -> str:
    q = lambda s: '"' + str(s).replace('"', "'") + '"'
    out = ['(export (version "E")', '  (design (source "drive.py") (tool "product/rover/pcb/drive.py"))',
           "  (components"]
    for ref, (value, fp, _, note) in PARTS.items():
        out.append(f"    (comp (ref {q(ref)}) (value {q(value)}) (footprint {q(fp)})"
                   f" (fields (field (name \"Note\") {q(note)})))")
    out += ["  )", "  (nets"]
    for code, (net, nodes) in enumerate(sorted(n.items()), start=1):
        out.append(f"    (net (code {q(code)}) (name {q(net)})")
        for node in nodes:
            ref, name = node.split(".", 1)
            for num in pin_numbers(ref, name):
                out.append(f"      (node (ref {q(ref)}) (pin {q(num)}) (pinfunction {q(name)}))")
        out.append("    )")
    out += ["  )", ")"]
    return "\n".join(out) + "\n"


def markdown(n: dict, board: dict | None = None) -> str:
    board = board or load_board()
    g = gpio_of(board)
    L = ["# Rover 2A drive board: schematic (CP-R5, D-027; rev 2 changes D-041)", "",
         "Generated by `product/rover/pcb/drive.py`; do not edit by hand. Concept, not built or tested. Pin map: "
         "`../drive_board.json` (CP-R4); layout and fab pack: `DRIVE_LAYOUT.md`.", "",
         "**Rev 2 schematic (D-041, CP-V2a):** right knee on its own channel, knee pots read, heartbeat on the PCA9685, "
         "no home switch. The layout and fab pack in `DRIVE_LAYOUT.md` and `fab_drive/` are still rev 1: superseded, do "
         "not order; re-routed once the hardware hold (D-040) lifts.", "",
         "Built from the bare RP2040 (owner, 2026-11-16): a Pico brings out only 26 of the 30 GPIO this board uses. "
         "JLCPCB solders the SMT parts (the RP2040 and its flash, crystal and regulator, the PCA9685, INA219, "
         "TCA9548A and the small resistors and capacitors); the connectors, fuse holder, big capacitors and buttons are "
         "through-hole, soldered by hand.", "",
         "## What plugs in where", "", "| Ref | Part | Pins (1 to n) | What it is for |", "|---|---|---|---|"]
    for ref, (value, _, pins, note) in PARTS.items():
        if ref.startswith("J") or ref in ("F1", "F2", "SW1", "SW2"):
            L.append(f"| {ref} | {value} | {', '.join(pins)} | {note} |")
    L += ["", "## RP2040 GPIO", "", "| GPIO | Net | Goes to |", "|---|---|---|"]
    rows = []
    for net, nodes in n.items():
        for node in nodes:
            if node.startswith("U1.GPIO"):
                rows.append((int(node[7:]), net, ", ".join(x for x in nodes if x != node)))
    for gp, net, others in sorted(rows):
        L.append(f"| {gp} | {net} | {others} |")
    L += ["", "## How it works", "",
          "- **Motor pack:** J1 (XT60) -> F1 20 A fuse -> R1 0.002 ohm shunt -> motor bus VMOT -> the four MDD3A "
          "supply terminals J2-J5, the bulk capacitors C1 / C2 and F2 (3 A PTC) -> J28 -> the 6 V 5 A BEC -> J27 -> "
          "the servo bus. U5 (INA219, 0x41) reads R1 for current and VMOT for volts. The pack's own switch (20 A DC) "
          "sits in the battery lead.",
          "- **Logic:** the brain's 5 V (its control pack, D-025) comes in on the link plug J18 through D1; USB comes "
          "in through D2, so either can run the board on the bench and neither feeds the other. U3 makes 3.3 V. "
          "The board and the brain stay alive with the motor pack off or flat.",
          "- **Ground:** the link's ground is the only tie between the two packs (the star point is this board).",
          f"- **Encoders:** Pololu's encoder needs 3.5-20 V (Supplier-published, Pololu 4754), so it runs on 5 V and "
          "its A / B outputs (0 V to Vcc) come down through 10k / 15k dividers: 3.15 V at 5.25 V, 2.85 V at 4.75 V "
          "(RP2040 high above 2.0 V, abs. max 3.8 V).",
          f"- **Motor drivers:** each wheel's two PWM lines (GPIO {', '.join(f'{a}/{b}' for a, b in g['pwm'].values())}) "
          "go to an MDD3A input cable (J6-J8) and have 10k pull-downs, so the MDD3A inputs sit low (braked) until the "
          "firmware runs. The MDD3A boards mount on the body (CP-R6); their motor leads go to their own screw terminals, "
          "so motor current does not cross this board, only their supply does.",
          "- **Servos, knees and heartbeat:** U4 (PCA9685, 0x40) makes the 4 steering servo pulses (220 ohm series, "
          "J23-J26), drives the knees' MDD3A (J9) on / off: left on M1 from LED4 / LED5, right on M2 from LED6 / LED7 "
          "(10k pull-downs, so both stop at reset), and blinks the heartbeat LED on LED8. Its outputs are low after reset. "
          "A stuck I2C bus also stops the heartbeat: the brain still sees the fault over the link.",
          f"- **Knee pots (L16 -P):** each pot gets 3.3 V through 100 ohm (J29 left, J30 right); the wiper comes back "
          f"through 10k into 100 nF at GPIO {g['adc'][0]} / {g['adc'][1]} (ADC2 / ADC3, 1 ms filter). The reading is a "
          "fraction of the same 3.3 V, so the supply's tolerance cancels. The resistors limit the current if a pot wire "
          "touches a motor wire in the actuator's shared lead. Calibration (CP-V4) records each pot's ends; a reading "
          "outside them means a broken wire, and the firmware stops that knee (CP-V2c).",
          "- **Angle sensors:** U6 (TCA9548A) at 0x71: the PCA9685 answers the all-call address 0x70 until the "
          "firmware turns it off, so the mux's A0 is high. The three AS5600 (all 0x36) are on channels 0-2 "
          "(J19-J21), each with its own pull-ups.",
          "- **Flashing:** hold BOOTSEL (SW1), press RESET (SW2), and the board appears as a USB drive (UF2). "
          "SWD on J17.", "",
          "## Current check", "", "Trace widths: IPC-2221 outer layer, 10 C rise, 1 oz copper, the current shared by the top and bottom copper "
          "(Calculated).", "",
          "| Path | Design current (A) | Label | Limited by | Rating (A) | Rating label | Width per side, 2 x 1 oz (mm) | OK |",
          "|---|---:|---|---|---:|---|---:|---|"]
    for p, a, lab, part, r, rl, w2, ok in current_rows():
        L.append(f"| {p} | {a:g} | {lab} | {part} | {r:g} | {rl} | {w2:.2f} | {'yes' if ok else 'NO'} |")
    L += ["", "All six wheels held at the 3 A limit at once (18 A) is the worst case the fuse lets through; add the "
          "knees and the servos stalled as well and F1 blows: that is its job.", "",
          "## I2C (bus 1)", "", "| Address | Device |", "|---|---|"]
    for a, d in sorted(i2c_map(board).items()):
        L.append(f"| 0x{a:02X} | {d} |")
    L += ["| 0x36 | AS5600 x 3, one per mux channel |", "", "## Nets", "", "| Net | Pins |", "|---|---|"]
    for net in sorted(n):
        L.append(f"| {net} | {', '.join(n[net])} |")
    L += ["", f"No-connect: {', '.join(sorted(NO_CONNECT))}.", ""]
    return "\n".join(L)


def main():
    n = nets()
    problems = check(n)
    if problems:
        raise SystemExit("drive.py rule check failed:\n  " + "\n  ".join(problems))
    bad = [r[0] for r in current_rows() if not r[-1]]
    if bad:
        raise SystemExit(f"current over rating: {bad}")
    NET_FILE.write_text(kicad_netlist(n), encoding="utf-8", newline="\n")
    DOC_FILE.write_text(markdown(n), encoding="utf-8", newline="\n")
    print(f"{len(PARTS)} parts, {len(n)} nets, ERC and rules pass; wrote {NET_FILE.name}, {DOC_FILE.name}")


if __name__ == "__main__":
    main()
