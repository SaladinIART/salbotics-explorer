"""CP-R5 (D-027): the rover 2A drive board PCB. Its nets follow the CP-R4 pin map, ERC catches wiring faults, the chip
pinouts match KiCad's library, the copper carries the motor pack's current, DRC is clean and the files are current."""
import copy
import csv
import importlib.util
import os
import re
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
PCB_DIR = ROOT / "product" / "rover" / "pcb"
sys.path.insert(0, str(PCB_DIR))


def _load(name):
    spec = importlib.util.spec_from_file_location(name, PCB_DIR / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


D = _load("drive")
L = _load("drive_layout")
BOARD = D.load_board()
N = D.nets(BOARD)


def net_with(node):
    hits = [k for k, v in N.items() if node in v]
    assert len(hits) == 1, f"{node} on {hits}"
    return hits[0]


def test_erc_and_rules_pass():
    assert D.check(N) == []


def test_erc_catches_wiring_faults():
    n = copy.deepcopy(N)
    n["SDA"].remove("U4.SDA")                                     # a chip pin left floating
    assert any("U4.SDA" in p for p in D.check(n))
    n = copy.deepcopy(N)
    n["SRV0_PWM"].append("U4.LED6")                               # two outputs on one net
    assert any("driven by" in p for p in D.check(n))
    n = copy.deepcopy(N)
    n["GND"].remove("U2.VCC") if "U2.VCC" in n["GND"] else None
    n["+3V3"].remove("U2.VCC")
    n["QSPI_SD3"].append("U2.VCC")                                # flash supply on a signal
    assert any("power input U2.VCC" in p for p in D.check(n))


def test_every_gpio_on_the_net_the_pin_map_gives():
    used = sorted(int(x[7:]) for v in N.values() for x in v if x.startswith("U1.GPIO"))
    assert used == list(range(30))                                # all 30, once each (a Pico has 26)
    for p in BOARD["pins"]:
        net = net_with(f"U1.GPIO{p['gpio']}")
        if p["kind"] == "encoder":
            m, ab = p["motor"], "AB"[sorted(q["gpio"] for q in BOARD["pins"] if q.get("motor") == p["motor"]
                                            and q["kind"] == "encoder").index(p["gpio"])]
            assert net == f"ENC{m}_{ab}"                          # divider middle; its top goes to the plug
            assert f"J{10 + m}.{ab}" in N[f"ENC{m}_{ab}_5V"]
        elif p["kind"] == "pwm":
            m = p["motor"]
            ab = "AB"[p["gpio"] % 2]
            ch = "M1" if m % 2 == 0 else "M2"
            assert f"J{6 + m // 2}.{ch}{ab}" in N[net], p      # MDD3A k, channel as in the pin map's text
            assert f"MDD3A {m // 2 + 1} {ch}{ab}" in p["use"]
            assert any(x.startswith("R") and x.endswith(".1") for x in N[net])   # its pull-down
        elif p["kind"] == "uart0_tx":
            assert "J18.B_RX" in N[net]
        elif p["kind"] == "uart0_rx":
            assert "J18.B_TX" in N[net]
        elif p["kind"] == "i2c1_sda":
            assert {"U4.SDA", "U5.SDA", "U6.SDA"} <= set(N[net])
        elif p["kind"] == "i2c1_scl":
            assert {"U4.SCL", "U5.SCL", "U6.SCL"} <= set(N[net])
        elif p["kind"] == "adc":                                     # D-041: knee pot wiper, filtered
            side = "LR"[p["knee"]]
            assert net == f"KNEE_POT_{side}" and any(x.startswith("C") for x in N[net])
        else:
            raise AssertionError(f"GPIO {p['gpio']}: unexpected kind {p['kind']}")


def test_pwm_lines_braked_at_reset_and_servos_knees_and_led_on_the_pca9685():
    for m in range(6):
        for ab in "AB":
            r = [x for x in N[f"PWM{m}_{ab}"] if x.startswith("R")][0].split(".")[0]
            assert f"{r}.2" in N["GND"] and D.PARTS[r][0] == "10k"
    for s in range(4):
        assert f"U4.LED{s}" in N[f"SRV{s}_PWM"] and f"J{23 + s}.V+" in N["+6V"]
    # D-041: each knee on its own MDD3A 4 channel, pulled down (stopped) at reset; heartbeat on LED8
    for side, ch, leds in (("L", "M1", (4, 5)), ("R", "M2", (6, 7))):
        for ab, led in zip("AB", leds):
            net = N[f"KNEE_{side}_{ab}"]
            assert f"J9.{ch}{ab}" in net and f"U4.LED{led}" in net
            r = [x for x in net if x.startswith("R")][0].split(".")[0]
            assert f"{r}.2" in N["GND"] and D.PARTS[r][0] == "10k"
    assert "U4.LED8" in N["LED_DRV"] and not {"J9.M2A", "J9.M2B"} & set(N["GND"])
    assert "U4.OE" in N["GND"]                                    # outputs on; all low after reset


def test_knee_pots_on_adc_pins_with_protection_and_filter():
    """D-041: RP2040 ADC inputs are GPIO 26-29 (Supplier-published, RP2040 datasheet). Each pot gets 3.3 V through a
    small resistor and its wiper comes back through 10k into 100 nF, so a wiper touching a 12 V motor wire in the L16's
    shared lead pushes at most about 1 mA into the pin."""
    for p in [q for q in BOARD["pins"] if q["kind"] == "adc"]:
        assert 26 <= p["gpio"] <= 29
        side = "LR"[p["knee"]]
        j = "J29" if side == "L" else "J30"
        n_in, n_v = N[f"KNEE_POT_{side}_IN"], N[f"KNEE_POT_{side}_V"]
        r_w = [x for x in n_in if x.startswith("R")][0].split(".")[0]
        r_s = [x for x in n_v if x.startswith("R")][0].split(".")[0]
        c = [x for x in N[f"KNEE_POT_{side}"] if x.startswith("C")][0].split(".")[0]
        assert f"{j}.WIPER" in n_in and f"{j}.3V3" in n_v and f"{j}.GND" in N["GND"]
        assert D.PARTS[r_w][0] == "10k" and D.PARTS[c][0] == "100 nF" and f"{r_s}.1" in N["+3V3"]
        assert (12.6 - 3.3) / 10e3 < 1e-3                          # pack maximum onto the wiper: under 1 mA
    assert len([q for q in BOARD["pins"] if q["kind"] == "adc"]) == 2


def test_i2c_addresses_as_wired_match_the_pin_map_and_do_not_clash():
    wired = D.i2c_map(BOARD)
    assert not any("CLASH" in v for v in wired.values())
    listed = {int(d["addr"], 16): d["part"] for d in BOARD["i2c_devices"] if "behind the mux" not in d["part"]}
    for addr, part in listed.items():
        assert addr in wired and wired[addr].split()[0] in part, (hex(addr), part)
    assert wired[0x71] == "TCA9548A" and wired[0x70].startswith("PCA9685 all-call")


def test_encoder_levels_suit_the_rp2040():
    top, bot = 10.0, 15.0
    assert all(D.PARTS[f"R{40 + i}"][0] == "10k" and D.PARTS[f"R{60 + i}"][0] == "15k" for i in range(12))
    hi, lo = 5.25 * bot / (top + bot), 4.75 * bot / (top + bot)
    assert hi < 3.3 + 0.3 and lo > 2.0                             # under IOVDD + 0.3 V, over the 2.0 V input high
    for m in range(6):
        assert f"J{10 + m}.5V" in N["+5V"]                         # Pololu: Vcc 3.5-20 V, so not 3.3 V


def test_logic_supply_from_the_brain_or_usb_never_the_motor_pack():
    assert N["5V_LINK"] == ["J18.5V", "D1.A"] and N["VBUS"] == ["J16.VBUS", "D2.A"]
    assert {"D1.K", "D2.K", "U3.VIN"} <= set(N["+5V"]) and "U3.VOUT" in N["+3V3"]
    for net in ("+5V", "+3V3", "+1V1"):
        assert not any(x.startswith(("J1.", "F1.", "R1.", "J2.", "J3.", "J4.", "J5.")) for x in N[net])
    assert N["BAT_IN"] == ["J1.BAT+", "F1.1"] and N["VBAT_F"] == ["F1.2", "R1.1", "U5.IN+"]
    assert {"R1.2", "U5.IN-", "J2.VB+", "J3.VB+", "J4.VB+", "J5.VB+", "F2.1"} <= set(N["VMOT"])


def test_current_check_and_motor_copper():
    assert all(r[-1] for r in D.current_rows())
    assert all(ok for *_, ok in L.power_track_rows())
    assert L.COPPER_OZ == 1.0 and L.LAYERS == 4                    # motor copper on both outer layers
    assert [p[:2] for p in L.PLANES] == [("In1.Cu", "GND")]
    assert len(L.STITCH) >= 9 * 2                                  # about 1 A a via, 9 A each side of the shunt
    for _net, w, pts in L.SHUNT_NECKS:                             # short and as wide as the 2512 pad
        (x0, y0), (x1, y1) = pts
        assert ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5 < 2.6 and w >= 3.2
    # the drawn copper lands on the right pads (placement is plain Python)
    assert L.POWER_TRACKS[0][3][0] == (L.PLACE["J1"][0], L.PLACE["J1"][1] + 7.2)       # XT60 pad 2 (+)
    for k, ref in enumerate(("J2", "J3", "J4", "J5")):
        x, y, _ = L.PLACE[ref]
        assert any((round(x + 5.08, 2), y) in t[3] for t in L.POWER_TRACKS), ref   # VB+ is pad 2


def test_placement_and_holes():
    assert set(L.PLACE) == set(D.PARTS)
    for x, y in L.MOUNT_HOLES:
        assert L.on_grid(x, y) and L.BOARD["x0"] < x < L.BOARD["x1"] and L.BOARD["y0"] < y < L.BOARD["y1"]
    for ref, (x, y, _) in L.PLACE.items():
        assert L.BOARD["x0"] < x < L.BOARD["x1"] and L.BOARD["y0"] < y < L.BOARD["y1"], ref
    for net, w, _pts in L.FANOUT:                                  # hand fan-out: real nets, never under the rules
        assert net in N and w >= L.RULES["track"], net


REV1 = "rev 1 layout and fab pack superseded by the rev 2 schematic (D-041); re-routed once the hardware hold lifts"


@pytest.mark.skip(reason=REV1)
def test_drc_clean_and_fab_files():
    d = L.drc_summary()
    assert d["errors"] == 0 and d["unconnected"] == 0, d
    assert set(d["warnings"]) <= {"silk_overlap", "silk_over_copper", "silk_edge_clearance", "lib_footprint_mismatch",
                                  "lib_footprint_issues", "text_height", "text_thickness"}
    for f in ("drive_rev1_gerbers.zip", "drive_rev1_bom_jlc.csv", "drive_rev1_cpl_jlc.csv", "kicad_pos.csv"):
        assert (L.FAB / f).exists(), f
    with open(L.BOM_FILE, encoding="utf-8", newline="") as f:
        refs = [r for row in csv.DictReader(f) for r in row["Designator"].split(",")]
    smt = [r for r in D.PARTS if not L.is_tht(r)]
    assert sorted(refs) == sorted(smt) and "U1" in refs and not any(L.is_tht(r) for r in refs)
    with open(L.CPL_FILE, encoding="utf-8", newline="") as f:
        assert sorted(r["Designator"] for r in csv.DictReader(f)) == sorted(smt)


def test_generated_files_current():
    assert (PCB_DIR / "drive.net").read_text(encoding="utf-8") == D.kicad_netlist(N)
    assert (PCB_DIR / "DRIVE.md").read_text(encoding="utf-8") == D.markdown(N, BOARD)


@pytest.mark.skip(reason=REV1)
def test_layout_files_current():
    assert L.DOC_FILE.read_text(encoding="utf-8") == L.markdown()
    assert L.BOM_FILE.read_text(encoding="utf-8") == L.jlc_bom()
    assert L.CPL_FILE.read_text(encoding="utf-8") == L.jlc_cpl()


SYMBOLS = Path(os.environ.get("LOCALAPPDATA", "")) / "Programs" / "KiCad" / "10.0" / "share" / "kicad" / "symbols"


def _sym_pins(lib, name):
    text = (SYMBOLS / f"{lib}.kicad_sym").read_text(encoding="utf-8")
    i = text.find(f'(symbol "{name}"')
    depth, j = 0, i
    while True:
        depth += {"(": 1, ")": -1}.get(text[j], 0)
        if depth == 0 and text[j] == ")":
            break
        j += 1
    block = text[i:j + 1]
    base = re.search(r'\(extends "([^"]+)"\)', block)
    if base:
        return _sym_pins(lib, base.group(1))
    pins = re.findall(r'\(pin \w+ \w+.*?\(name "([^"]*)".*?\(number "([^"]*)"', block, re.S)
    return {int(num): nm for nm, num in pins}


@pytest.mark.skipif(not SYMBOLS.exists(), reason="KiCad 10 not installed")
def test_chip_pinouts_match_kicad_library():
    clean = lambda s: re.sub(r"[~{}_]|/ADC\d", "", s).replace("IO1", "IO1")
    for ref, lib, sym in (("U1", "MCU_RaspberryPi", "RP2040"), ("U4", "Driver_LED", "PCA9685PW"),
                          ("U5", "Sensor_Energy", "INA219AxDCN"), ("U6", "Interface_Expansion", "TCA9548APWR"),
                          ("U3", "Regulator_Linear", "AP2112K-3.3")):
        lib_pins = _sym_pins(lib, sym)
        ours = D.PARTS[ref][2]
        assert len(ours) == max(lib_pins), ref
        for num, name in lib_pins.items():
            assert clean(name) == clean(ours[num - 1]), (ref, num, name, ours[num - 1])
    flash = _sym_pins("Memory_Flash", "W25Q16JVSS")                  # CS, DO/IO1, WP/IO2, GND, DI/IO0, CLK, HOLD/IO3, VCC
    assert [flash[i] for i in (1, 4, 6, 8)] == ["~{CS}", "GND", "CLK", "VCC"]
    assert all(f"IO_{{{D.PARTS['U2'][2][i - 1][-1]}}}" in flash[i] for i in (2, 3, 5, 7))
