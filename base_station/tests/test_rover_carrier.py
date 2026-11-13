"""Carrier PCB rev 1 netlist (CP-P3, D-023): rules, firmware pins, current check, generated files current."""
import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("carrier", ROOT / "product" / "rover" / "pcb" / "carrier.py")
C = importlib.util.module_from_spec(spec)
spec.loader.exec_module(C)
CFG = C.read_config()
N = C.nets(CFG)


def net_with(node: str) -> str:
    hits = [k for k, v in N.items() if node in v]
    assert len(hits) == 1, f"{node} on {hits}"
    return hits[0]


def same_net(a: str, b: str) -> bool:
    return net_with(a) == net_with(b)


def test_rules_pass():
    assert C.check(N, CFG) == []


def test_motor_and_encoder_pins_match_rover_config():
    for w, (_, drv, ch, enc) in enumerate(C.WHEELS):
        a, b = CFG["motor"][w]
        assert same_net(C.esp_ref(a), f"{drv}.{ch}A") and same_net(C.esp_ref(b), f"{drv}.{ch}B")
        ea, eb = CFG["encoder"][w]
        assert same_net(C.esp_ref(ea), f"{enc}.A") and same_net(C.esp_ref(eb), f"{enc}.B")
    assert CFG["motor"] == [[4, 5], [6, 7], [15, 16], [17, 18]]
    assert CFG["encoder"] == [[8, 9], [10, 11], [12, 13], [14, 21]]


def test_other_firmware_pins_match():
    assert same_net(C.esp_ref(CFG["battery"]), "R1.2") and same_net("R1.2", "R2.1")
    assert same_net(C.esp_ref(CFG["buzzer"]), "R10.1")
    assert same_net(C.esp_ref(CFG["sda"]), "J13.SDA") and same_net(C.esp_ref(CFG["scl"]), "J13.SCL")
    for i, g in enumerate(CFG["pack"]):
        assert same_net(C.esp_ref(g), f"J18.GPIO{g}") and g == (41, 42, 47)[i]
    assert same_net(C.esp_ref(CFG["xshut"][0]), "R8.1") and same_net("R8.2", "J15.XSHUT")
    assert same_net(C.esp_ref(CFG["xshut"][1]), "R9.1") and same_net("R9.2", "J16.XSHUT")


def test_a_wrong_pin_in_rover_config_is_caught():
    bad = dict(CFG, xshut=[0, 46])
    assert any("kTofXshutPins" in p for p in C.check(C.nets(bad), bad))
    swapped = dict(CFG, motor=[[5, 4]] + CFG["motor"][1:])
    n = C.nets(swapped)
    assert C.esp_ref(5) in n["FL_A"]          # the board follows the config, so the test above would fail


def test_xshut_lines_have_pullups_and_boot_is_safe():
    for x, r in (("TOF1_XSHUT", "R5.2"), ("TOF2_XSHUT", "R6.2"), ("TOF3_XSHUT", "R7.2")):
        assert r in N[x]
        assert r.replace(".2", ".1") in N["+3V3"]
    assert "J17.XSHUT" in N["TOF3_XSHUT"] and not any(x.startswith(("J7", "J8")) for x in N["TOF3_XSHUT"])


def test_power_path_order_and_no_motor_current_on_board():
    assert N["BAT_IN"] == ["J1.BAT+", "F1.1"] and N["BAT_FUSED"] == ["F1.2", "J2.IN"]
    # D-025: motor pack -> switch -> shunt R11 -> motor bus; control pack -> J20 -> F4 -> regulator and divider
    assert N["VMOT_SW"] == ["J2.OUT", "R11.1", "U3.VIN+"]
    for node in ("R11.2", "U3.VIN-", "J3.VB+", "J4.VB+", "F2.1", "F3.1", "C1.+"):
        assert node in N["VMOT"]
    assert N["CTRL_IN"] == ["J20.VIN", "F4.1"] and set(N["VCTRL"]) == {"F4.2", "U2.IN+", "R1.1"}
    assert "J20.GND" in N["GND"] and "U2.IN+" not in N["VMOT"] and "R1.1" not in N["VMOT"]
    assert "U3.SDA" in N["SDA"] and "U3.SCL" in N["SCL"] and "U3.VCC" in N["+3V3"]
    assert C.check(N) == [] and len({a for v in C.I2C_ADDRS.values() for a in v}) == sum(map(len, C.I2C_ADDRS.values()))
    assert same_net("U2.OUT+", "D1.A") and same_net("D1.K", "J7.5V")
    assert "J5.5VO" in C.NO_CONNECT and "J6.5VO" in C.NO_CONNECT
    for net in N:                              # motor outputs are not on the board (only driver inputs)
        assert not any(x.endswith(("M1+", "M1-", "M2+", "M2-")) for x in N[net])


def test_encoders_and_sensors_on_3v3_not_5v():
    for j in ("J9", "J10", "J11", "J12", "J13", "J14", "J15", "J16", "J17"):
        assert f"{j}.3V3" in N["+3V3"] and f"{j}.GND" in N["GND"]
    assert not any(x.split(".")[0] in ("J9", "J13", "J15") for x in N["+5V"])


def test_current_check():
    rows = C.current_rows()
    assert all(r[-1] for r in rows)
    main = rows[0]
    assert main[1] == 8.2 and main[4] == 10.0
    assert 5.0 < C.trace_width_mm(8.2, 1.0) < 8.0 and C.trace_width_mm(8.2, 2.0) < C.trace_width_mm(8.2, 1.0)


def test_generated_files_are_current():
    assert C.NET_FILE.read_text(encoding="utf-8") == C.kicad_netlist(N)
    assert C.DOC_FILE.read_text(encoding="utf-8") == C.markdown(N)
    net = C.NET_FILE.read_text(encoding="utf-8")
    assert net.count("(comp ") == len(C.PARTS) and net.count("(net (code") == len(N)
