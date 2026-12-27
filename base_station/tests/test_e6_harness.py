"""CP-H1 (D-038): the Explorer 6 cable list against the drive board schematic and its own ratings."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "product" / "rover"))
import e6_harness as H  # noqa: E402

J = json.loads((ROOT / "product" / "rover" / "e6_harness.json").read_text(encoding="utf-8"))
NETS = H.D.nets()
BY_TAG = {c["tag"]: c for c in J["cables"]}


def net_of(pin):
    return next(k for k, v in NETS.items() if pin in v)


def test_file_is_current():
    assert J == json.loads(json.dumps(H.build()))


def test_every_board_pin_is_used_once_or_spare():
    board = {f"{r}.{p}" for r, part in H.D.PARTS.items() if r.startswith("J") for p in part[2]}
    used = [w["to"] for c in J["cables"] for w in c["cores"] if w["to"].startswith("J")]
    spare = set(J["drive_board_spares"])
    twin = {"J28.GND"}                                        # CP-V3a: BEC-IN's GND and RELAY-GND in one twin ferrule
    assert len(used) - len(set(used)) == 1 and {u for u in used if used.count(u) > 1} == twin   # no other pin twice
    assert {c["tag"] for c in J["cables"] for w in c["cores"] if w["to"] in twin} == {"BEC-IN", "RELAY-GND"}
    assert not set(used) & spare and set(used) | spare == board


def test_the_devices_are_all_there():
    tags = set(BY_TAG)
    assert {f"MOT-{w}" for w in H.SHORT} <= tags and {f"SRV-{s}" for s in H.SERVOS} <= tags
    assert {"KNEE-L", "KNEE-R", "ANG-DIFF", "ANG-BOG-L", "ANG-BOG-R", "BAT", "BEC-IN", "BEC-OUT",
            "LINK", "CTRL", "IMU", "LAS-F", "LAS-FL", "LAS-FR", "ESTOP", "RESET", "RELAY-GND"} <= tags
    assert "SW-HOME" not in tags and not any(p.startswith("J22.") for c in H.cables() for w in c["cores"] for p in [w["to"]])


def test_floor_sensors_go_through_the_hub_to_the_brain():
    # CP-N6 (D-048): one hub channel a sensor, the bus on J14, 5 V from J18 (not the ESP32 board's 3.3 V)
    want = {"FLR-FL": 0, "FLR-FR": 1, "FLR-RL": 2, "FLR-RR": 3}
    for t, ch in want.items():
        assert [c["to"] for c in BY_TAG[t]["cores"]] == [f"hub.CH{ch}.{s}" for s in ("GND", "5V", "SDA", "SCL")]
    assert {c["to"] for c in BY_TAG["FLR-BUS"]["cores"]} == {f"brain.J14.{s}" for s in ("GND", "3V3", "SDA", "SCL")}
    five = BY_TAG["FLR-5V"]["cores"]
    assert [c["to"] for c in five] == ["brain.J18.5V", "brain.J18.GND"]
    assert five[0]["peak_a"] >= sum(BY_TAG[t]["cores"][1]["peak_a"] for t in want)


def test_imu_and_lasers_go_to_the_brain_carriers_plugs():
    # CP-V2b (D-041): pins as product/rover/pcb/carrier.py's J13 (IMU) and J15 / J16 / J17 (lasers)
    want = {"IMU": "J13", "LAS-FL": "J15", "LAS-FR": "J16", "LAS-F": "J17"}
    for tag, j in want.items():
        c = BY_TAG[tag]
        assert c["plug"] is None and all(w["to"].startswith(f"brain.{j}.") for w in c["cores"]), tag
        assert [w["signal"] for w in c["cores"]][:4] == ["GND", "3V3", "SDA", "SCL"]
    assert all(BY_TAG[t]["cores"][-1]["signal"] == "XSHUT" for t in ("LAS-F", "LAS-FL", "LAS-FR"))


def test_estop_circuit_cables_follow_the_circuit():
    # CP-V3a (D-042, product/rover/e6_estop.py): the e-stop feeds from K1's 30 (F2 inline) to node A on K2; RESET
    # bridges node A to node B; the coils return to the drive board's GND
    es, rs, gnd = BY_TAG["ESTOP"], BY_TAG["RESET"], BY_TAG["RELAY-GND"]
    assert [w["to"] for w in es["cores"]] == ["K1.30", "K2.A"] and "F2" in es["note"]
    assert [w["to"] for w in rs["cores"]] == ["K2.A", "K2.B"] and [w["to"] for w in gnd["cores"]] == ["J28.GND"]
    assert all(c["plug"] is None and all(w["awg"] == "24" for w in c["cores"]) for c in (es, rs, gnd))
    assert "K1" in BY_TAG["BAT"]["device"] and "87" in BY_TAG["BAT"]["note"]


def test_motor_cables_follow_the_schematic():
    for m, tag in enumerate(H.SHORT):
        c = BY_TAG[f"MOT-{tag}"]
        k, ch = c["driver"], m % 2 + 1
        assert net_of(f"J{5 + k}.M{ch}A") == f"PWM{m}_A"      # the driver that gets this wheel's PWM
        assert {w["to"] for w in c["cores"][:2]} == {f"MDD3A{k}.OUT{ch}A", f"MDD3A{k}.OUT{ch}B"}
        enc = {w["signal"]: w["to"] for w in c["cores"][2:]}
        assert net_of(enc["ENC A"]) == f"ENC{m}_A_5V" and net_of(enc["ENC B"]) == f"ENC{m}_B_5V"
        assert net_of(enc["ENC 5V"]) == "+5V" and net_of(enc["ENC GND"]) == "GND"


def test_servos_and_sensors_follow_the_schematic():
    for s, tag in enumerate(H.SERVOS):
        pins = {w["signal"]: w["to"] for w in BY_TAG[f"SRV-{tag}"]["cores"]}
        assert net_of(pins["SIG"]) == f"SRV{s}" and net_of(pins["6V"]) == "+6V"
    for tag, mux in (("ANG-DIFF", 0), ("ANG-BOG-L", 1), ("ANG-BOG-R", 2)):
        pins = {w["signal"]: w["to"] for w in BY_TAG[tag]["cores"]}
        assert net_of(pins["SDA"]) == f"MUX{mux}_SDA" and net_of(pins["SCL"]) == f"MUX{mux}_SCL"


def test_wires_and_plugs_are_within_their_ratings():
    limits = J["rules"]["wire_limit_a"]["value"]
    for c in J["cables"]:
        for w in c["cores"]:
            assert w.get("peak_a", 0) <= limits[w["awg"]], (c["tag"], w["signal"])
        if c["plug"]:
            assert J["plug_kinds"][c["plug"]]["circuits"] == len(c["cores"]) and c["side"] in ("L", "R")
            assert c["tag"].startswith(c["plug"])
            for w in c["cores"]:                               # PS-43650: contact rating and largest insulation
                assert w["awg"] in ("20", "24")
                assert J["rules"]["wire_od_mm"]["value"][w["awg"]] <= J["rules"]["plug_wire_od_mm"]["value"][w["awg"]]
    k = J["checks"]
    assert k["plug_peak_within_rating"] and k["plug_wires_fit_contacts"] and k["bundle_passes_bore"]
    assert max(k["bundle_mm"].values()) <= J["rules"]["bore_mm"]["value"]
    assert J["rules"]["motor_slope_a"]["value"] == 1.31                # CP-V3c: 11.93 kg; still 1.31 at 11.98 kg (CP-N6)


def test_plug_pin_maps_and_labels():
    for side, plugs in J["plugs"].items():
        for p in plugs:
            cores = BY_TAG[p["tag"]]["cores"]
            assert p["pins"] == len(cores) and [m["signal"] for m in p["pin_map"]] == [w["signal"] for w in cores]
            assert BY_TAG[p["tag"]]["side"] == side
    assert J["checks"]["plug_count"] == {"L": 7, "R": 7}            # CP-V2b: the home switch plug is gone
    assert {p["tag"] for ps in J["plugs"].values() for p in ps} == {c["tag"] for c in J["cables"] if c["plug"]}
    for r in J["rules"].values():
        assert r["source"].split(":")[0] in ("Calculated", "Supplier-published", "Assumption", "Design", "Owner") or \
            r["source"].startswith("Design (")
    for c in J["cables"]:
        assert c["colour_source"].split(":")[0] in ("Supplier-published", "Assumption", "Design")
        assert all(w["awg"] and w["colour"] for w in c["cores"])


def test_each_kind_has_its_own_plug():
    kinds = J["plug_kinds"]
    assert len({(k["circuits"], k["rows"]) for k in kinds.values()}) == len(kinds) == 4
    assert len({k["plug"] for k in kinds.values()}) == len({k["receptacle"] for k in kinds.values()}) == 4
    text = json.dumps(J)
    assert "GX12" not in text and "front_wall" not in text and "no knee home switch drawn" not in text


def test_plugs_sit_on_the_brackets():
    b = J["bracket"]
    for side, ps in J["plugs"].items():
        boxes = [p["site"] for p in ps]
        for p in boxes:
            y = [abs(v) for v in p["y_mm"]]
            assert (p["y_mm"][0] > 0) == (side == "L")
            assert min(y) == b["y_mm"][1] if p["face"] == "out" else max(y) == b["y_mm"][0]
            assert p["z_mm"][1] <= b["z_top_mm"]
        for i, p in enumerate(boxes):                          # no two plugs overlap
            for q in boxes[i + 1:]:
                assert any(p[k][1] <= q[k][0] or q[k][1] <= p[k][0] for k in ("x_mm", "y_mm", "z_mm"))


def test_the_cad_draws_them_clear():
    chk = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
    g = chk["electronics"]["gaps_mm"]
    assert not chk["electronics"]["clashes"] and not chk["electronics"]["lift_path_hits"]
    assert g["lift_path_to_plugs"] >= 3.0 and g["inline_plugs_L_to_tray"] >= 3.0 and g["inline_plugs_L_to_deck"] >= 3.0
    assert g["inline_plugs_L_to_drive_board"] >= 10.0 and g["inline_plugs_L_to_rocker_block_L"] >= 10.0
    parts = set(chk["mass"]["by_part_g"])
    assert not {"knee_home_sw", "knee_home_magnet"} & parts                         # D-041: the pots replace it
    assert {"imu", "standoffs_imu", "nose_bracket", "tof"} <= parts                  # CP-V2b: drawn
