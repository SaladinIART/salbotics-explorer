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
    assert len(used) == len(set(used))                        # no pin wired twice
    assert not set(used) & spare and set(used) | spare == board


def test_the_devices_are_all_there():
    tags = set(BY_TAG)
    assert {f"MOT-{w}" for w in H.SHORT} <= tags and {f"SRV-{s}" for s in H.SERVOS} <= tags
    assert {"KNEE-L", "KNEE-R", "SW-HOME", "ANG-DIFF", "ANG-BOG-L", "ANG-BOG-R", "BAT", "BEC-IN", "BEC-OUT",
            "LINK", "CTRL"} <= tags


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


def test_wires_and_wall_plugs_are_within_their_ratings():
    limits = J["rules"]["wire_limit_a"]["value"]
    for c in J["cables"]:
        for w in c["cores"]:
            assert w.get("peak_a", 0) <= limits[w["awg"]], (c["tag"], w["signal"])
        if c["wall"]:
            assert c["wall"] == "GX12" and 2 <= len(c["cores"]) <= 8 and c["side"] in ("L", "R")
            assert max(w.get("peak_a", 0) for w in c["cores"]) <= J["rules"]["gx12_buy_a"]["value"]
    assert J["checks"]["wall_motor_slope_within_worst_listing"]
    assert J["rules"]["motor_slope_a"]["value"] == 1.25                # CP-P2 run 3: 11.36 kg


def test_wall_pin_maps_and_labels():
    for side, plugs in J["walls"].items():
        for p in plugs:
            cores = BY_TAG[p["tag"]]["cores"]
            assert p["pins"] == len(cores) and [m["signal"] for m in p["pin_map"]] == [w["signal"] for w in cores]
            assert BY_TAG[p["tag"]]["side"] == side
    assert J["checks"]["wall_count"] == {"L": 8, "R": 7}
    for r in J["rules"].values():
        assert r["source"].split(":")[0] in ("Calculated", "Supplier-published", "Assumption", "Design", "Owner")
    for c in J["cables"]:
        assert c["colour_source"].split(":")[0] in ("Supplier-published", "Assumption", "Design")
        assert all(w["awg"] and w["colour"] for w in c["cores"])


def test_wall_plugs_have_front_wall_sites():
    sites = [p["site"] for ps in J["walls"].values() for p in ps]
    assert len(sites) == 15 and all(s["wall"] == "front end" for s in sites)
    pts = {(s["y_mm"], s["z_mm"]) for s in sites}
    assert len(pts) == 15                                      # one plug per hole
    for side, ps in J["walls"].items():                        # left plugs on the left half (y + = left)
        assert all((p["site"]["y_mm"] >= 0) if side == "L" else (p["site"]["y_mm"] < 0) for p in ps)
    fw = J["front_wall"]
    assert J["checks"]["front_wall_flanges_3mm_apart"] and J["checks"]["front_wall_min_pitch_mm"] >= 25.0
    r = fw["flange_d_mm"] / 2
    assert all(169.0 <= z - r and z + r <= 245.0 for _, z in pts)   # flanges flat: floor bend tangent 169, deck 245
    assert all(abs(y) + r <= 94.5 for y, _ in pts)                 # inside the end wall's width (END_HW)
