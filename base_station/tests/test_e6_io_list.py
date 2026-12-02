"""CP-V2 (D-040): the Explorer 6 I/O list stays in step with the pin map, the link frames and the CAD."""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "product" / "rover"))
import e6_io_list as IO  # noqa: E402

J = json.loads(IO.OUT_JSON.read_text(encoding="utf-8"))
LINK_H = IO.LINK_H.read_text(encoding="utf-8")


def test_files_are_current():
    d = IO.build()
    assert J == json.loads(json.dumps(d))
    assert IO.OUT_MD.read_text(encoding="utf-8") == IO.markdown(d)


def test_every_drive_board_gpio_is_listed_once():
    board = IO.D.load_board()
    drive_pins = " ".join(r["pin"] for r in J["io"] if r["board"] == "drive")
    listed = [int(n) for n in re.findall(r"GPIO (\d+)", drive_pins)]
    assert sorted(listed) == sorted(p["gpio"] for p in board["pins"])


def test_tags_are_unique():
    tags = [r["tag"] for r in J["io"]]
    assert len(tags) == len(set(tags))


def test_link_variables_add_up_to_the_frame_lengths():
    """An independent check on the parser: the listed fields' bytes equal kDriveLen, kConfigLen and kStatusLen."""
    n = {k: IO.const(LINK_H, k) for k in ("kWheels6", "kServos", "kAngles", "kKnees")}
    size = {"uint8_t": 1, "int8_t": 1, "uint16_t": 2, "int16_t": 2, "uint32_t": 4, "int32_t": 4}
    for frame, length in (("Drive", "kDriveLen"), ("Config", "kConfigLen"), ("Status", "kStatusLen")):
        got = sum(size[v["c_type"]] * (n[v["count"]] if v["count"] in n else int(v["count"]))
                  for v in J["link_variables"] if v["frame"] == frame)
        expr = re.search(rf"constexpr int {length} = ([^;]+);", LINK_H).group(1)
        assert got == eval(expr, {}, n), frame                                # noqa: S307 (repo's own header)


def test_d040_items_are_there_and_marked_design():
    by_tag = {r["tag"]: r for r in J["io"]}
    for t in ("ESTOP", "RESET", "MOTOR-OFF"):                         # CP-V3 settled the e-stop (D-042)
        assert by_tag[t]["evidence"] == "Design (D-042)"
    assert "ESTOP-SENSE" not in by_tag and "PACK-V" in by_tag["MOTOR-OFF"]["type"]   # no new pin: GPIO 47 stays free
    names = {v["name"]: v for v in J["new_variables"]}
    assert set(IO.SURFACES) <= set(names["surface_setup"]["type"].replace("enum ", "").split(" / "))
    assert names["surface_setup"]["evidence"] == "Design (D-040)"
    assert all(names[n]["evidence"] == "Design (D-042)" for n in ("motor_power_off", "reset_needed"))


def test_counts_match_the_cad_and_the_link():
    c = {x["what"]: x for x in J["counts"]}
    assert c["wheel motors with encoders"]["cad"] == c["wheel motors with encoders"]["firmware"] == 6
    assert c["steering servos"]["cad"] == c["steering servos"]["harness"] == 4
    assert c["angle sensors"]["cad"] == c["angle sensors"]["firmware"] == 3


def test_every_row_has_an_evidence_label():
    labels = ("Supplier-published", "Calculated", "Assumption", "Design", "Owner")
    assert all(any(lab in r["evidence"] for lab in labels) for r in J["io"])
