"""CP-P5 (D-023): the body CAD carries the carrier PCB, the MDD3As, the IMU and the laser sensor bracket."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "cad" / "rover" / "out"
CHECKS = json.loads((OUT / "rover_checks.json").read_text(encoding="utf-8"))
LASER = json.loads((OUT / "laser_checks.json").read_text(encoding="utf-8"))
FLAT = json.loads((OUT / "quote" / "flat_checks.json").read_text(encoding="utf-8"))
PARTS = json.loads((OUT / "parts_map.json").read_text(encoding="utf-8"))
SPEC = json.loads((ROOT / "cad" / "rover" / "rover.json").read_text(encoding="utf-8"))
sys.path.insert(0, str(ROOT / "cad" / "rover"))
import features as FT  # noqa: E402


def test_body_with_carrier_passes_every_check():
    assert CHECKS["all_pass"] and not CHECKS["overlaps_mm3"] and not CHECKS["spanner_fails"]
    assert CHECKS["mass_within_10pct"] and abs(CHECKS["mass_g"]["robot_diff_pct"]) <= 1.0
    for part in ("carrier_pcb", "driver_L", "driver_R", "esp32_s3", "regulator_5v", "imu", "devkit_sockets"):
        assert part in PARTS, part
    assert PARTS["carrier_pcb"]["stage"] == 6 and PARTS["esp32_s3"]["stage"] == 8
    assert not any(n.startswith("esp_s") for n in PARTS)          # the old ESP32 standoffs on the deck are gone


def test_standoff_counts_follow_the_new_mounts():
    hc = CHECKS["hardware_counts"]
    assert hc["M3 brass standoff 6 mm"] == 4                        # carrier on the deck
    assert hc["M3 brass standoff 10 mm"] == 8                       # 2 MDD3As on the carrier
    assert hc["M3 brass standoff 5 mm"] == 2                        # IMU on the bottom plate
    assert SPEC["two_deck"]["mdd3a_standoff_mm"] == 10.0
    assert SPEC["electronics"]["fasteners_g"] == CHECKS["mass_g"]["hardware"]


def test_imu_sits_under_the_carrier_on_one_grid_hole_and_one_slot():
    imu = SPEC["imu_mount"]
    x0, x1 = imu["holes_x_mm"]
    # D-025 (CP-B3): moved from the centre to free the slot for the control pack; still within 45 mm of the centre
    # line and under the carrier (x -105..55), clear of both battery holders
    assert -45 <= x0 < x1 <= 0 and abs(imu["holes_y_mm"]) <= 20
    cb = SPEC["control_battery"]
    assert x1 + imu["hole_inset_mm"] < cb["holder_xy_mm"][0]
    plate = FT.plate_features(SPEC)
    assert any(f["what"] == "grid M3" and (f["x"], f["y"]) == (x0, imu["holes_y_mm"]) for f in plate)
    slot = next(f for f in plate if f["what"] == "IMU M3 slot")
    assert slot["kind"] == "rect" and (slot["w"], slot["h"]) == tuple(imu["slot_mm"])
    lo, hi = x1 - slot["w"] / 2 + 1.5 - x0, x1 + slot["w"] / 2 - 1.5 - x0   # M3 shank travel in the slot
    assert lo <= 15.24 <= hi and hi - lo >= 3.0
    assert FT.edge_to_bend(slot, SPEC) >= SPEC["sheet"]["min_hole_to_bend_mm"]
    # D-025 (CP-B3): the control switch opening replaces two grid holes, so 102, and the saved flat must follow
    assert len(plate) == FLAT["parts"]["plate"]["cutouts"] == 102 and FLAT["flat_matches_cad"]


def test_laser_bracket_points_three_ways_and_bolts_to_the_grid():
    c = LASER
    assert c["all_pass"] and c["bolts_on_deck_grid"] and not c["overlaps_mm3"] and c["inside_deck"]
    assert sorted(b["dir_deg"] for b in c["beams"].values()) == [-45.0, 0.0, 45.0]
    assert not c["beams_clear_of_base"]                             # no base part in any beam's first 300 mm
    assert 8.0 <= c["beam_height_above_deck_mm"] <= 20.0
    assert c["holes_ok"] and c["flat"]["min_slot_to_bend_mm"] >= SPEC["sheet"]["min_hole_to_bend_mm"]
    assert (OUT / "quote" / "laser_bracket_flat.dxf").exists()
    # the forklift mast blocks the front sensor and nearly touches it, so that sensor moves onto the fork carriage
    assert list(c["beams_blocked_by_forklift"]) == ["front"]
    assert c["with_forklift"]["front_sensor_gap_to_mast_mm"] < 3.0 <= c["with_forklift"]["bracket_and_side_sensors_min_gap_mm"]

# Supplier quote, order and kit-price files are kept outside this repository, so nothing here checks them.
