"""The stage-2 status page names the right numbers and the files it points to exist."""
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RV = ROOT / "product" / "rover"
S = (RV / "STAGE2_STATUS.md").read_text(encoding="utf-8")


def test_linked_files_exist():
    private = {"ORDER2.md", "QUOTE2_REQUEST.md", "CRAWLER_ORDER.md", "CRAWLER_QUOTE.md"}   # kept outside this repository
    for name in set(re.findall(r"`([A-Z0-9_]+\.md)`", S)) - private:
        assert (RV / name).exists(), name


def test_numbers_match_the_outputs():
    cad = json.loads((ROOT / "cad" / "rover" / "out" / "rover2_checks.json").read_text(encoding="utf-8"))
    size = json.loads((ROOT / "sim" / "out" / "rover2_check.json").read_text(encoding="utf-8"))
    crw = json.loads((ROOT / "cad" / "rover" / "out" / "crawler_checks.json").read_text(encoding="utf-8"))
    assert f"{cad['mass']['total_g'] / 1000:.2f} kg" in S
    assert f"{cad['knee_lift']['actuator']['force_max_n']} N of 200 N" in S
    assert f"run time {size['battery']['run_time_h']} h" in S and f"x{size['drive']['choice']['torque_margin']}" in S
    assert f"{crw['peel_with_cad_mass']['magnet_pull_n']} N (needs {crw['peel_with_cad_mass']['need_n']} N)" in S


def test_copied_numbers_follow_their_sources():
    # CP-N1 (D-048): these had drifted: slope load, harness mass and knuckle thickness
    size = json.loads((ROOT / "sim" / "out" / "rover2_check.json").read_text(encoding="utf-8"))
    kt = float(re.search(r"^KT = ([\d.]+)", (ROOT / "cad" / "rover" / "build_rover2.py").read_text(encoding="utf-8"), re.M)[1])
    assert f"slope {size['drive']['choice']['slope_kgcm']} of 10 kg.cm" in S
    assert f"The harness ({size['assumptions']['wiring_g']['value']:.0f} g in the sums)" in S
    assert f"{kt:.0f} mm knuckles" in S
