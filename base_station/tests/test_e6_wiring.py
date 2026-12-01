"""CP-H4 (D-038): the cable list, the wiring page, the parts list and the manual agree with the pins and the CAD lengths."""
import csv
import io
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RV = ROOT / "product" / "rover"
sys.path.insert(0, str(RV))
import e6_wiring as W  # noqa: E402

PS = W.pieces()
ROWS = list(csv.DictReader(io.StringIO((RV / "e6_cables.csv").read_text(encoding="utf-8"))))
MAN = (RV / "manual_e6" / "03_wiring.md").read_text(encoding="utf-8")


def test_files_are_current():
    assert (RV / "e6_cables.csv").read_text(encoding="utf-8") == W.csv_text(PS)
    assert (RV / "E6_WIRING.md").read_text(encoding="utf-8") == W.md(PS)
    assert W.manual_text(MAN) == MAN


def test_every_core_is_cut_to_the_cad_length():
    for c in W.H["cables"]:
        rows = [r for r in ROWS if r["cable"] == c["tag"]]
        assert len(rows) == len(c["cores"]) * (2 if c["plug"] else 1), c["tag"]
        for r in rows:
            core = c["cores"][int(r["pin"]) - 1]
            assert (r["signal"], r["awg"], r["colour"]) == (core["signal"], core["awg"], core["colour"])
            if r["piece"] == "arm cable":
                assert int(r["cut_mm"]) == W.RT["cables"][c["tag"]]["cut_mm"]
            elif r["piece"] == "tail":
                assert r["to"] == core["to"] and int(r["cut_mm"]) == W.RT["tails_cut_mm"][c["tag"]][core["to"].split(".")[0]]
            else:
                assert r["to"] == core["to"] and int(r["cut_mm"]) == W.RT["board_cables_cut_mm"][c["tag"]]


def test_parts_list_has_the_harness_lines():
    with (RV / "rover2_bom.csv").open(encoding="utf-8") as f:
        bom = list(csv.DictReader(f))
    h = [r for r in bom if r["group"] == "harness"]
    assert [r["item"] for r in h] == [x[0] for x in W.bom_lines(PS)] and not any("cable chain" in r["item"] for r in bom)
    for a, q in W.metres(PS).items():
        assert any(r["item"].startswith(f"Silicone wire {a} AWG") and int(r["qty"]) == q for r in h)
    assert all(r["evidence"] == "Assumption" for r in h)          # no price opened yet
    assert next(int(r["qty"]) for r in bom if "MDD3A" in r["item"]) == 4


def test_the_harness_mass_is_in_the_sums():
    size = (ROOT / "sim" / "rover2_check.py").read_text(encoding="utf-8")
    allow = float(re.search(r'"wiring_g": \(([\d.]+),', size).group(1))
    assert abs(allow - W.mass(PS)["total_g"]) <= 10


def test_manual_names_only_real_things():
    assert not re.search(r"rover|torquelab|Micro-Fit|\bCP-[A-Z]?\d|\bD-0\d\d", MAN, re.I)
    for k, v in W.H["plug_kinds"].items():
        assert f"{v['circuits']}-way" in MAN
    for t, c in W.RT["cables"].items():
        if t.endswith("L") or t == "SW-HOME":
            assert f"{c['cut_mm']} mm" in MAN
