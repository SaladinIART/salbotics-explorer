"""CP-W3: the floor-to-wall study is labelled, uses the CP-W1 / W2 results, and the write-up matches."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
R = json.loads((ROOT / "sim" / "out" / "crawler_transition.json").read_text(encoding="utf-8"))
ADH = json.loads((ROOT / "sim" / "out" / "crawler_adhesion.json").read_text(encoding="utf-8"))
DRV = json.loads((ROOT / "sim" / "out" / "crawler_drive.json").read_text(encoding="utf-8"))
DOC = (ROOT / "product" / "rover" / "CRAWLER_TRANSITION.md").read_text(encoding="utf-8")
LABELS = ("Owner", "Design", "Assumption", "Supplier-published", "Calculated")


def test_inputs_labelled_and_linked():
    for k, v in R["inputs"].items():
        assert v["source"].startswith(LABELS), k
    assert R["inputs"]["magnet_n"]["value"] == ADH["magnet"]["pull_n"]
    assert R["inputs"]["wheel_d_mm"]["value"] == DRV["wheels"]["wheel_d_mm"]


def test_the_concepts_and_the_recommendation_agree():
    c = R["concepts"]
    assert set(c) == {"A", "B", "C", "D"}
    feasible = [k for k in "ABC" if c[k]["phase1_ok"] and c[k]["phase2_ok"]]
    assert feasible == R["feasible"]
    assert R["recommendation"].startswith("Keep D-027") == (not feasible)
    assert c["A"]["lift_needed_n"] > c["A"]["lift_available_n"]          # the magnet holds the nose down


def test_sketch_and_write_up():
    assert (ROOT / "product" / "rover" / "crawler_img" / "transition.png").exists()
    for k in "ABC":
        assert str(R["concepts"][k]["lift_needed_n"]) in DOC
    assert R["recommendation"] in DOC
