"""CP-W2: crawler 2B's wheels-against-tracks sums are labelled, use the CP-W1 magnet, and the write-up matches."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
R = json.loads((ROOT / "sim" / "out" / "crawler_drive.json").read_text(encoding="utf-8"))
ADH = json.loads((ROOT / "sim" / "out" / "crawler_adhesion.json").read_text(encoding="utf-8"))
DOC = (ROOT / "product" / "rover" / "CRAWLER_DRIVE.md").read_text(encoding="utf-8")
LABELS = ("Owner", "Design", "Assumption", "Supplier-published", "Calculated")


def test_every_input_is_labelled_and_the_owner_seam():
    for k, v in R["inputs"].items():
        assert v["source"].startswith(LABELS), k
    assert R["inputs"]["seam_mm"]["value"] == 3.0
    assert R["inputs"]["attraction_n"]["value"] == ADH["magnet"]["pull_n"]


def test_both_options_are_checked_and_the_pick_passes_its_checks():
    for k in ("wheels", "tracks"):
        assert set(R[k]["checks"]) == {"seam", "gap_on_weld", "weld_clears_module", "turns", "torque"}
    pick = R["recommendation"]["pick"]
    assert pick in ("wheels", "tracks") and all(R[pick]["checks"].values())


def test_the_weld_lowers_the_pull():
    for k in ("wheels", "tracks"):
        assert R[k]["pull_on_weld_n"] < ADH["magnet"]["pull_n"]
    assert R["wheels"]["weld_rise_mm"] == R["inputs"]["seam_mm"]["value"] / 2


def test_write_up_matches():
    w, t = R["wheels"], R["tracks"]
    for v in (w["max_step_mm"], w["sliding_sf_on_weld"], t["sliding_sf_on_weld"], w["turn_ratio"], w["top_speed_mps"]):
        assert str(v) in DOC, v
    assert f"**Recommendation: {R['recommendation']['pick']}.**" in DOC
