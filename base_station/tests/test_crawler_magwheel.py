"""CP-B7: the magnetic-wheel sizing is labelled, solved consistently for both anchors, and the write-up matches."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
R = json.loads((ROOT / "sim" / "out" / "crawler_magwheel.json").read_text(encoding="utf-8"))
DOC = (ROOT / "product" / "rover" / "CRAWLER_MAGWHEEL.md").read_text(encoding="utf-8")
LABELS = ("Owner", "Design", "Assumption", "Supplier-published", "Calculated")


def test_inputs_labelled():
    for k, v in R["inputs"].items():
        assert v["source"].startswith(LABELS), k


def test_each_wheel_gives_what_the_corner_needs():
    i = {k: v["value"] for k, v in R["inputs"].items()}
    for side, k in (("low_anchor", i["pull_per_g_low"]), ("high_anchor", i["pull_per_g_high"])):
        a = R[side]
        W = a["robot_g"] / 1000 * 9.81
        need = max(i["sf_wall"] / 4, i["sf_corner"] / 2) * W / i["grip_steel_mu"]
        assert abs(a["pull_per_wheel_n"] - need) < 0.5 and abs(k * a["wheel_g"] - a["pull_per_wheel_n"]) < 0.5
        assert not a["n20_enough"] and a["motor_25d_margin"] >= 1.5
    assert R["low_anchor"]["robot_g"] > R["high_anchor"]["robot_g"]


def test_write_up_matches():
    for side in ("low_anchor", "high_anchor"):
        for key in ("wheel_g", "robot_g", "corner_torque_kgcm"):
            assert str(R[side][key]) in DOC, (side, key)
    assert R["recommendation"] in DOC
