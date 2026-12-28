"""CP-V10 (D-040): the MuJoCo engineering checks (sim/e6_checks.py) are current, consistent and labelled."""
import importlib.util
import json
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
mujoco = pytest.importorskip("mujoco")
sys.path.insert(0, str(ROOT / "sim"))
spec = importlib.util.spec_from_file_location("e6_checks", ROOT / "sim" / "e6_checks.py")
C = importlib.util.module_from_spec(spec)
spec.loader.exec_module(C)

OUT = json.loads((ROOT / "sim" / "out" / "e6_checks.json").read_text(encoding="utf-8"))
R = OUT["results_2ms"]
LABELS = ("Calculated", "Supplier-published", "Assumption", "Design", "Owner")


def test_inputs_match_the_script_and_are_labelled():
    assert {k: v["value"] for k, v in OUT["assumptions"].items()} == {k: v[0] for k, v in C.A.items()}
    for k, v in OUT["assumptions"].items():
        assert v["source"].split(" ")[0].strip(":,").split("/")[0] in LABELS, k


def test_report_is_current():
    assert C.REPORT.read_text(encoding="utf-8") == C.report(OUT), "run python sim/e6_checks.py --report"


def test_summary_follows_the_results():
    assert OUT["summary"] == json.loads(json.dumps(C.summary(R, OUT["timestep_disagreements"])))


@pytest.mark.xfail(strict=True, reason="CP-N6: at 11.98 kg 4 numbers of the limp-steering slope runs disagreed, 6 since 2026-12-28; the limit is not "
                                       "changed, the owner decides (E6_SIM_CHECKS.md section 8)")
def test_both_timesteps_agree():
    """Every result agrees at 2 ms and 1 ms; the runs whose outcome flips are listed, never hidden."""
    assert OUT["results_1ms"] is not None
    assert OUT["timestep_disagreements"] == []
    for n, v in OUT["outcome_sensitive"].items():
        assert "coast" in n and n in R["estop"]


@pytest.mark.xfail(strict=True, reason="2026-12-28: the caps' +1.4 g moved the list from 4 to 6 numbers, one of them on the flat (tightest arc, "
                                       "low drag, speed after 0.5 s). Not narrowed or widened here: the owner decides")
def test_only_limp_steering_slope_runs_disagree_and_the_report_says_so():
    page = C.REPORT.read_text(encoding="utf-8")
    assert "**This check does not pass" in page
    for path, _, _ in OUT["timestep_disagreements"]:
        assert path.startswith("/estop/Slope straight down"), path
    for n, v in OUT["outcome_sensitive"].items():
        assert "coast" in n and n in R["estop"]


def test_a_flat_coast_reruns_the_same():
    """The JSON is what the script gives now (one cheap run, 2 ms)."""
    now = C.estop(0.002, "flat", C.A["speeds_mps"][0]["flat"], drag=1.0)
    was = R["estop"]["Flat straight | coast, drag x1"]
    assert now["dist_mm"] == pytest.approx(was["dist_mm"], rel=0.02)


def test_flat_coast_matches_the_hand_sum():
    """v^2 / 2a with the drag force and the rotors' inertia seen at the wheels: the sim is not inventing energy."""
    w6 = OUT["derived"]["wheel_drag_nm"] * 6 / C.R_W
    m_eff = C.LINKS["totals"]["total_g"] / 1000.0 + 6 * OUT["derived"]["rotor_at_wheel_kgm2"] / C.R_W ** 2
    v = R["estop"]["Flat straight | coast, drag x1"]["v_at_cut_mps"]
    hand_mm = v ** 2 / (2 * w6 / m_eff) * 1000.0
    assert R["estop"]["Flat straight | coast, drag x1"]["dist_mm"] == pytest.approx(hand_mm, rel=0.10)


def test_standing_agrees_with_the_paper():
    for n, v in R["standing"].items():
        assert v["worst_diff_share"] <= C.STANDING_MAX_DIFF[0], n
        assert v["others_touch"] == 0 and min(v["loads_n"]) > 0.1 * OUT["summary"]["w6_n"], n


def test_kerb_climb_on_dry_concrete_inside_the_stall_time():
    k = R["kerb_climb"]["0.15 m/s, mu 0.8"]
    assert k["climbed"] and k["stall_ms_max"] < C.A["stall_ms"][0]["kerb"]
    assert R["kerb_climb"]["0.50 m/s, mu 0.8"]["stall_ms_max"] < C.A["stall_ms"][0]["flat"]


def test_bogie_stop_and_slope_hold():
    assert not OUT["summary"]["bogie_38_stop_hit"]
    for v in R["slope_start_stop"].values():
        assert v["hold_creep_mm_1s"] < 1.0 and v["peak_amps"] <= C.A["current_limit_a"][0]


def test_the_open_findings_are_in_the_report():
    """What the owner must decide is stated, with the numbers the JSON holds."""
    text = C.REPORT.read_text(encoding="utf-8")
    if OUT["summary"]["slope_rolls_from_rest_coast"]:
        assert "runs away" in text and "H10 is open" in text
    if not OUT["summary"]["kerb_drop_ok"]:
        assert "breaks the 3 g rule" in text
    assert f"{OUT['summary']['knee_n_max']:.0f} N" in text


def test_bench_and_safety_carry_the_results():
    sys.path.insert(0, str(ROOT / "product" / "rover"))
    import bench_2a_stages as B
    s812 = B.steps()["S8.12"]
    d1 = R["estop"]["Slope: from rest | coast, drag x1"]["marks"]["1s"]["dist_mm"]
    assert f"{d1:.0f} mm in 1 s" in s812["expect"]
    assert s812["lo"] == pytest.approx(0.5 * d1, abs=1.0) and s812["hi"] == pytest.approx(1.5 * d1, abs=1.0)
    safety = (ROOT / "product" / "rover" / "E6_SAFETY.md").read_text(encoding="utf-8")
    assert f"{OUT['summary']['knee_n_max']:.0f} N" in safety and "H10 is **open**" in safety
