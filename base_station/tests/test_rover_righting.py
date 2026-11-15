"""CP-T3: the self-righting study: the rest-pose sums, the concept CAD and the write-up agree."""
import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("righting_check", ROOT / "sim" / "righting_check.py")
R = importlib.util.module_from_spec(spec)
spec.loader.exec_module(R)
OUT = json.loads((ROOT / "sim" / "out" / "righting_check.json").read_text(encoding="utf-8"))
CAD = json.loads((ROOT / "cad" / "rover" / "out" / "shell_checks.json").read_text(encoding="utf-8"))
STUDY = (ROOT / "product" / "rover" / "study" / "SELF_RIGHTING.md").read_text(encoding="utf-8")


def test_every_input_is_labelled():
    for key, (_, label) in R.ASSUMPTIONS.items():
        assert label.startswith(("Owner", "Design", "Assumption", "Supplier-published", "Calculated (CAD")), key


def test_output_is_current():
    """Re-run sim/righting_check.py after any change."""
    com = (R.A["com_y_mm"], R.A["com_z_mm"])
    assert R.rest_poses(R.base_outline() + R.box_cover(), com) == OUT["today_box_cover"]["rest_poses"]
    pc = R.search("pc")
    assert {k: pc[k] for k in ("zc_mm", "r_mm", "beta_deg", "added_g")} == \
        {k: OUT["pc"][k] for k in ("zc_mm", "r_mm", "beta_deg", "added_g")}


def test_today_rests_on_its_sides_and_roof():
    poses = [p["pose"] for p in OUT["today_box_cover"]["rest_poses"]]
    assert poses == ["wheels", "left side", "roof", "right side"]
    assert not OUT["today_box_cover"]["self_rights"]


def test_light_shells_rest_only_on_their_wheels_and_steel_fails_the_margin():
    for kind in ("pc", "petg", "hoops"):
        b = OUT[kind]
        assert [p["pose"] for p in b["rest_poses_nominal"]] == ["wheels"], kind
        assert b["zc_mm"] > b["com_z_mm"], kind                      # the arc's centre above the CoM
        assert b["tipping"]["margin_ok"], kind
    assert not OUT["steel"]["tipping"]["margin_ok"]
    assert [p["pose"] for p in OUT["pc_same_top_centre_30_mm_lower"]] == ["wheels", "roof"]


def test_the_rest_pose_finder_and_the_roly_poly_rule():
    """A square block rests on all four faces. A half-disc dome on a flat base: with the CoM below the dome's centre
    it cannot rest on the dome; with the CoM above the centre it also rests on the dome (the roly-poly rule)."""
    sq = R.rect(-50, 50, 0, 100)
    assert len(R.rest_poses(sq, (0.0, 50.0))) == 4
    dome = R.rect(-60, 60, 0, 10) + R.arc(10, 60.0, 0.0)
    assert "roof" not in [p["pose"] for p in R.rest_poses(dome, (0.0, 5.0))]   # (its 10 mm flat sides still hold it)
    assert [p["pose"] for p in R.rest_poses(dome, (0.0, 20.0))] == ["wheels", "roof"]


def test_concept_cad_fits_and_matches_the_sums():
    assert CAD["all_pass"] and not CAD["clashes"]
    assert abs(CAD["mass_g"]["shell_pc"] - CAD["mass_g"]["sums_shell_pc"]) / CAD["mass_g"]["shell_pc"] < 0.03
    assert CAD["shell_pc"]["r_mm"] == OUT["pc"]["r_mm"] and CAD["hoops"]["r_mm"] == OUT["hoops"]["r_mm"]
    assert CAD["mass_g"]["shell_struts_steel"] <= R.A["shell_mounts_g"]
    assert CAD["mass_g"]["hoop_struts_steel"] <= R.A["hoop_mounts_g"]


def test_the_study_quotes_the_current_numbers():
    rows = {"pc": "1.5 mm polycarbonate shell", "petg": "2 mm printed PETG shell", "hoops": "Two 12 x 2 mm steel roll hoops",
            "steel": "1 mm steel shell"}
    for kind, name in rows.items():
        b = OUT[kind]
        row = next(ln for ln in STUDY.splitlines() if ln.startswith("| " + name))
        assert f"| {b['zc_mm']} / {b['r_mm']} | {b['top_mm']} | {b['width_mm']} |" in row, kind
        assert f"{b['added_g']:+.1f}".replace("+-", "-") in row, kind
        assert f"| {b['com_z_mm']} | {b['tipping']['lowest_deg']} deg | {b['tipping']['stop_margin_deg']} deg" in row, kind
    for p in OUT["today_box_cover"]["rest_poses"]:
        assert f"| {p['pose']} | {p['com_height_mm']} |" in STUDY
    assert f"{CAD['mass_g']['shell_pc']:.0f} g (the sums: {CAD['mass_g']['sums_shell_pc']:.0f} g)" in STUDY
    assert f"{CAD['mass_g']['hoops_steel']:.0f} g together" in STUDY
    assert "for the owner to decide" in STUDY
