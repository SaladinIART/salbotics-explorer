"""The figures people quote first must be today's (SWOT of 2026-12-29). Found on that day: a cost and a bearing margin in the
technical report that the sums had left behind weeks ago. History (tables of dates, "was 11.98 kg") is not checked."""
import importlib.util
import json
import re
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
R = ROOT / "product" / "rover"
load = lambda p: json.loads((ROOT / p).read_text(encoding="utf-8"))
CHECK, BOM, PIVOT = load("sim/out/rover2_check.json"), load("product/rover/rover2_bom.json"), load("sim/out/rover2_pivot.json")
KG = CHECK["mass"]["total_g"] / 1000
RM = BOM["one_robot_parts_rm"]
REAR = min(c["margin"] for c in PIVOT["bearings"]["rear"].values())

# page, the sentence around the figure (one group = the figure), today's value, how far the page may round it
FIGURES = [
    ("README.md", r"Current CAD mass about ([\d.]+) kg", KG, 0.05),
    ("product/rover/E6_TECHNICAL_REPORT.md", r"\| Mass \| ([\d.]+) kg", KG, 0.005),
    ("product/rover/E6_TECHNICAL_REPORT.md", r"six-wheel rover, ([\d.]+) kg", KG, 0.005),
    ("product/rover/E6_TECHNICAL_REPORT.md", r"Run time \| about ([\d.]+) h", CHECK["battery"]["run_time_h"], 0.05),
    ("product/rover/E6_TECHNICAL_REPORT.md", r"Tips over at \| ([\d.]+) deg", CHECK["tipping"]["lowest_deg"], 0.05),
    ("product/rover/E6_TECHNICAL_REPORT.md", r"Parts cost, one robot \| about RM ([\d,]+)", RM, 5),
    ("product/rover/E6_TECHNICAL_REPORT.md", r"bearing margin ([\d.]+) against a rule of 1\.5", REAR, 0.005),
    ("product/rover/STAGE2_STATUS.md", r"Explorer 6 mass \| ([\d.]+) kg", KG, 0.005),
    ("product/rover/E6_SAFETY.md", r"The robot: ([\d.]+) kg", KG, 0.005),
    ("product/rover/E6_STEPS.md", r"whole robot costs about RM ([\d,]+)", RM, 5),
    ("product/rover/E6_STEPS.md", r"seen for (\d+) % of it", BOM["price_seen_share"] * 100, 0.6),
    ("product/rover/E6_STEPS.md", r"\| Explorer 6 \| about US\$([\d,]+)", RM / 4.10, 30),
]


@pytest.mark.parametrize("page, words, now, room", FIGURES, ids=[f"{p.split('/')[-1]}: {w[:28]}" for p, w, _, _ in FIGURES])
def test_the_figure_is_todays(page, words, now, room):
    text = (ROOT / page).read_text(encoding="utf-8")
    found = re.findall(words, text)
    assert found, f"{page}: the sentence is gone; change this list with it"
    for f in found:
        assert float(f.replace(",", "")) == pytest.approx(now, abs=room), f"{page} says {f}, the sums say {now:.2f}"


def test_the_step_costs_come_from_the_parts_list():
    import csv
    price = {r["item"]: float(r["unit_rm"]) for r in csv.DictReader((R / "rover2_bom.csv").open(encoding="utf-8"))}
    one = lambda word: next(v for k, v in price.items() if word in k)
    text = (R / "E6_STEPS.md").read_text(encoding="utf-8")
    grip = (R / "BENCH_GRIP.md").read_text(encoding="utf-8")
    need = sum(float(x) for x in re.findall(r"^\|[^|]+\| ([\d.]+) \|", grip.split("## How")[0], re.M))
    assert f"| about {need:.0f}, delivery" in text and f"About RM {need:.0f} and delivery" in grip   # one wheel and a luggage scale
    parts = one("37D 70:1") + one("Cytron MDD3A") + one("Raspberry Pi Pico") + 35
    assert f"about {parts + 235:.0f} more" in text


def test_the_uncertainty_page_is_current_and_its_ranges_hold_todays_values(tmp_path):
    np = pytest.importorskip("numpy")
    sys.path.insert(0, str(ROOT / "sim"))
    import e6_uncertainty as U
    o = U.run()
    assert U.page(o) == U.PAGE.read_text(encoding="utf-8")
    assert all(o["at_nominal"].values()) and all(v[0] <= v[1] <= v[2] for v in U.INPUTS.values())
    assert o["nominal_hours"] == CHECK["battery"]["run_time_h"] and o["nominal_rear_margin"] == pytest.approx(REAR, abs=0.005)
    # by hand: only grip decides a yes or no that is a plain threshold on it, so it settles nearly everything
    x = np.random.default_rng(1).random(20_000)
    assert U.share(x, x > 0.3) > 0.9 and U.share(np.random.default_rng(2).random(20_000), x > 0.3) < 0.01


def test_no_motor_climbs_the_kerb_below_the_least_grip():
    pytest.importorskip("numpy")
    sys.path.insert(0, str(ROOT / "sim"))
    import e6_uncertainty as U
    o = json.loads(U.OUT.read_text(encoding="utf-8"))
    res, g, _ = U.base()
    zc = res["mass"]["com_z_mm"] / 1000
    can = lambda mu: all(U.K.climbable(g, 0.15, w, zc, mu, 0.5)[0] for w in (0, 1, 2))
    assert can(o["least_kerb_grip"] + 0.02) and not can(o["least_kerb_grip"] - 0.02)
    page = (R / "BENCH_GRIP.md").read_text(encoding="utf-8")
    assert f"below a grip of about {o['least_kerb_grip']}" in page
    for grip in (0.65, o["least_kerb_grip"], 0.50):                    # the pull to read on the scale, with 2 kg on the wheel
        assert f"{2 * grip:.2f}" in page.split("## What the numbers mean")[1]


def test_start_checks_the_same_versions_as_the_project():
    spec = importlib.util.spec_from_file_location("start", ROOT / "start.py")
    S = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(S)
    wants = (ROOT / "base_station" / "requirements.txt").read_text(encoding="utf-8")
    assert S.NEEDS[0] in wants and S.NEEDS[1] in (ROOT / ".github/workflows/firmware.yml").read_text(encoding="utf-8")
    with pytest.raises(SystemExit, match="no scene"):
        S.main(["moon"])
    demo = (ROOT / "sim/sil/demo.py").read_text(encoding="utf-8")
    assert all(f'"{s}"' in demo for s in S.SCENES)
