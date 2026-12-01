"""CP-H7 (D-038): bench results are judged against the stages and feed the sums; an empty file changes nothing."""
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RV = ROOT / "product" / "rover"
sys.path.insert(0, str(RV))
import bench_results as BR  # noqa: E402

RES = json.loads((RV / "bench_2a_results.json").read_text(encoding="utf-8"))["results"]


def entry(step, value, unit=None, date="2026-12-20"):
    return {"step": step, "value": value, "unit": unit, "date": date, "by": "Test"}


def test_every_entry_names_a_step_with_its_unit():
    st = BR.ST.steps()
    for e in RES:
        assert e["step"] in st and {"value", "date", "by"} <= set(e)
        assert e.get("unit") == st[e["step"]]["unit"] or e["value"] in ("pass", "fail")


def test_judging():
    assert BR.judge(entry("S2.3", 4470, "counts"))[0] and not BR.judge(entry("S2.3", 4000, "counts"))[0]
    assert not BR.judge(entry("S2.3", 4470, "A"))[0] and not BR.judge(entry("S2.3", "lots", "counts"))[0]
    assert BR.judge(entry("S1.2", "pass"))[0] and not BR.judge(entry("S1.2", "fail"))[0]
    assert not BR.judge(entry("S9.9", 1))[0]


def test_gates_open_one_at_a_time_and_the_newest_reading_counts():
    first = [entry(r["id"], "pass" if r["unit"] is None else (r["lo"] + r["hi"]) / 2, r["unit"]) for r in BR.ST.stages()[0][3]]
    g = BR.report(first)["gates"]
    assert g[1]["passed"] and g[2]["open_to_start"] and not g[3]["open_to_start"]
    bad = BR.report(first + [entry("S1.2", "fail"), entry("S2.2", "pass")])["gates"]
    assert not bad[1]["passed"] and bad[2]["started_before_its_gate"]


def test_feeding_steps_are_measured_steps_of_the_plan():
    st = BR.ST.steps()
    for step, key in BR.OW.FEEDS.items():
        assert st[step]["unit"] and st[step]["feed"], step
        assert key in BR.FIRMWARE or key in BR.SUMS
    assert {s for s, r in st.items() if r["feed"]} == set(BR.OW.FEEDS)


CODE = """
import json, sys
sys.path[:0] = [r"{root}/sim", r"{root}/product/rover"]
import rover2_check as C, rover2_contact as K, e6_harness as H
m = C.cad_mass()
print(json.dumps({{"wheel": C.ASSUMPTIONS["wheel_g"], "mass": m["total_g"], "weighed": m.get("weighed"), "damper": K.dampers(),
                  "slope": H.SLOPE_A, "why": H.RULES["motor_slope_a"][1]}}))
"""


def sums(tmp_path, entries):
    f = tmp_path / "r.json"
    f.write_text(json.dumps({"results": entries}), encoding="utf-8")
    r = subprocess.run([sys.executable, "-c", CODE.format(root=ROOT.as_posix())], capture_output=True, text=True,
                       env=dict(os.environ, E6_BENCH_RESULTS=str(f)))
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


def test_an_empty_file_changes_nothing_and_measured_values_replace_the_assumed(tmp_path):
    e = sums(tmp_path, [])
    assert e["wheel"][1].startswith("Supplier-published") and e["weighed"] is None and "measured" not in e["damper"]
    x = sums(tmp_path, [entry("S8.2", 150, "g", "2026-12-19"), entry("S8.2", 180, "g"), entry("S8.1", 12.0, "kg"),
                        entry("S8.3", 2.0, "N.m.s/rad"), entry("S2.4", 5.0, "A")])
    assert x["wheel"][0] == 180 and x["wheel"][1].startswith("Owner (bench, 2026-12-20)") and "was 170" in x["wheel"][1]
    assert x["mass"] == 12000.0 and x["weighed"].startswith("Owner (bench")
    assert x["damper"]["chosen_nms_rad"] == 2.0 and x["damper"]["measured"].startswith("Owner (bench")
    assert x["slope"] < e["slope"] and "Owner (bench" in x["why"]
    k = sums(tmp_path, [dict(entry("S8.1", 12.0, "kg"), use=False)])
    assert k["mass"] == e["mass"]
