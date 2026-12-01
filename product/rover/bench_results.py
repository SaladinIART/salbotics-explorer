"""CP-H7 (D-038): the owner's bench results against the stages, and what they change in the sums.

    python product/rover/bench_results.py            -> pass / fail of every entry, gates, what feeds back
    python product/rover/bench_results.py --rerun    then re-runs the sums with the measured values (not the CAD)
    python product/rover/bench_results.py --add S2.3 4470 counts 2026-12-20 Owner    adds an entry

An entry: {"step": "S2.3", "value": 4470, "unit": "counts", "date": "2026-12-20", "by": "Owner"}; a looked-at step has
"value": "pass" or "fail". Set "use": false to keep a reading out of the sums. With an empty file nothing changes.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "sim"))
import bench_2a_stages as ST  # noqa: E402
import bench_owner as OW  # noqa: E402

FILE = OW.DEFAULT
CHAIN = ["sim/rover2_check.py", "sim/rover2_contact.py", "sim/rover2_loads.py", "sim/rover2_pivot.py", "sim/rover2_check.py",
         "product/rover/e6_harness.py", "product/rover/bench_sheets.py", "product/rover/bench_kit.py"]
FIRMWARE = {"counts_per_turn": "counts per wheel turn in Config: {v:.0f}", "servo_us_per_deg": "servo scale in drive_core.h: {v:.2f} us a deg",
            "stroke_s": "`kstroke {ms:.0f}` (saved)"}
SUMS = {"mass_kg": "robot mass: rover2_check and rover2_contact. The part loads (rover2_loads, rover2_pivot, the FEA) take the CAD's mass: set "
               "wiring_g so the CAD total matches, rebuild, rerun",
        "wheel_mass_g": "wheel mass: rover2_check; the CAD takes it at its next build", "damper_rate_nms_rad": "damper rate: rover2_contact; the CAD's "
        "label at its next build", "stall_current_a": "motor current at a load: e6_harness"}


def judge(entry, steps=None):
    """-> (ok, note). A measured step compares with its range; a looked-at step takes pass / fail."""
    s = (steps or ST.steps()).get(entry["step"])
    if s is None:
        return False, "no such step"
    missing = [k for k in ("value", "date", "by") if k not in entry]
    if missing:
        return False, "entry without " + ", ".join(missing)
    if s["unit"] is None:
        return entry["value"] == "pass", "looked at"
    if entry.get("unit") != s["unit"]:
        return False, f"unit {entry.get('unit')!r}, the step is in {s['unit']}"
    try:
        v = float(entry["value"])
    except (TypeError, ValueError):
        return False, "not a number"
    return s["lo"] <= v <= s["hi"], f"{v:g} {s['unit']} (pass {s['lo']:g} to {s['hi']:g})"


def report(entries):
    steps = ST.steps()
    out = {"rows": [], "gates": {}, "feeds": []}
    best = {}
    for e in entries:
        ok, note = judge(e, steps)
        out["rows"].append({**e, "ok": ok, "note": note})
        best[e["step"]] = ok                                  # the newest reading of a step counts
    before = True
    for n, title, _, rows in ST.stages():
        done = sum(r["id"] in best for r in rows)
        passed = all(best.get(r["id"]) for r in rows)
        out["gates"][n] = {"title": title, "rows": len(rows), "entered": done, "passed": passed, "open_to_start": before,
                           "started_before_its_gate": done > 0 and not before}
        before = before and passed
    for key in dict.fromkeys(OW.FEEDS.values()):
        m = OW.measured(key)
        if m:
            t = FIRMWARE.get(key)
            out["feeds"].append({"key": key, "value": m[0], "label": m[1],
                                 "where": "set in the firmware: " + t.format(v=m[0], ms=m[0] * 1000) if t else "in the sums: " + SUMS[key]})
    return out


def add(argv):
    step, value, unit, date, by = argv
    d = json.loads(FILE.read_text(encoding="utf-8"))
    e = {"step": step, "value": value if value in ("pass", "fail") else float(value), "unit": unit, "date": date, "by": by}
    d["results"].append(e)
    FILE.write_text(json.dumps(d, indent=1) + "\n", encoding="utf-8")
    print("added", e, judge(e))


def rerun():
    for s in CHAIN:
        r = subprocess.run([sys.executable, str(ROOT / s)], cwd=ROOT, capture_output=True, text=True, env=dict(os.environ))
        print(("ok   " if r.returncode == 0 else "FAIL ") + s)
        if r.returncode:
            print(r.stderr[-800:])
            return 1
    return 0


def main():
    if sys.argv[1:2] == ["--add"]:
        return add(sys.argv[2:])
    r = report(OW.results())
    for x in r["rows"]:
        print(("PASS" if x["ok"] else "FAIL"), x["step"], x["note"])
    for n, g in r["gates"].items():
        print(f"stage {n} {g['title']}: {g['entered']} of {g['rows']} entered, {'PASSED' if g['passed'] else 'open'}"
              + (" (started before the gate before it passed)" if g["started_before_its_gate"] else ""))
    for f in r["feeds"]:
        print("feeds back:", f["key"], f["value"], "|", f["label"], "|", f["where"])
    return rerun() if "--rerun" in sys.argv else 0


if __name__ == "__main__":
    sys.exit(main())
