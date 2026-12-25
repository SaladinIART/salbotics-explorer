"""Bench-day test sheets for the owner's hands-on checkpoints, written from the CAD and the sums so the expected
values never drift from the design.

    python product/rover/bench_sheets.py   -> BENCH_2A.md (CP-R12), BENCH_2A_STAGES.md (CP-H5) and BENCH_2B.md
                                             (CP-B4, CP-B5)

Each row: what to check, how, the expected value with its source, an empty "measured" cell, the pass rule, and
(where it applies) the firmware number to send back. Internal sheets: they may use internal names.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench_2a_stages as ST  # noqa: E402

ROOT = HERE.parents[1]


def j(*p):
    return json.loads((ROOT.joinpath(*p)).read_text(encoding="utf-8"))


CAD2 = j("cad", "rover", "out", "rover2_checks.json")
SIZE = j("sim", "out", "rover2_check.json")
CON = j("sim", "out", "rover2_contact.json")
ADH = j("sim", "out", "crawler_adhesion.json")
DRV = j("sim", "out", "crawler_drive.json")
CRW = j("cad", "rover", "out", "crawler_checks.json")
HDR = ["| # | Check | How | Expected (source) | Measured | Pass when | Send back |", "|---|---|---|---|---|---|---|"]


def table(rows):
    out = list(HDR)
    for i, r in enumerate(rows, 1):
        out.append(f"| {i} | " + " | ".join(r[:3]) + " | | " + " | ".join(r[3:]) + " |")
    return out


def sheet_2a():
    m = CAD2["mass"]["total_g"] / 1000
    load = CON["cases"]["flat"]["loads_n"][0]
    kl = CAD2["knee_lift"]
    d = CAD2["damper"]["length_range_mm"]
    fx, h = 0.260, CAD2["layout_mm"]["wheel_y"] / 1000
    spin_f = math.degrees(math.atan2(fx, h))
    spin_r = math.degrees(math.atan2(0.230, h))
    top = 75.0 / 6.0 * 7.2 * 0.85 / 60 * math.pi * 0.130
    mc = SIZE["drive"]["choice"]                              # D-037: the slope rule (c) on the 37D 70:1
    rows = [
        ["Mass", "weigh the finished rover", f"{m:.2f} kg (Calculated, CP-R7 CAD)", "within 10 %", "the mass, for the sums"],
        ["Wheel loads, flat", "a kitchen scale under each wheel in turn, the others on equal blocks",
         f"{load} N each (Calculated, CP-R2)", "each within 20 % of the mean", ""],
        ["Motor directions and encoders", "`test` with the wheels in the air (the six-wheel self-test)",
         "12 of 12 checks pass (each wheel 40 rpm forward and backward, the others still)",
         "12 of 12", "any wheel the test calls reversed: its wiring, or a sign in drive board main.cpp"],
        ["Encoder counts", "turn a wheel one turn by hand, read `status` counts", "4480 counts (Supplier-published: 64 CPR x 70:1)",
         "within 2 %", "counts per turn (Config)"],
        ["Servo centres and scale", "`vel 0.01 0` (straight), then `vel 0 0.01` (spin); measure each corner with a protractor",
         "0 deg straight; spin about " + f"{spin_f:.0f} deg front, {spin_r:.0f} deg rear (Calculated)",
         "within 3 deg", "`ctrim` for each corner (saved); the us per deg if off"],
        ["Steering lock", "`drive 20 -60 2000` (left), `drive 20 60 2000` (right)", "front corner inside the turn at 60 deg (Owner, D-028)", "no rubbing at 60 deg", ""],
        ["Angle sensors at rest", "`status` on a flat floor", "bar and bogies 0 deg after the zero is set",
         "steady within 0.5 deg", "`azero` on the flat floor (saved)"],
        ["Knee stroke time", "`knee down` then `knee up`, stopwatch", "6.25 s full stroke (Supplier-published, L16 8 mm/s)",
         "within 15 %", "`kstroke` with the time in ms (saved)"],
        ["Knee lift", "`knee up` / `knee down` from `knee drive`, measure the floor height at the pivots",
         f"+{kl['raise']['pivot_height_change_mm']} / {kl['lower']['pivot_height_change_mm']} mm (Calculated, CP-R7)",
         "within 5 mm", ""],
        ["Damper travel", "lift a front wheel to the bogie stop each way; measure the damper eye to eye",
         f"{d[0]}-{d[1]} mm (Calculated, CP-R7)", "never bottoms out", ""],
        ["Top speed", "`drive 100 0` over 3 m, stopwatch", f"about {top:.2f} m/s (Calculated, firmware cap)",
         "within 15 %", ""],
        ["150 mm kerb", "`go 60` straight at a 150 mm kerb", "climbs; every wheel stays loaded (Calculated, CP-R1/R2)",
         "climbs without lifting a wheel", ""],
        ["20 deg slope heat (5 min)", "on a 20 deg ramp, drive up and back (`drive 30 0`, then `drive -30 0`) for 5 "
         "minutes without a rest; then an IR thermometer on each motor can",
         f"slope load {mc['slope_kgcm']} of {mc['cont_kgcm']} kg.cm continuous per wheel (Calculated / "
         "Supplier-published, D-037)", "every motor can under 60 C (Assumption: warm, not too hot to hold); no "
         "gearbox noise", "the six can temperatures and the pack current"],
        ["Speed loop", "`wstep 60 3000` on the floor, log", "settles within 0.3 s (Assumption gains)",
         "no overshoot over 15 %", "`bpid kp ki` (saved)"],
        ["Link watchdog", "unplug J18 while driving", "wheels brake within 0.1 s; `drive board not answering`",
         "brakes", ""],
        ["Pack low", "bench supply into J1, lower it", "warning 10.2 V, cut-off 9.6 V (3.4 / 3.2 V a cell)",
         "motors stop at the cut-off", ""],
        ["Run time", "drive a mixed course until the warning", f"about {SIZE['battery']['run_time_h']} h (Calculated, CP-R1)",
         "over half of it", ""],
        ["Inchworm", "beach it on soft sand, let the recovery run to try 3",
         "about 6 cm a cycle, 4 cycles (Calculated, CP-R10)", "gains over 2 cm in 2 cycles", "the roll speed if they fight"],
    ]
    return "\n".join(["# Bench sheet: rover 2A (CP-R12)", "",
                      "Generated by `product/rover/bench_sheets.py` from the CAD and the sums; do not edit by hand. Fill "
                      "the Measured column, then send the numbers in the last column back so the firmware and the sums "
                      "can be updated.", "", *table(rows), ""])


def sheet_2b():
    g = ADH["magnet"]["pull_at_gap_n"]
    w = DRV["wheels"]
    rig = [
        ["Pull at 3 mm, 2 mm steel", "plastic shims, spring scale, pull straight off", f"{g['3 mm']} N (Calculated, CP-W1)",
         "record", "the pull"],
        ["Pull at 5 mm, 2 mm steel", "as above", f"{g['5 mm']} N (Calculated, CP-W1)",
         f"over {CRW['peel_with_cad_mass']['need_n']} N (the drawn crawler's need)", "the pull"],
        ["Pull at 8 mm, 2 mm steel", "as above", f"{g['8 mm']} N (Calculated, CP-W1)", "record", "the pull"],
        ["Pull at 5 mm, 5 mm steel", "as above", f"{ADH['magnet']['pull_on_5mm_steel_n']} N (Calculated, CP-W1)",
         "record", "the pull"],
        ["Leakage refit", "the 5 mm reading over the sums", "1.0 (the sums assume 60 % leakage)", "record",
         "the ratio (crawler_adhesion.py leakage)"],
    ]
    build = [
        ["Mass", "weigh it", f"{CRW['mass']['total_g']:.0f} g (Calculated, CP-B1)", "under 1,200 g", "the mass"],
        ["Magnet gap", "a 5 mm drill shank under the magnets", "5 mm (Owner, CP-W1)", "the shank passes, 6 mm does not", ""],
        ["Hold, motors off", "place it nose up on the wall", "stays (sliding safety factor 2.5 by the sums)", "stays", ""],
        ["Climb", "`go 50`", "climbs 50 cm", "within 5 %", ""],
        ["Weld", "drive over a 3 mm weld bead", f"crosses; the pull dips to about {w['pull_on_weld_n']} N (Calculated)",
         "crosses without stopping", ""],
        ["Turn on the spot", "`turn 90` nose up", f"turns (ratio {w['turn_ratio']} of the grip, Calculated)", "turns", ""],
        ["Down speed", "nose down, `go 30`", "half speed (firmware)", "about half", ""],
        ["No module", "unplug the module lead, `go 10`", "refuses: `no adhesion module`", "refuses", ""],
        ["Slide stop", "on the tether, wet the wall below it", "stops within 0.1 s of sliding (firmware)", "stops", ""],
        ["Tether catch", "drop it 0.3 m onto the tether from a held position", f"peak about {ADH['tether']['catch_peak_n']} N",
         "the line and the knot hold", ""],
    ]
    return "\n".join(["# Bench sheet: crawler 2B (CP-B4 rig, CP-B5 build)", "",
                      "Generated by `product/rover/bench_sheets.py` from the CAD and the sums; do not edit by hand.", "",
                      "## CP-B4: magnet pull rig", "", *table(rig), "", "## CP-B5: build and wall test", "", *table(build),
                      ""])


def main():
    (HERE / "BENCH_2A.md").write_text(sheet_2a(), encoding="utf-8")
    (HERE / "BENCH_2B.md").write_text(sheet_2b(), encoding="utf-8")
    (HERE / "BENCH_2A_STAGES.md").write_text(ST.sheet(), encoding="utf-8")
    print("wrote BENCH_2A.md, BENCH_2A_STAGES.md and BENCH_2B.md")


if __name__ == "__main__":
    main()
