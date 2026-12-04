"""Costs here are ESTIMATED (supplier list prices on the dated row, assumed rates; see NOTICE.md).

CP-R3 (D-027): rover 2A's costed parts list (rover2_bom.csv): the parts cost of one robot.

    python product/rover/rover2_bom.py   -> product/rover/rover2_bom.json and a printed summary

Nothing is bought here: every line carries its source, date and evidence label (Supplier-published: a price seen on a
public listing; Assumption: not seen yet). Foreign prices use the exchange rates in RATES (Assumption).
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench_kit  # noqa: E402

BOM = HERE / "rover2_bom.csv"
RATES = {"RM per USD": (4.10, "Assumption: the rate bom.csv uses"), "RM per GBP": (5.50, "Assumption")}
BENCH_ONLY = "bench comparison"


def rows():
    with BOM.open(encoding="utf-8") as f:
        return list(csv.DictReader(f))


def run():
    lines = rows()
    for r in lines:
        r["total_rm"] = round(float(r["unit_rm"]) * int(r["qty"]), 2)
    robot = [r for r in lines if BENCH_ONLY not in r["item"]]
    bench = [r for r in lines if BENCH_ONLY in r["item"]]
    one = round(sum(r["total_rm"] for r in robot), 2)
    groups = {}
    for r in robot:
        groups[r["group"]] = round(groups.get(r["group"], 0.0) + r["total_rm"], 2)
    bench_rm = round(sum(r["total_rm"] for r in bench), 2)
    seen = round(sum(r["total_rm"] for r in robot if r["evidence"] == "Supplier-published"), 2)
    generic = sum(float(r["unit_rm"]) for r in bench) / max(1, len(bench)) * 6 if bench else None
    drive_now = groups.get("drive", 0.0)
    pololu = next(r for r in robot if r["item"].startswith("Gearmotor"))
    with_generic = round(one - pololu["total_rm"] + generic, 2) if generic else None
    return {"one_robot_parts_rm": one, "by_group_rm": groups, "bench_comparison_motors_rm": bench_rm,
            "bench_kit_rm": bench_kit.total(),
            "one_robot_parts_with_generic_motors_rm": with_generic,
            "cost_note": "Owner (2026-11-17): the cost is reported, not gated, while the concept is made to work",
            "price_seen_share": round(seen / one, 3),
            "motors_share_of_parts": round(groups.get("drive", 0) / one, 3),
            "rates": {k: {"value": v[0], "source": v[1]} for k, v in RATES.items()},
            "_note": "Estimated costs: prototype prices (1 robot, retail, mostly single units). Batch prices and "
                     "cheaper motors (if the bench comparison passes) would lower them."}


def main():
    res = run()
    (HERE / "rover2_bom.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
    print(json.dumps({k: v for k, v in res.items() if k != "rates"}, indent=1))


if __name__ == "__main__":
    main()
