"""Costs here are ESTIMATED (supplier list prices on the dated row, assumed rates; see NOTICE.md).

CP-R3 (D-027): rover 2A's costed parts list (rover2_bom.csv) against the [removed] budget and the [removed] rule.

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
BUDGET_RM = None            # Owner (2026-11-17, after CP-R11): no budget limit while the concept is made to work;
                            # cost is cut later (was 6,000, 9,000 D-027, 9,800 D-029, 20,000)
RIGS_RM = bench_kit.total()  # CP-H6: the bench kit and rigs (was RM 600, Assumption CP-R1); one kit for both robots
SHIPPING_RM = "[removed]"         # Assumption (CP-R1): shipping and re-cuts
SPARES_RM = "[removed]"           # Design: spares (servos, a driver, re-cut plates)
MARGIN = "[removed]"               # the kit's [removed] rule: price >= parts / (1 - 0.30)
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
    common = {"bench comparison motors": bench_rm, "tools, test rigs and jigs": RIGS_RM,
              "shipping and re-cuts": SHIPPING_RM}
    plans = {"two rovers (owner, 2026-11-15)": {"parts for the prototype": one, "second rover": one, **common},
             "one rover and spares": {"parts for the prototype": one, **common}}
    for k in plans:
        plans[k]["spares (servos, a driver, re-cut plates)"] = SPARES_RM
    plans = {k: {**v, "total_rm": round(sum(v.values()), 2)} for k, v in plans.items()}
    plan = plans["two rovers (owner, 2026-11-15)"]
    total = plan["total_rm"]
    seen = round(sum(r["total_rm"] for r in robot if r["evidence"] == "Supplier-published"), 2)
    generic = sum(float(r["unit_rm"]) for r in bench) / max(1, len(bench)) * 6 if bench else None
    drive_now = groups.get("drive", 0.0)
    pololu = next(r for r in robot if r["item"].startswith("Gearmotor"))
    with_generic = round(one - pololu["total_rm"] + generic, 2) if generic else None
    return {"one_robot_parts_rm": one, "by_group_rm": groups, "plans_rm": plans, "plan_rm": plan, "plan_total_rm": total,
            "two_rovers_fit": None if BUDGET_RM is None else plans["two rovers (owner, 2026-11-15)"]["total_rm"] <= BUDGET_RM,
            "one_robot_parts_with_generic_motors_rm": with_generic,
            "floor_price_with_generic_motors_rm": round(with_generic / (1 - MARGIN), 2) if with_generic else None,
            "budget_rm": BUDGET_RM, "within_budget": None if BUDGET_RM is None else total <= BUDGET_RM,
            "budget_note": "Owner (2026-11-17): no limit during the concept stage; the cost is reported, not gated",
            "price_seen_share": round(seen / one, 3),
            "floor_price_30pct_rule_rm": round(one / (1 - MARGIN), 2),
            "motors_share_of_parts": round(groups.get("drive", 0) / one, 3),
            "rates": {k: {"value": v[0], "source": v[1]} for k, v in RATES.items()},
            "_note": "Prototype prices (1 robot, retail, mostly single units). The floor price uses them; batch "
                     "prices, cheaper motors (if the bench comparison passes) and the aluminium sheet and plate quotes "
                     "(CP-R11) will lower it."}


def main():
    res = run()
    (HERE / "rover2_bom.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
    print(json.dumps({k: v for k, v in res.items() if k != "rates"}, indent=1))


if __name__ == "__main__":
    main()
