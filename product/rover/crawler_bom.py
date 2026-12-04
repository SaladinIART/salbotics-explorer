"""Costs here are ESTIMATED (supplier list prices on the dated row, assumed rates; see NOTICE.md).

CP-B2 (D-032): crawler 2B's costed parts list (crawler_bom.csv): the parts cost of one crawler. Nothing is
bought; the cost is reported, not gated.

    python product/rover/crawler_bom.py   -> crawler_bom.json
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def rows():
    with (HERE / "crawler_bom.csv").open(encoding="utf-8") as f:
        return list(csv.DictReader(f))


def run():
    rs = rows()
    for r in rs:
        r["total_rm"] = round(float(r["unit_rm"]) * int(r["qty"]), 2)
    one = round(sum(r["total_rm"] for r in rs), 2)
    seen = round(sum(r["total_rm"] for r in rs if r["evidence"] == "Supplier-published"), 2)
    groups = {}
    for r in rs:
        groups[r["group"]] = round(groups.get(r["group"], 0) + r["total_rm"], 2)
    return {"one_crawler_rm": one, "by_group_rm": groups, "price_seen_share": round(seen / one, 3),
            "_note": "Estimated costs, reported, not gated (owner, as rover 2A); prototype single-unit prices"}, rs


def main():
    res, rs = run()
    (HERE / "crawler_bom.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
