"""Measured values from the owner's bench (CP-H7, D-038), fed back into the Explorer 6 sums.

product/rover/bench_2a_results.json holds one entry per measured step: {"step", "value", "unit", "date", "by"}.
The steps that feed a sum name a key (product/rover/bench_2a_stages.py); here the newest entry of that key replaces
the assumed value, labelled "Owner (bench, date)". With an empty results file nothing changes.
The environment variable E6_BENCH_RESULTS points the sums at another file (the tests).
"""
from __future__ import annotations

import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT = ROOT / "product" / "rover" / "bench_2a_results.json"
FEEDS = {                                                     # step id: key the sums ask for
    "S2.3": "counts_per_turn", "S2.4": "stall_current_a", "S3.3": "servo_us_per_deg", "S4.2": "stroke_s",
    "S8.1": "mass_kg", "S8.2": "wheel_mass_g", "S8.3": "damper_rate_nms_rad",
}


def results():
    p = Path(os.environ.get("E6_BENCH_RESULTS", DEFAULT))
    return json.loads(p.read_text(encoding="utf-8"))["results"] if p.exists() else []


def measured(key):
    """(value, label) of the newest entry that feeds this key and is inside its sane range, or None."""
    best = None
    for i, r in enumerate(results()):
        if FEEDS.get(r["step"]) == key and r.get("use", True) and (best is None or (r["date"], i) > best[0]):
            best = ((r["date"], i), r)
    if best is None:
        return None
    r = best[1]
    return float(r["value"]), f"Owner (bench, {r['date']}): step {r['step']}, by {r['by']}"


def value(key, default):
    m = measured(key)
    return m[0] if m else default


def replace(assumptions, names):
    """assumptions: {name: (value, label)}; names: {name: key}. Returns a copy with the measured ones swapped in."""
    out = dict(assumptions)
    for n, k in names.items():
        m = measured(k)
        if m:
            out[n] = (m[0], f"{m[1]} (was {assumptions[n][0]}: {assumptions[n][1]})")
    return out
