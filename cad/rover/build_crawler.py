"""Crawler 2B CAD (CP-B1, D-027 / D-032): the light magnetic wall crawler, drawn and checked.

    "D:/Program Files/FreeCAD 1.1/bin/python.exe" cad/rover/build_crawler.py
Reads sim/out/crawler_adhesion.json (CP-W1: the magnet plate, the forces) and sim/out/crawler_drive.json (CP-W2: the
wheels). Writes cad/rover/out/crawler.FCStd / crawler.step, crawler_checks.json, and the flat patterns
crawler_plate_flat.dxf and crawler_keeper_flat.dxf in out/quote2/.

Frame: the wall is the plane z = 0 (steel), z points out of the wall, x is "forward" (up the wall when climbing), y
left. Owner (D-032): four 60 mm wheels on N20 gearmotors, skid steering; the CP-W1 magnet plate in a 120 x 80 mm
belly bay at a 5 mm gap; a 3 mm aluminium 5052 chassis plate (non-magnetic: the keeper is the only steel near the
magnet; stainless A2 screws there); the kit's ESP32-S3 carrier with its two MDD3A on top; the 2S pack under the
plate; 200 g payload (a camera) at the front. Concept CAD: screws and wires are not drawn (their holes are).
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import FreeCAD as App
import Part

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / "out"
QOUT = OUT / "quote2"
sys.path.insert(0, str(HERE))
import quote_pack as QP  # noqa: E402

V = App.Vector
ADH = json.loads((ROOT / "sim" / "out" / "crawler_adhesion.json").read_text(encoding="utf-8"))
DRV = json.loads((ROOT / "sim" / "out" / "crawler_drive.json").read_text(encoding="utf-8"))
MAG = ADH["magnet"]

IN = {
    "wheel_d_mm": (DRV["wheels"]["wheel_d_mm"], "Calculated (CP-W2): climbs the 3 mm weld"),
    "wheel_w_mm": (25.0, "Assumption: 60 mm rubber robot wheel about 25 mm wide"),
    "wheelbase_mm": (ADH["inputs"]["wheelbase_mm"]["value"], "Assumption (CP-W1)"),
    "track_mm": (DRV["inputs"]["track_width_mm"]["value"], "Assumption (CP-W2): wheel centres left to right"),
    "gap_mm": (ADH["inputs"]["gap_mm"]["value"], "Owner (CP-W1): magnet 5 mm off the wall"),
    "plate": ({"t": 3.0, "l": 220.0, "w": 120.0}, "Owner (CP-B1): 3 mm aluminium 5052 plate; size Design"),
    "plate_gap_mm": (2.0, "Design: chassis plate 2 mm above the motors"),
    "n20": ({"w": 12.0, "h": 10.0, "len": 34.0, "shaft_d": 3.0, "mass_g": 12.0},
            "Supplier-published: N20 gearmotor with encoder, 12 x 10 mm, about 34 mm long with the encoder"),
    "bay_mm": (ADH["recommendation"]["module_bay"]["size_mm"], "Calculated (CP-W1)"),
    "magnet": ({"w": MAG["pole_w_mm"], "l": MAG["pole_l_mm"], "t": MAG["magnet_t_mm"], "between": 15.0,
                "keeper_t": 5.0, "mass_g": MAG["mass_g"]}, "Calculated (CP-W1): two N52 blocks on a steel keeper"),
    "carrier": ({"l": 160.0, "w": 106.0, "t": 1.6, "standoff": 6.0, "stack_h": 30.0, "mass_g": 150.0},
                "Design (kit carrier PCB 160 x 106 mm, product/rover/pcb); ESP32 and two MDD3A on it 30 mm tall; "
                "mass Assumption (CP-R1 brain)"),
    "pack": ({"l": 77.0, "w": 41.0, "h": 20.0, "mass_g": 107.0},
             "Assumption: 2S holder of two 18650 cells (2 x 46 g + 15 g); on a tray over the carrier (under the plate the "
             "module holder fills the bay)"),
    "payload": ({"l": 40.0, "w": 40.0, "h": 30.0, "mass_g": 200.0}, "Owner (CP-W1): 200 g for a camera"),
    "wheel_g": (DRV["inputs"]["wheel_g"]["value"], "Assumption (CP-W2)"),
    "bracket_g": (DRV["inputs"]["bracket_g"]["value"], "Assumption (CP-W2)"),
    "wiring_g": (60.0, "Assumption: wires, screws, standoffs"),
    "alu_density": (2.70, "Supplier-published"),
    "steel_density": (7.85, "Supplier-published"),
    "clear_min_mm": (2.0, "Design: at least 2 mm between parts (nothing moves against anything but the wheels)"),
    "seam_mm": (DRV["inputs"]["seam_mm"]["value"], "Owner (CP-W2): a 3 mm weld"),
    "mass_limit_g": (ADH["inputs"]["mass_kg"]["value"] * 1000, "Owner (CP-W1): about 1.2 kg"),
}
P = {k: v[0] for k, v in IN.items()}
R = P["wheel_d_mm"] / 2
ZAX = R                                                         # axle height off the wall
N20 = P["n20"]
PL = P["plate"]
Z_PLATE = ZAX + N20["h"] / 2 + P["plate_gap_mm"]                # plate underside
XA = P["wheelbase_mm"] / 2
YW = P["track_mm"] / 2
M3 = 3.2


def box(x0, y0, z0, dx, dy, dz):
    return Part.makeBox(dx, dy, dz, V(x0, y0, z0))


def cyl(p, axis, r, h):
    return Part.makeCylinder(r, h, V(*p), V(*axis))


# ---------------------------------------------------------------- parts
def wheels_and_motors():
    out = {}
    for tag, sx in (("F", 1), ("R", -1)):
        for side, sy in (("L", 1), ("Rt", -1)):
            x = sx * XA
            y_in = sy * (YW - P["wheel_w_mm"] / 2)
            out[f"wheel_{tag}{side}"] = cyl((x, sy * (YW - P["wheel_w_mm"] / 2), ZAX), (0, sy, 0), R, P["wheel_w_mm"])
            y0 = y_in - sy * 2.0                               # motor face 2 mm inboard of the wheel (hub)
            y1 = y0 - sy * N20["len"]
            out[f"motor_{tag}{side}"] = box(x - N20["w"] / 2, min(y0, y1), ZAX - N20["h"] / 2, N20["w"], N20["len"],
                                            N20["h"])
            out[f"bracket_{tag}{side}"] = box(x - N20["w"] / 2 - 2, min(y0, y1) + 4, ZAX + N20["h"] / 2,
                                              N20["w"] + 4, 16.0, P["plate_gap_mm"])
    return out


def plate():
    s = box(-PL["l"] / 2, -PL["w"] / 2, Z_PLATE, PL["l"], PL["w"], PL["t"])
    bx, by = P["bay_mm"]
    # bay window for the module's spacers and the magnet; two lightening windows over the pack and in the rear
    cuts = [box(-bx / 2 + 10, -by / 2 + 10, Z_PLATE - 1, bx - 20, by - 20, PL["t"] + 2)]
    cuts += [box(-100, -30, Z_PLATE - 1, 40, 60, PL["t"] + 2)]
    for x, y, d in plate_holes():
        cuts.append(cyl((x, y, Z_PLATE - 1), (0, 0, 1), d / 2, PL["t"] + 2))
    return s.cut(cuts)


def plate_holes():
    bx, by = P["bay_mm"]
    h = [(sx * (bx / 2 - 5), sy * (by / 2 - 5), M3) for sx in (-1, 1) for sy in (-1, 1)]            # module bay
    h += [(sx * XA + dx, sy * (YW - P["wheel_w_mm"] / 2 - 2 - N20["len"] + 12), M3) for sx in (-1, 1)
          for sy in (-1, 1) for dx in (-9.0, 9.0)]                                                   # motor brackets
    h += [(x, sy * 40.0, M3) for x in (-60.0, 80.0) for sy in (-1, 1)]                               # carrier standoffs
    h += [(100.0, sy * 15.0, M3) for sy in (-1, 1)]                                                  # payload mount
    return h


def magnet_module():
    m = P["magnet"]
    z0 = P["gap_mm"]
    # poles along x, the strip m["w"] wide across y; keeper on top
    keeper_l = 2 * m["l"] + m["between"]
    out = {"magnet_a": box(-keeper_l / 2, -m["w"] / 2, z0, m["l"], m["w"], m["t"]),
           "magnet_b": box(keeper_l / 2 - m["l"], -m["w"] / 2, z0, m["l"], m["w"], m["t"]),
           "keeper": box(-keeper_l / 2, -m["w"] / 2, z0 + m["t"], keeper_l, m["w"], m["keeper_t"])}
    bx, by = P["bay_mm"]
    z_top = z0 + m["t"] + m["keeper_t"]
    out["module_holder"] = box(-bx / 2, -by / 2, z_top, bx, by, 3.0).cut(
        [cyl((sx * (bx / 2 - 5), sy * (by / 2 - 5), z_top - 1), (0, 0, 1), M3 / 2, 5) for sx in (-1, 1) for sy in (-1, 1)])
    out["module_spacers"] = Part.makeCompound([cyl((sx * (bx / 2 - 5), sy * (by / 2 - 5), z_top + 3.0), (0, 0, 1), 2.75,
                                                   Z_PLATE - z_top - 3.0) for sx in (-1, 1) for sy in (-1, 1)])
    return out, keeper_l


def top_parts():
    c = P["carrier"]
    z = Z_PLATE + PL["t"] + c["standoff"]
    out = {"carrier": box(-c["l"] / 2 + 10, -c["w"] / 2, z, c["l"], c["w"], c["t"]),
           "carrier_stack": box(-c["l"] / 2 + 20, -c["w"] / 2 + 8, z + c["t"], c["l"] - 30, c["w"] - 16, c["stack_h"])}
    pk = P["pack"]
    z_stack = z + c["t"] + c["stack_h"] + 2
    out["pack"] = box(-60.0, -pk["w"] / 2, z_stack, pk["l"], pk["w"], pk["h"])   # on a printed tray over the stack
    pl = P["payload"]
    out["payload"] = box(PL["l"] / 2 - pl["l"], -pl["w"] / 2, z + c["t"] + c["stack_h"] + 2, pl["l"], pl["w"], pl["h"])
    return out


# ---------------------------------------------------------------- checks
def clashes(parts, allow=()):
    names = list(parts)
    hit = {}
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if (a, b) in allow or (b, a) in allow:
                continue
            if not parts[a].BoundBox.intersect(parts[b].BoundBox):
                continue
            v = parts[a].common(parts[b]).Volume
            if v > 1e-2:
                hit[f"{a}/{b}"] = round(v, 2)
    return hit


def weld_sweep(parts):
    """A 3 mm weld bead (10 mm wide) across the wall, swept under the crawler standing flat: nothing but the wheels may
    touch it, and the smallest clearance is reported (the module sits lowest)."""
    worst, hits = 1e9, []
    for x in range(-110, 111, 10):
        bead = box(x - 5, -100, 0, 10, 200, P["seam_mm"])
        for n, s in parts.items():
            if n.startswith("wheel"):
                continue
            d = s.distToShape(bead)[0]
            worst = min(worst, d)
            if d < 1e-6:
                hits.append((x, n))
    return round(worst, 2), hits


DENS = {"plate": "alu", "module_holder": "alu", "keeper": "steel"}
BOUGHT = {"wheel": P["wheel_g"], "motor": N20["mass_g"], "bracket": P["bracket_g"], "carrier": P["carrier"]["mass_g"],
          "carrier_stack": 0.0, "pack": P["pack"]["mass_g"], "payload": P["payload"]["mass_g"],
          "module_spacers": 8.0}


def masses(parts):
    tot, mz, mx = 0.0, 0.0, 0.0
    by = {}
    m = P["magnet"]
    mag_each = m["w"] * m["l"] * m["t"] / 1000 * 7.5
    for n, s in parts.items():
        if n.startswith("magnet_"):
            g = mag_each
        elif n in DENS:
            g = s.Volume / 1000 * (P["alu_density"] if DENS[n] == "alu" else P["steel_density"])
        else:
            g = next(v for k, v in sorted(BOUGHT.items(), key=lambda kv: -len(kv[0])) if n.startswith(k))
        c = s.BoundBox.Center
        tot, mz, mx = tot + g, mz + g * c.z, mx + g * c.x
        key = n.rstrip("LRFt").rstrip("_") if n.startswith(("wheel", "motor", "bracket")) else n
        by[key] = round(by.get(key, 0.0) + g, 1)
    tot += P["wiring_g"]
    mz += P["wiring_g"] * (Z_PLATE + 10)
    return {"total_g": round(tot, 1), "com_off_wall_mm": round(mz / tot, 1), "com_x_mm": round(mx / tot, 1),
            "by_part_g": by, "wiring_g": P["wiring_g"]}


def peel_check(ms):
    """CP-W1's peel sum with the CAD's mass and centre (it assumed 1.2 kg, 45 mm off the wall)."""
    i = ADH["inputs"]
    W = ms["total_g"] / 1000 * 9.81
    h, L = ms["com_off_wall_mm"] / 1000, P["wheelbase_mm"] / 1000
    slide = i["sf_slide"]["value"] * W / i["grip_mu"]["value"]
    peel = i["sf_peel"]["value"] * (W * h + i["tether_tug_n"]["value"] * L) / (L / 2)
    need = max(slide, peel)
    return {"slide_n": round(slide, 1), "peel_n": round(peel, 1), "need_n": round(need, 1),
            "magnet_pull_n": MAG["pull_n"], "ok": MAG["pull_n"] >= need}


# ---------------------------------------------------------------- flats
def flats(keeper_l):
    QOUT.mkdir(parents=True, exist_ok=True)
    d = QP.Dxf()
    hl, hw = PL["l"] / 2, PL["w"] / 2
    d.polygon([(-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw)])
    bx, by = P["bay_mm"]
    d.polygon([(-bx / 2 + 10, -by / 2 + 10), (bx / 2 - 10, -by / 2 + 10), (bx / 2 - 10, by / 2 - 10),
               (-bx / 2 + 10, by / 2 - 10)])
    d.polygon([(-100, -30), (-60, -30), (-60, 30), (-100, 30)])
    holes = plate_holes()
    for x, y, dd in holes:
        d.circle((x, y), dd / 2)
    d.write(QOUT / "crawler_plate_flat.dxf")
    edge = min(min(hl - abs(x), hw - abs(y)) - dd / 2 for x, y, dd in holes)
    win = min(min(abs(abs(x) - (bx / 2 - 10)), abs(abs(y) - (by / 2 - 10))) - dd / 2 for x, y, dd in holes
              if abs(x) < bx / 2 and abs(y) < by / 2)
    k = QP.Dxf()
    m = P["magnet"]
    k.polygon([(-keeper_l / 2, -m["w"] / 2), (keeper_l / 2, -m["w"] / 2), (keeper_l / 2, m["w"] / 2),
               (-keeper_l / 2, m["w"] / 2)])
    k.write(QOUT / "crawler_keeper_flat.dxf")
    return {"crawler_plate": {"material": "3 mm aluminium 5052", "qty": 1, "flat_mm": [PL["l"], PL["w"]],
                              "holes": len(holes), "min_hole_to_edge_mm": round(edge, 2),
                              "min_hole_to_window_mm": round(win, 2), "ok": edge >= PL["t"] and win >= PL["t"]},
            "crawler_keeper": {"material": f"{m['keeper_t']:.0f} mm mild steel", "qty": 1,
                               "flat_mm": [keeper_l, m["w"]], "holes": 0, "ok": True,
                               "note": "the magnets are glued on; the keeper bolts to the module holder"}}


def main():
    OUT.mkdir(exist_ok=True)
    parts = {}
    parts.update(wheels_and_motors())
    parts["plate"] = plate()
    mod, keeper_l = magnet_module()
    parts.update(mod)
    parts.update(top_parts())
    allow = {("module_holder", "module_spacers"), ("module_spacers", "plate"), ("carrier", "carrier_stack"),
             ("keeper", "module_holder"), ("magnet_a", "keeper"), ("magnet_b", "keeper")}
    allow |= {(f"bracket_{t}", f"motor_{t}") for t in ("FL", "FRt", "RL", "RRt")}
    allow |= {(f"bracket_{t}", "plate") for t in ("FL", "FRt", "RL", "RRt")}
    hit = clashes(parts, allow)
    gaps = {
        "magnet_to_wall_mm": round(min(parts["magnet_a"].BoundBox.ZMin, parts["magnet_b"].BoundBox.ZMin), 2),
        "module_to_motors_mm": round(min(parts["module_holder"].distToShape(parts[f"motor_{t}"])[0]
                                         for t in ("FL", "FRt", "RL", "RRt")), 2),
        "pack_to_payload_mm": round(parts["pack"].distToShape(parts["payload"])[0], 2),
        "plate_to_wheels_mm": round(min(parts["plate"].distToShape(parts[f"wheel_{t}"])[0]
                                        for t in ("FL", "FRt", "RL", "RRt")), 2),
    }
    weld_gap, weld_hits = weld_sweep(parts)
    ms = masses(parts)
    peel = peel_check(ms)
    fl = flats(keeper_l)
    bb = Part.makeCompound(list(parts.values())).BoundBox
    rule = P["clear_min_mm"]
    checks = {
        "no_clash": not hit,
        "clearances_ok": all(v >= rule for k, v in gaps.items() if k != "magnet_to_wall_mm"),
        "magnet_gap_is_the_design_gap": abs(gaps["magnet_to_wall_mm"] - P["gap_mm"]) < 0.01,
        "weld_passes_under": not weld_hits and weld_gap > 0,
        "mass_within_limit": ms["total_g"] <= P["mass_limit_g"],
        "magnet_holds_the_cad_crawler": peel["ok"],
        "flats_ok": all(f["ok"] for f in fl.values()),
    }
    res = {"inputs": {k: {"value": v[0], "source": v[1]} for k, v in IN.items()},
           "layout_mm": {"overall_mm": [round(bb.XLength, 1), round(bb.YLength, 1), round(bb.ZLength, 1)],
                         "plate_z": Z_PLATE, "axle_z": ZAX},
           "clashes": hit, "gaps_mm": gaps, "weld": {"min_gap_mm": weld_gap, "hits": weld_hits},
           "mass": ms, "peel_with_cad_mass": peel, "flats": fl, "checks": checks, "all_ok": all(checks.values())}
    (OUT / "crawler_checks.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
    doc = App.newDocument("crawler")
    for n, s in parts.items():
        doc.addObject("Part::Feature", n).Shape = s
    doc.recompute()
    doc.saveAs(str(OUT / "crawler.FCStd"))
    Part.export(list(doc.Objects), str(OUT / "crawler.step"))
    kind = {"wheel": "130 mm wheel", "motor": "Wheel motor", "bracket": "Standoffs", "plate": "Deck",
            "magnet": "Knee actuator (L16)", "keeper": "Body tray", "module": "Front arm", "carrier": "Drive board",
            "pack": "Motor battery pack", "payload": "Angle sensor cap"}
    pm = {n: {"stage": 1, "kind": next(v for k, v in kind.items() if n.startswith(k)), "joint": None} for n in parts}
    (OUT / "crawler_parts_map.json").write_text(json.dumps(pm, indent=0), encoding="utf-8")
    print(json.dumps({k: res[k] for k in ("layout_mm", "clashes", "gaps_mm", "weld", "mass", "peel_with_cad_mass",
                                          "checks")}, indent=1))


if __name__ == "__main__":
    main()
