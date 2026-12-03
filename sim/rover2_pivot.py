"""CP-P2 (D-039) of product/rover/PLAN.md: Explorer 6 arm pivot sums the FEA does not cover.

    python sim/rover2_pivot.py   -> sim/out/rover2_pivot.json and a printed summary

1. Bearings: every CP-M1 arm case (both mass models, both sides), plus a side push on one wheel or on all three, gives
   a force and a moment in each hub. Two bearings 7 mm apart (rear and front hub; F688 at their own spacing in the
   bogie) carry the moment as a couple. Static margin = C0 / P0, P0 = max(Fr, 0.6 Fr + 0.5 Fa).
2. Tube: the same forces on the cantilevered 25 x 2 tube, bending at the clamp block's outer face, and its tilt.
3. Clamp: what the 20 mm post's slit clamp must hold (push along the tube and rocking), against two M4 pinch bolts.
4. Post screws: the same moment in the eight M3 screws (wall, floor, lip) as one bolt group.
5. Bogie bolt: bending at each step, and the flange's lift-off against the M10 nut's preload (CP-P1e).
6. Knee actuator pins and damper pins: cantilevers, bending at each step (CP-P1d).

Quasi-static at 3 g, first order. Bearing races, the tray wall's give and the bearings' own play are left out of 1
(the couple comes from statics, so they do not change it); play is added as tilt in 2.

PLC view: like checking the terminal and the gland, not only the cable: the plate passes, but the load must get in and
out through the small parts as well.
"""
from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("rover2_loads", ROOT / "sim" / "rover2_loads.py")
LD = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(LD)
C2, P = LD.C2, LD.P
G, GF = LD.G, LD.GF
STACK = LD.LAY["pivot_stack_y"]
POST = LD.LAY["pivot_post"]


def _stack(word):
    return next((a, b) for n, a, b in STACK if word in n)


BRG = P["pivot_bearing"]
Y_BLK = _stack("clamp block")
BBRG = P["bogie_bearing"]
BOLT = LD.LAY["bogie_bolt"]
KING = LD.LAY["kingpin"]
HUB_Y = {"rocker": sum(_stack("61905 bearings, rear")) / 2,
         "front_arm": sum(_stack("61905 bearings, front")) / 2,
         "bogie": sum(_stack("6201 bearings")) / 2}

RULE = {
    "bearing_margin_min": (1.5, "Owner (CP-P2, 2026-11-30): static margin at least 1.5 in every case"),
    "side_factor": LD.RULE["side_factor"],
    "pivot_c0_n": (BRG["c0_n"], "Supplier-published: 61905 at 4.6 kN, the top of the distributor listings; Owner (D-043): bought only from a maker whose own sheet says so"),
    "pivot_play_mm": (0.02, "Assumption: radial play of a CN thin-section 25 mm bearing, 5-20 um; the worst taken"),
    "bogie_c0_n": (BBRG["c0_n"], "Supplier-published: 6201-2Z (SKF, Schaeffler)"),
    "bogie_spacing_mm": (LD.LAY["bogie_bearings"]["spacing"], "Design (CAD): 6201 pair centres, 1 mm apart in the bogie "
                         "hub (D-043, CP-V3c)"),
    "bogie_bolt_allow_mpa": (415.0, "Design: yield / 2; Owner (D-043): titanium grade 5 (Ti-6Al-4V) bar, yield "
                             "830 MPa (Supplier-published typical, to be confirmed by the bar's certificate); "
                             "non-magnetic for the angle sensor's magnet on its end"),
    "bogie_nut_torque_nm": (17.0, "Design: M10 on the bogie bolt, 8500 N, 147 MPa in the thread"),
    "kingpin_c0_n": (P["bearing"]["c0_n"], "Supplier-published: 608 (catalogue value; check the maker's sheet)"),
    "kingpin_spacing_mm": (KING["spacing"], "Design (CAD): 608 pair centres, a 4 mm spacer between them (D-043)"),
    "kingpin_allow_mpa": (320.0, "Design: 8.8 as the least, yield 640 / 2; ISO 7379 bolts are 12.9 (Supplier-published)"),
    "kingpin_nut_torque_nm": (6.0, "Design: M6, 5000 N, 249 MPa in the thread; a thin 04 nut's proof load is 7.6 kN"),
    "wide_c0_n": (4300.0, "Supplier-published: 61905 25 x 42 x 9, 4.3-4.6 kN in distributor listings, the lowest taken"),
    "tube_allow_mpa": (120.0, "Design (D-035): 6061-T6 tube, 240 / 2 MPa"),
    "pinch_bolts": (POST["pinch_bolts"], "Design (CAD): M4 x 40 across the post's slit"),
    "pinch_torque_nm": (2.0, "Assumption: M4 A2-70 in an aluminium thread, 13.7 mm engaged (2500 N, 63 % of proof)"),
    "nut_factor": (0.2, "Assumption: dry steel screw in aluminium"),
    "mu_clamp": (0.15, "Assumption: clean aluminium on aluminium, the low end"),
    "bore_play_mm": (0.10, "Assumption: the tube 25 mm as drawn in a bore made to fit it; the gap the clamp must close"),
    "screw_allow_n": (1130.0, "Supplier-published: A2-70 proof 450 MPa x 5.03 mm2 (M3) / 2 (Design)"),
    "screw_shear_allow_n": (680.0, "Calculated: 0.6 x the same (floor and lip screws, in shear)"),
    "pin_allow_mpa": (250.0, "Design: yield / 2; Assumption: C45 cold-drawn bar (EN 10277 C45+C), yield 500 MPa, to be "
                             "confirmed by the bar's certificate"),
    "thread_shear_mpa": (0.6 * 276 / 2, "Calculated: 6061-T6 block thread, 0.6 x yield / 2"),
}
R = {k: v[0] for k, v in RULE.items()}


def hub_couple(f, m, point_y, hub_y, spacing_mm):
    """Force (N) and moment (N.m) at point_y -> the two bearings' radial forces and the axial force at the hub."""
    d = (point_y - hub_y) / 1000.0                             # the force acts d outboard of the hub's middle
    mx, mz = m[0] + d * f[2], m[2] - d * f[0]
    s = spacing_mm / 1000.0
    fr = [math.hypot(f[0] / 2 - k * mz / s, f[2] / 2 + k * mx / s) for k in (1, -1)]
    return {"fr_n": max(fr), "fa_n": abs(f[1]), "moment_nm": math.hypot(mx, mz), "m": (mx, 0.0, mz)}


def p0(fr, fa):
    return max(fr, 0.6 * fr + 0.5 * fa)                        # ISO 76, radial ball bearing, single row


def centres_needed(sp, point_y, hub_y, c0):
    """Bearing centres (mm) for the owner's margin under this load; the load is not moved."""
    f, m = LD.v_scale(sp["force_n"], -1), LD.v_scale(sp["moment_nm"], -1)
    s = 2.0
    while s < 120.0:
        h = hub_couple(f, m, point_y, hub_y, s)
        if c0 / p0(h["fr_n"], h["fa_n"]) >= R["bearing_margin_min"]:
            return round(s, 1)
        s += 0.1
    return None


def side_sets():
    """Which wheels get the extra side push (share of their own vertical load), signs out (+) and in (-)."""
    out = {"as listed": {}}
    for sg, w in ((1.0, "out"), (-1.0, "in")):
        for c in "RMF":
            out[f"wheel {c} pushed {w}"] = {c: sg}
        out[f"all three pushed {w}"] = {c: sg for c in "RMF"}
    return out


def all_cases():
    """-> rows: case, side, mass model, side push, the two arms' and the bogie's hub loads (in the part's frame)."""
    rows = []
    for lumped in (False, True):
        LD.LUMPED["on"] = lumped
        for name, (h, sx_deg, sy_deg) in C2.cases().items():
            c = LD.CONTACT["cases"][name]
            if not c["ok"]:
                continue
            al, be = math.radians(sx_deg), math.radians(sy_deg)
            kx, ky = math.tan(al), math.tan(be)
            g_w = [-math.sin(al) * math.cos(be), -math.sin(be), -math.cos(al) * math.cos(be)]
            poses = {"left": C2.side_pose(*h[:3]), "right": C2.side_pose(*h[3:])}
            theta = (poses["left"]["psi"] + poses["right"]["psi"]) / 2
            for s, i0, sg in (("left", 0, 1.0), ("right", 3, -1.0)):
                base = {cc: LD.v_scale([kx * n, sg * ky * n, n], GF) for cc, n in zip("RMF", c["loads_n"][i0:i0 + 3])}
                for push, d in side_sets().items():
                    wf = {cc: [f[0], f[1] + d.get(cc, 0.0) * R["side_factor"] * f[2], f[2]] for cc, f in base.items()}
                    gw = [g_w[0], sg * g_w[1], g_w[2]]
                    fb = LD.arm_free_bodies(poses[s], wf, gw, theta)
                    rows.append({"case": name, "side": s, "model": "masses at the body" if lumped
                                 else "masses where they are", "push": push, "fb": fb})
    LD.LUMPED["on"] = False
    return rows


def post_screws(mx, mz, fy):
    """The eight M3 screws as one rigid group (every screw as stiff along y): their y forces hold the moments about x and
    z and the push along the tube. Wall screws are pulled or leaned on, floor and lip screws are sheared. The tray's own
    give is left to the FEA. Worst: |fy| taken with the worse sign."""
    pts = [(*q, "wall") for q in POST["wall_pts"]] + [(*q, "floor_lip") for q in POST["floor_pts"] + POST["lip_pts"]]
    a = np.array([[1.0, x, z] for x, z, _ in pts])
    k = a.T @ a
    worst = {"wall": 0.0, "floor_lip": 0.0}
    for sg in (1, -1):                                          # a y force at (x, z): Mx = -z Fy, Mz = x Fy
        f = a @ np.linalg.solve(k, np.array([sg * fy, mz * 1000.0, -mx * 1000.0]))
        for v, (_, _, w) in zip(f, pts):
            worst[w] = max(worst[w], abs(float(v)))
    return worst


def bogie_bolt(rows, groups):
    """The bogie hub's force and moment carried along the cantilevered bolt: bending at each step, and at the flange
    against the nut's preload on the flange ring's core radius (outer edge lifts first)."""
    od, hd = BOLT["flange_d"], BOLT["hole_d"]
    preload = R["bogie_nut_torque_nm"] / (R["nut_factor"] * hd / 1000.0)
    lift = preload * (od ** 2 + hd ** 2) / (8 * od) / 1000.0
    secs, worst = BOLT["sections"] + [["flange face", BOLT["flange_y"], None]], {}
    for g, keep in groups.items():
        for r in filter(keep, rows):
            sp = r["fb"]["bogie"]["support"]
            f, m, y0 = sp["force_n"], sp["moment_nm"], sp["point_mm"][1]
            for nm, y, d in secs:
                mom = math.hypot(m[0] + (y0 - y) / 1000.0 * f[2], m[2] - (y0 - y) / 1000.0 * f[0])
                if nm not in worst or mom > worst[nm]["moment_nm"]:
                    worst[nm] = {"moment_nm": mom, "d": d, "case": f"{r['case']} / {r['side']} / {r['push']} / {r['model']}"}
    out = {}
    for nm, w in worst.items():
        o = {"moment_nm": round(w["moment_nm"], 2), "case": w["case"]}
        if w["d"]:
            sig = w["moment_nm"] * 32000.0 / math.pi / w["d"] ** 3
            o.update(stress_mpa=round(sig, 1), ok=sig <= R["bogie_bolt_allow_mpa"])
        else:
            o.update(preload_n=round(preload), lift_off_nm=round(lift, 1), margin=round(lift / w["moment_nm"], 2),
                     ok=lift >= w["moment_nm"])
            # the flange bends as a ring: the moment's line load at 0.85 of its radius, carried to the 12 mm shaft's edge
            ra, rs = 0.85 * od / 2, BOLT["sections"][0][2] / 2
            q = w["moment_nm"] * 1000.0 / math.pi / ra ** 2
            sig = 6 * q * (ra - rs) * ra / rs / BOLT["flange_t"] ** 2
            out["flange bending"] = {"stress_mpa": round(sig, 1), "ok": sig <= R["bogie_bolt_allow_mpa"]}
        out[nm] = o
    return out


def kingpin_bolt(f, m):
    """The same corner load at the knuckle's top face: the 8 mm shoulder in bending, and the M6 nut's preload on the
    12 mm bottom spacer against lift-off."""
    dz = (LD.Z_SEAT - KING["face_z"]) / 1000.0                  # the load is given at the bearings' middle
    mom = math.hypot(m[0] - dz * f[1], m[1] + dz * f[0])
    sig = mom * 32000.0 / math.pi / KING["d"] ** 3
    preload = R["kingpin_nut_torque_nm"] / (R["nut_factor"] * KING["thread"] / 1000.0)
    od, hd = KING["spacer_d"], KING["d"]
    lift = preload * (od ** 2 + hd ** 2) / (8 * od) / 1000.0
    return {"moment_nm": round(mom, 2), "shoulder_mpa": round(sig, 1), "shoulder_ok": sig <= R["kingpin_allow_mpa"],
            "preload_n": round(preload), "lift_off_nm": round(lift, 2), "lift_off_margin": round(lift / mom, 2) if mom > 0 else None,
            "lift_off_ok": lift >= mom}


def pins():
    """Bending of the cantilevered pins at each section, load at the eye's middle (the eye's support there neglected)."""
    env = json.loads((LD.OUT / "rover2_loads.json").read_text(encoding="utf-8"))["envelope"]
    ks, out = LD.LAY["knee_pin_sections"], {}
    f = env["actuator_design_n"]
    for side in ("rear", "front"):
        for nm, y, d in ks[side]:
            sig = f * (ks["load_y"] - y) * 32 / math.pi / d ** 3
            out[f"{side} knee pin, {nm}"] = {"force_n": f, "arm_mm": round(ks["load_y"] - y, 2), "d_mm": d,
                                             "stress_mpa": round(sig, 1), "ok": sig <= R["pin_allow_mpa"]}
    fd = env["damper_moment_nm"] * 1000.0 / P["damper_arm_mm"]
    arm = ks["load_y"] - LD.LAY["front_arm_y"] - LD.AT
    sig = fd * arm * 32 / math.pi / 4.0 ** 3
    out["damper top pin, 4 mm at the front arm"] = {"force_n": round(fd, 1), "arm_mm": round(arm, 2), "d_mm": 4.0,
                                                    "stress_mpa": round(sig, 1), "ok": sig <= R["pin_allow_mpa"]}
    arm = LD.Y_BOGIE - 1.5 - ks["load_y"]                       # CP-P1e: the bottom pin, at its flange on the bogie plate
    sig = fd * arm * 32 / math.pi / 4.0 ** 3
    out["damper bottom pin, 4 mm at the bogie plate"] = {"force_n": round(fd, 1), "arm_mm": round(arm, 2), "d_mm": 4.0,
                                                         "stress_mpa": round(sig, 1), "ok": sig <= R["pin_allow_mpa"]}
    return out


def run(write=True):
    hubs = {"rear": ("rocker", BRG["B"], R["pivot_c0_n"]), "front": ("front_arm", BRG["B"] + P["pivot_gaps"]["front_mid"], R["pivot_c0_n"]),
            "bogie": ("bogie", R["bogie_spacing_mm"], R["bogie_c0_n"])}
    groups = {"masses where they are, no push": lambda r: r["push"] == "as listed" and "where" in r["model"],
              "masses at the body, no push": lambda r: r["push"] == "as listed" and "body" in r["model"],
              "masses where they are, one wheel pushed sideways":
                  lambda r: r["push"].startswith("wheel") and "where" in r["model"],
              "masses at the body, one wheel pushed sideways":
                  lambda r: r["push"].startswith("wheel") and "body" in r["model"],
              "masses where they are, all three pushed sideways":
                  lambda r: r["push"].startswith("all") and "where" in r["model"],
              "masses at the body, all three pushed sideways":
                  lambda r: r["push"].startswith("all") and "body" in r["model"]}
    rows = all_cases()
    bearings = {}
    for hub, (part, spacing, c0) in hubs.items():
        bearings[hub] = {}
        for g, keep in groups.items():
            worst = None
            for r in filter(keep, rows):
                sp = r["fb"][part]["support"]
                py = sp["point_mm"][1]
                hc = hub_couple(LD.v_scale(sp["force_n"], -1), LD.v_scale(sp["moment_nm"], -1), py,
                                HUB_Y.get(part, py), spacing)
                p = p0(hc["fr_n"], hc["fa_n"])
                if worst is None or p > worst["p0_n"]:
                    worst = {"p0_n": round(p, 1), "fr_n": round(hc["fr_n"], 1), "fa_n": round(hc["fa_n"], 1),
                             "moment_nm": round(hc["moment_nm"], 2), "margin": round(c0 / p, 2),
                             "ok": c0 / p >= R["bearing_margin_min"],
                             "case": f"{r['case']} / {r['side']} / {r['push']}",
                             "centres_needed_mm": centres_needed(sp, py, HUB_Y[part], c0),
                             "centres_needed_61905_mm": centres_needed(sp, py, HUB_Y[part], R["wide_c0_n"])}
            bearings[hub][g] = worst
    # the steering kingpins: the corner cases of CP-M1 (one wheel at a time, every mass at the body)
    kp = None
    for c, cs in LD.corner_cases()["corners"].items():
        for name, v in cs.items():
            f, m = v["head"]["loads"][0]["force_n"], v["head"]["loads"][0]["moment_nm"]
            fr = math.hypot(m[0], m[1]) / R["kingpin_spacing_mm"] * 1000.0 + math.hypot(f[0], f[1]) / 2
            p = p0(fr, abs(f[2]))
            if kp is None or p > kp["p0_n"]:
                kp = {"p0_n": round(p, 1), "moment_nm": round(math.hypot(m[0], m[1]), 2),
                      "margin": round(R["kingpin_c0_n"] / p, 2), "ok": R["kingpin_c0_n"] / p >= R["bearing_margin_min"],
                      "case": f"{c} / {name}",
                      "pin": kingpin_bolt(f, m)}
    bearings["kingpin"] = {"corner cases": kp}
    # the tube, clamp and screws: both arms together
    od, bore = P["pivot_shaft"]["od"], P["pivot_shaft"]["od"] - 2 * P["pivot_shaft"]["wall"]
    inertia = math.pi / 64 * (od ** 4 - bore ** 4)
    y0, ym, blen = Y_BLK[1], sum(Y_BLK) / 2, Y_BLK[1] - Y_BLK[0]
    e_mod = LD.MATERIALS["6061-T6"]["e_gpa"] * 1000.0
    preload = R["pinch_torque_nm"] / (R["nut_factor"] * POST["pinch_d"] / 1000.0)
    h0, h1 = POST["hinge_z"]                                    # the hinge over the bore, jaw side; pinch bolts (CAD)
    piv = {"hinge_z": (h0 + h1) / 2, "bolt_z": POST["pinch_z"], "t": h1 - h0}
    # closing the bore's play bends the hinge: M = E I theta / L (L: the ring's half, about 40 mm)
    lever = piv["hinge_z"] - piv["bolt_z"]
    lost = e_mod * (blen * 12.5 ** 3 / 12) * (R["bore_play_mm"] / lever) / 40.0 / lever
    net = R["pinch_bolts"] * preload - lost
    squeeze = net * lever / piv["hinge_z"]
    grip = 2 * R["mu_clamp"] * squeeze                          # two half shells, each pressed with the squeeze
    rock_hold = squeeze * blen / 3.0 / 1000.0
    hold_2 = squeeze / 3.0 / 1000.0                            # N.m per mm of clamp length
    hinge_n = squeeze - net                                     # tension in the hinge
    out = {}
    for g, keep in groups.items():
        t = {"moment_nm": 0.0}
        ax = 0.0
        for r in filter(keep, rows):
            bi = r["fb"]["body_in"]
            mf = mm = [0.0, 0.0, 0.0]
            fy = 0.0
            for l in (bi["stub_shaft_rear"], bi["stub_shaft_front"]):
                pt = l["point_mm"]
                mf = LD.v_add(mf, l["moment_nm"], LD.moment(pt, (0.0, y0, LD.Z_ROCK), l["force_n"]))
                mm = LD.v_add(mm, l["moment_nm"], LD.moment(pt, (0.0, ym, LD.Z_ROCK), l["force_n"]))
                fy += l["force_n"][1]
            ax = max(ax, abs(fy))
            m_f, m_m = math.hypot(mf[0], mf[2]), math.hypot(mm[0], mm[2])
            if m_f > t["moment_nm"]:
                t = {"moment_nm": m_f, "at_block_mid_nm": m_m, "mx_mid": mm[0], "mz_mid": mm[2],
                     "case": f"{r['case']} / {r['side']} / {r['push']}"}
        sig = t["moment_nm"] * 1000.0 * od / 2 / inertia
        # cantilever tilt at the front hub: the whole moment taken as constant to the front hub (conservative)
        tilt = t["moment_nm"] * 1000.0 * (HUB_Y["front_arm"] - y0) / (e_mod * inertia)
        sc = post_screws(t["mx_mid"], t["mz_mid"], ax)
        out[g] = {"moment_at_block_face_nm": round(t["moment_nm"], 2), "case": t["case"],
                  "tube_stress_mpa": round(sig, 1), "tube_ok": sig <= R["tube_allow_mpa"],
                  "tube_tilt_mrad": round(tilt * 1000, 2),
                  "axial_n": round(ax, 1), "axial_grip_margin": round(grip / ax, 1) if ax > 0 else None,
                  "rocking_nm": round(t["at_block_mid_nm"], 2),
                  "rocking_margin": round(rock_hold / t["at_block_mid_nm"], 2),
                  "clamp_ok": rock_hold >= t["at_block_mid_nm"] and (ax == 0 or grip >= 1.5 * ax),
                  "clamp_length_needed_mm": round(t["at_block_mid_nm"] / hold_2, 1),
                  "socket_pressure_mpa": round(6 * t["at_block_mid_nm"] * 1000.0 / (od * blen ** 2), 1),
                  "screw_n": round(sc["wall"], 0), "floor_lip_screw_n": round(sc["floor_lip"], 0),
                  "screw_ok": sc["wall"] <= R["screw_allow_n"] and sc["floor_lip"] <= R["screw_shear_allow_n"]}
    res = {"_label": "Calculated, first order, quasi-static at 3 g (CP-M1 cases); inputs labelled in 'rules'",
           "rules": {k: {"value": v[0], "source": v[1]} for k, v in RULE.items()},
           "hub_centres_y_mm": HUB_Y, "bearing_spacing_mm": BRG["B"], "bearings": bearings,
           "clamp": {"preload_n": round(preload), "lost_closing_the_bore_n": round(lost), "squeeze_n": round(squeeze),
                     "axial_grip_n": round(grip), "rocking_hold_nm": round(rock_hold, 2), "block_thickness_mm": blen,
                     "hinge_stress_mpa": round(hinge_n / (piv["t"] * blen), 1),
                     "_note": "rocking_hold: the clamp's squeeze spread evenly along its length; above it one edge of "
                              "the bore lifts off and the tube rocks in the clamp (not breakage: play and fretting)"},
           "tube_and_clamp": out, "bogie_bolt": bogie_bolt(rows, groups), "pins": pins(),
           "play_tilt_mrad": round(R["pivot_play_mm"] / BRG["B"] * 1000, 2)}
    if write:
        (LD.OUT / "rover2_pivot.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
    return res


if __name__ == "__main__":
    r = run()
    for hub, gs in r["bearings"].items():
        for g, w in gs.items():
            print(f"{hub:7s} {g:52s} P0 {w['p0_n']:7.1f} N  M {w['moment_nm']:5.2f} N.m  margin "
                  f"{w['margin']:5.2f}  {'ok' if w['ok'] else 'FAIL'}  ({w['case']}) need "
                  f"{w.get('centres_needed_mm')} / 61905 {w.get('centres_needed_61905_mm')} mm")
    print("clamp", r["clamp"])
    for g, w in r["tube_and_clamp"].items():
        print(g, w)
    print("kingpin bolt", r["bearings"]["kingpin"]["corner cases"]["pin"])
    for k, v in {**r["bogie_bolt"], **r["pins"]}.items():
        print(k, v)
    print("play tilt", r["play_tilt_mrad"], "mrad")
