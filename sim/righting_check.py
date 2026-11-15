"""CP-T3 of product/rover/PLAN.md: can a rounded "turtle shell" make the off-road robot roll back onto its wheels?

    python sim/righting_check.py   -> sim/out/righting_check.json and a printed summary

The idea (a turtle, or a roly-poly toy): a body resting on the ground settles where its centre of mass is lowest.
Take the robot's cross-section seen from the front (Y-Z), roll it through 360 deg about its long axis, and work out
how high the centre of mass sits for every side it could lie on. Every local minimum of that height is a pose it
can rest in; a shape that rights itself has only one: on its wheels.

    h(phi) = the largest (point - CoM) . d over the outline, d = the robot-frame direction pointing at the ground
    phi = 0 on its wheels, 90 on its left side, 180 on its roof

What it answers:
1. Today (the box deck cover): where it can rest (wheels, sides, roof) and how far the CoM must rise to roll back.
2. A rounded shell (an arc of radius R about a centre zc above the ground), as a full shell or as two roll hoops:
   which (zc, R) leave the wheels as the only rest pose, still true with the CoM 5 mm off in any direction;
   the lowest such shape, its mass, and what it does to the tipping angles.

Static only (the robot settles slowly, rolls without sliding); rolling end over end (nose or tail) is not modelled.
PLC view: like checking a tank's float switch can only settle in one position, before building it.

Every input is labelled in ASSUMPTIONS; every output is Calculated.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "sim" / "out"
CAD = json.loads((ROOT / "cad" / "rover" / "out" / "offroad_checks.json").read_text(encoding="utf-8"))
OFF = json.loads((OUT / "offroad_check.json").read_text(encoding="utf-8"))

ASSUMPTIONS = {
    # --- from the off-road CAD (cad/rover/build_offroad.py, robot frame, tyres on the ground) ---
    "mass_g": (CAD["mass_g"]["total"], "Calculated (CAD): the off-road robot with its box deck cover"),
    "com_y_mm": (CAD["com_mm"][1], "Calculated (CAD)"),
    "com_z_mm": (CAD["com_mm"][2], "Calculated (CAD)"),
    "cover_mass_g": (CAD["mass_g"]["deck_cover"], "Calculated (CAD): 1 mm steel box cover"),
    "cover_top_mm": (CAD["deck_cover_top_mm"], "Calculated (CAD)"),
    "cover_half_width_mm": (72.0, "Design: COVER hw in build_offroad.py"),
    "cover_height_mm": (CAD["flats"]["deck_cover"]["bent_outside_mm"][2], "Calculated (CAD)"),
    "cover_length_mm": (CAD["flats"]["deck_cover"]["bent_outside_mm"][0], "Calculated (CAD)"),
    "tyre_outer_y_mm": (CAD["width_mm"] / 2, "Calculated (CAD): half the robot's width"),
    "tyre_width_mm": (40.0, "Assumption: 100 mm hobby tyre, 40 mm wide (build_offroad.py)"),
    "tyre_d_mm": (100.0, "Owner: 100 mm tyres"),
    "body_half_width_mm": (82.0, "Design: bottom plate half width (rover.json)"),
    "deck_top_mm": (105.5, "Calculated (CAD): deck at 56 + 30 + 2 mm, lifted 17.5 mm"),
    "hoop_x_mm": (75.0, "Design: one hoop over each axle (axle_x)"),
    # --- shell and hoop materials ---
    "steel_density": (7.85, "Supplier-published: mild steel 7.85 g/cm3 (rover.json)"),
    "petg_density": (1.27, "Supplier-published: PETG filament datasheets, about 1.27 g/cm3"),
    "pc_density": (1.20, "Supplier-published: polycarbonate sheet, about 1.20 g/cm3"),
    "shell_t_steel_mm": (1.0, "Design: the same 1 mm sheet as the box cover"),
    "shell_t_petg_mm": (2.0, "Assumption: 2 mm printed PETG, in segments that bolt together"),
    "shell_t_pc_mm": (1.5, "Assumption: 1.5 mm polycarbonate, rolled cold or thermoformed"),
    "hoop_bar_mm": ((12.0, 2.0), "Assumption: 12 x 2 mm steel flat bar, bent round a former"),
    "hoop_mounts_g": (95.0, "Calculated (CAD, build_shell.py): 4 struts of 12 x 2 mm steel, 89 g, plus bolts (Assumption)"),
    "shell_mounts_g": (90.0, "Calculated (CAD, build_shell.py): 4 struts of 12 x 2 mm steel, 83 g, plus bolts (Assumption)"),
    # --- the check's margins ---
    "shell_low_mm": (30.0, "Design: the shell's lowest edge at least 30 mm up (the body's ground clearance is 27.5)"),
    "clear_mm": (5.0, "Design: the shell or hoop clears the tyres and the cover by 5 mm"),
    "com_error_mm": (5.0, "Assumption: the real CoM may sit 5 mm off the CAD's in any direction (cables, packs)"),
    "phi_step_deg": (0.5, "Design: the outline is rolled in 0.25 deg steps"),
}
A = {k: v[0] for k, v in ASSUMPTIONS.items()}


# ---------------------------------------------------------------- outline and rest poses
def rect(y0, y1, z0, z1):
    return [(y0, z0), (y1, z0), (y1, z1), (y0, z1)]


def base_outline() -> list[tuple[float, float]]:
    """The robot without its cover, seen from the front: the 4 tyres (2 per side, same outline) and the body."""
    yo, tw, d = A["tyre_outer_y_mm"], A["tyre_width_mm"], A["tyre_d_mm"]
    pts = []
    for s in (1, -1):
        pts += rect(s * (yo - tw), s * yo, 0.0, d)
    b = A["body_half_width_mm"]
    pts += rect(-b, b, CAD["ground_clearance_mm"]["lowest_body_part"], A["deck_top_mm"])
    return pts


def box_cover() -> list[tuple[float, float]]:
    hw, top = A["cover_half_width_mm"], A["cover_top_mm"]
    return rect(-hw, hw, top - A["cover_height_mm"], top)


def arc(zc, r, beta=0.0):
    """The shell's outline: a circle's arc over the robot, from `beta` deg below the centre's level on one side, over
    the top, to the same on the other (beta > 0: the shell wraps down round the tyres like a turtle's): its two end
    points and the exact arc."""
    a0, a1 = -math.radians(beta), math.pi + math.radians(beta)
    ends = [(r * math.cos(a), zc + r * math.sin(a)) for a in (a0, a1)]
    return ends + [("arc", zc, r, beta)]


def arc_len_and_cz(zc, r, beta):
    """Length (mm) and centroid height (mm) of that arc (half-angle a about the vertical: centroid r sin(a) / a)."""
    a = math.pi / 2 + math.radians(beta)
    return 2 * a * r, zc + r * math.sin(a) / a


def heights(pts, com):
    """CoM height for every pose, phi = 0 .. 360 deg. `pts` holds outline points and exact arcs ("arc", zc, r, beta):
    an arc touches the ground at its own point in direction d if d lies within its span, else at an end (the end
    points are in the list too), so it is not cut into flat facets that would each hold the robot a little."""
    step = A["phi_step_deg"]
    plain = [q for q in pts if q[0] != "arc"]
    arcs = [q for q in pts if q[0] == "arc"]
    out = []
    for k in range(int(round(360 / step))):
        ph = math.radians(k * step)
        dy, dz = math.sin(ph), -math.cos(ph)
        h = max((y - com[0]) * dy + (z - com[1]) * dz for y, z in plain)
        for _, zc, r, beta in arcs:
            ang = math.degrees(math.atan2(dz, dy)) % 360          # where on the circle d points
            if ang <= 180 + beta or ang >= 360 - beta:
                h = max(h, (0.0 - com[0]) * dy + (zc - com[1]) * dz + r)
        out.append(h)
    return out


def pose_name(phi):
    p = phi % 360
    if p < 30 or p > 330:
        return "wheels"
    if 60 <= p <= 120:
        return "left side"
    if 240 <= p <= 300:
        return "right side"
    if 150 <= p <= 210:
        return "roof"
    return "edge"


def rest_poses(pts, com):
    """Local minima of the CoM height (the poses it can rest in), with how far the CoM must rise to roll back onto
    the wheels from each (the lower of the two ways round). A face lying flat gives a run of equal heights: it counts
    once, in its middle."""
    h = heights(pts, com)
    n, step = len(h), A["phi_step_deg"]
    runs = []                                          # (start, length, value), round the circle
    k = 0
    while k < n:
        j = k
        while j + 1 < n and abs(h[j + 1] - h[k]) < 1e-6:
            j += 1
        runs.append([k, j - k + 1, h[k]])
        k = j + 1
    if len(runs) > 1 and abs(runs[0][2] - runs[-1][2]) < 1e-6:   # a run across phi = 0
        runs[0] = [runs[-1][0], runs[-1][1] + runs[0][1], runs[0][2]]
        runs.pop()
    poses = []
    for i, (start, length, val) in enumerate(runs):
        if runs[i - 1][2] > val and runs[(i + 1) % len(runs)][2] > val:
            mid = (start + (length - 1) / 2) % n
            k = int(round(mid)) % n
            fwd = max(h[(k + m) % n] for m in range((n - k) % n + 1))     # roll one way to phi = 0...
            back = max(h[(k - m) % n] for m in range(k + 1))             # ...or the other
            poses.append({"phi_deg": round(mid * step, 2), "pose": pose_name(mid * step),
                          "com_height_mm": round(val, 1), "rise_to_wheels_mm": round(min(fwd, back) - val, 1)})
    return poses


def only_wheels(pts, com, err):
    """True if, with the CoM anywhere within err of `com`, the wheels are the only rest pose."""
    for dy in (-err, 0.0, err):
        for dz in (-err, 0.0, err):
            if [p["pose"] for p in rest_poses(pts, (com[0] + dy, com[1] + dz))] != ["wheels"]:
                return False
    return True


# ---------------------------------------------------------------- mass and CoM of each variant
def combine(parts):
    m = sum(p[0] for p in parts)
    return m, (sum(p[0] * p[1] for p in parts) / m, sum(p[0] * p[2] for p in parts) / m)


def cover_com_z():
    """The box cover's own CoM: its top and its three walls (1 mm sheet, open at the back)."""
    hw, top, h, L = A["cover_half_width_mm"], A["cover_top_mm"], A["cover_height_mm"], A["cover_length_mm"]
    a_top, a_walls = L * 2 * hw, (2 * L + 2 * hw) * h
    return (a_top * (top - 0.5) + a_walls * (top - h / 2)) / (a_top + a_walls)


def variant(kind, zc, r, beta=0.0):
    """Mass (g) and CoM (y, z) of the robot with this shell; kind: steel / petg / pc shell (replaces the box cover),
    or hoops (two steel roll hoops; the box cover stays)."""
    base = (A["mass_g"], A["com_y_mm"], A["com_z_mm"])
    arc_len, arc_cz = arc_len_and_cz(zc, r, beta)
    if kind == "hoops":
        w, t = A["hoop_bar_mm"]
        m = 2 * arc_len * w * t / 1000 * A["steel_density"]
        return combine([base, (m, 0.0, arc_cz), (A["hoop_mounts_g"], 0.0, A["deck_top_mm"])]), m + A["hoop_mounts_g"]
    t, rho = {"steel": (A["shell_t_steel_mm"], A["steel_density"]), "petg": (A["shell_t_petg_mm"], A["petg_density"]),
              "pc": (A["shell_t_pc_mm"], A["pc_density"])}[kind]
    m = arc_len * A["cover_length_mm"] * t / 1000 * rho
    no_cover = (-A["cover_mass_g"], 0.0, cover_com_z())
    return combine([base, no_cover, (m, 0.0, arc_cz), (A["shell_mounts_g"], 0.0, A["deck_top_mm"])]), \
        m + A["shell_mounts_g"] - A["cover_mass_g"]


def clears(zc, r, kind, beta=0.0):
    """The arc stays 5 mm clear of the tyres (their top corners as the front axle swings up) and of the cover or
    deck; where it wraps down beside the tyres it stays outside them; its lowest point keeps the body's ground
    clearance."""
    c = A["clear_mm"]
    up = CAD["swing"]["front_wheel_travel_mm"]
    low = zc - r * math.sin(math.radians(beta))
    if low < A["shell_low_mm"]:
        return False
    if beta > 0 and r * math.cos(math.radians(beta)) < A["tyre_outer_y_mm"] + c:
        return False
    pts = [(A["tyre_outer_y_mm"], A["tyre_d_mm"] + up)]
    if kind == "hoops":
        pts.append((A["cover_half_width_mm"], A["cover_top_mm"]))
    else:
        pts.append((A["body_half_width_mm"], A["deck_top_mm"]))
    return r >= A["tyre_outer_y_mm"] + c and all(math.hypot(y, z - zc) <= r - c for y, z in pts)


def search(kind):
    """Every (zc, R, beta) on a 4 mm / 10 deg grid; keep those whose only rest pose is the wheels (with the CoM error);
    return the lowest-topped one (then the lightest)."""
    best = None
    for zc in range(60, 181, 4):
        for r in range(132, 261, 4):
            for beta in range(0, 61, 10):
                if not clears(zc, r, kind, beta):
                    continue
                if best and (zc + r > best["top_mm"] or (zc + r == best["top_mm"] and beta >= best["beta_deg"])):
                    continue
                (mass, com), added = variant(kind, zc, r, beta)
                pts = base_outline() + arc(zc, r, beta) + (box_cover() if kind == "hoops" else [])
                if [p["pose"] for p in rest_poses(pts, com)] != ["wheels"]:
                    continue
                if not only_wheels(pts, com, A["com_error_mm"]):
                    continue
                best = {"zc_mm": zc, "r_mm": r, "beta_deg": beta, "top_mm": zc + r,
                        "lowest_edge_mm": round(zc - r * math.sin(math.radians(beta)), 1),
                        "width_mm": round(2 * r, 1), "mass_g": round(mass, 1), "added_g": round(added, 1),
                        "com_z_mm": round(com[1], 1)}
    return best


def tipping(com_z):
    """Static tipping angles scaled from offroad_check.py's (same footprint, higher or lower CoM)."""
    z0 = A["com_z_mm"]
    t = OFF["tipping"]
    out = {}
    for k in ("side_pivoting_axle_deg", "nose_down_deg", "nose_up_deg"):
        lever = math.tan(math.radians(t[k])) * z0                    # the footprint's half-size that gives it
        out[k] = round(math.degrees(math.atan(lever / com_z)), 1)
    out["lowest_deg"] = min(out.values())
    out["stop_margin_deg"] = round(out["lowest_deg"] - t["stop_deg"], 1)
    out["margin_ok"] = out["stop_margin_deg"] >= 10.0                # offroad_check.py's rule
    return out


def plot(res):
    """sim/out/righting_check.png: the outlines seen from the front, and the CoM height as the robot rolls round."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(12, 4.8))
    pc, hp = res["pc"], res["hoops"]
    cases = [("today: box cover", base_outline() + box_cover(), (A["com_y_mm"], A["com_z_mm"]), "#888888"),
             (f"polycarbonate shell R {pc['r_mm']} mm", base_outline() + arc(pc["zc_mm"], pc["r_mm"], pc["beta_deg"]),
              (A["com_y_mm"], pc["com_z_mm"]), "#1f77b4"),
             (f"steel hoops R {hp['r_mm']} mm (cover stays)",
              base_outline() + arc(hp["zc_mm"], hp["r_mm"], hp["beta_deg"]) + box_cover(),
              (A["com_y_mm"], hp["com_z_mm"]), "#d62728")]
    yo, tw, d = A["tyre_outer_y_mm"], A["tyre_width_mm"], A["tyre_d_mm"]
    for s_ in (1, -1):
        ax.add_patch(plt.Rectangle((min(s_ * yo, s_ * (yo - tw)), 0), tw, d, color="#333333", alpha=0.6))
    b = A["body_half_width_mm"]
    ax.add_patch(plt.Rectangle((-b, CAD["ground_clearance_mm"]["lowest_body_part"]), 2 * b,
                               A["deck_top_mm"] - CAD["ground_clearance_mm"]["lowest_body_part"], color="#bbbbbb"))
    hw, top, ch = A["cover_half_width_mm"], A["cover_top_mm"], A["cover_height_mm"]
    ax.plot([-hw, -hw, hw, hw], [top - ch, top, top, top - ch], color="#888888", lw=2, label=cases[0][0])
    for name, _, com, col in cases[1:]:
        k = pc if col == "#1f77b4" else hp
        t = [math.radians(-k["beta_deg"] + (180 + 2 * k["beta_deg"]) * i / 100) for i in range(101)]
        ax.plot([k["r_mm"] * math.cos(a) for a in t], [k["zc_mm"] + k["r_mm"] * math.sin(a) for a in t], color=col,
                lw=2, label=name)
        ax.plot(0, k["zc_mm"], "+", color=col, ms=10)
        ax.plot(com[0], com[1], "o", color=col)
    ax.plot(A["com_y_mm"], A["com_z_mm"], "o", color="#888888")
    ax.axhline(0, color="k", lw=0.8)
    ax.set_aspect("equal")
    ax.set_xlabel("y (mm), seen from the front")
    ax.set_ylabel("z (mm)")
    ax.set_title("Outline: dots = centre of mass, + = arc centre")
    ax.legend(fontsize=8, loc="lower center")
    step = A["phi_step_deg"]
    for name, pts, com, col in cases:
        h = heights(pts, com)
        bx.plot([i * step for i in range(len(h))], h, color=col, label=name)
    bx.set_xticks([0, 90, 180, 270, 360], ["wheels", "left side", "roof", "right side", "wheels"])
    bx.set_ylabel("centre of mass above the ground (mm)")
    bx.set_title("Rolling round: it rests in every dip")
    bx.legend(fontsize=8)
    bx.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(OUT / "righting_check.png", dpi=110)


def main():
    com = (A["com_y_mm"], A["com_z_mm"])
    today = rest_poses(base_outline() + box_cover(), com)
    res = {"today_box_cover": {"rest_poses": today,
                               "self_rights": [p["pose"] for p in today] == ["wheels"]}}
    # how round: for the steel shell, the lowest centre and radius that work, at each centre height
    for kind in ("steel", "petg", "pc", "hoops"):
        b = search(kind)
        if b:
            (mass, cm), _ = variant(kind, b["zc_mm"], b["r_mm"], b["beta_deg"])
            b["rest_poses_nominal"] = rest_poses(base_outline() + arc(b["zc_mm"], b["r_mm"], b["beta_deg"]) +
                                                 (box_cover() if kind == "hoops" else []), cm)
            b["tipping"] = tipping(b["com_z_mm"])
            b["height_added_mm"] = round(b["top_mm"] - A["cover_top_mm"], 1)
            b["centre_above_com_mm"] = round(b["zc_mm"] - b["com_z_mm"], 1)
        res[kind] = b
    # the rule the search finds: the arc's centre must sit above the CoM (a roly-poly upside down)
    s = res["pc"]
    lower = None
    if s:
        (_, com_l), _ = variant("pc", s["zc_mm"] - 30, s["r_mm"] + 30, s["beta_deg"])
        lower = rest_poses(base_outline() + arc(s["zc_mm"] - 30, s["r_mm"] + 30, s["beta_deg"]), com_l)
    res["pc_same_top_centre_30_mm_lower"] = lower
    res["tipping_today"] = {k: OFF["tipping"][k] for k in ("side_pivoting_axle_deg", "nose_down_deg", "lowest_deg")}
    res["assumptions"] = {k: {"value": v[0], "source": v[1]} for k, v in ASSUMPTIONS.items()}
    res["_note"] = ("Static 2D rest-pose check (cross-section from the front). A shape 'self-rights' when the only "
                    "local minimum of the CoM height is on the wheels, with the CoM moved 5 mm any way. Rolling end "
                    "over end, bounce and sliding are not modelled.")
    OUT.mkdir(exist_ok=True)
    plot(res)
    (OUT / "righting_check.json").write_text(json.dumps(res, indent=1), encoding="utf-8")
    print("Today (box cover):", [(p["pose"], p["rise_to_wheels_mm"]) for p in today])
    for kind in ("steel", "petg", "pc", "hoops"):
        b = res[kind]
        if not b:
            print(f"{kind}: no shape found")
            continue
        print(f"{kind}: centre {b['zc_mm']} mm, R {b['r_mm']} mm, top {b['top_mm']} mm (+{b['height_added_mm']}), "
              f"wraps {b['beta_deg']} deg down to {b['lowest_edge_mm']} mm, width {b['width_mm']} mm, adds {b['added_g']} g, CoM {b['com_z_mm']} mm, tipping lowest "
              f"{b['tipping']['lowest_deg']} deg (margin {b['tipping']['stop_margin_deg']})")
    if lower:
        print("PC shell, same top, centre 30 mm lower:", [(p["pose"], p["rise_to_wheels_mm"]) for p in lower])


if __name__ == "__main__":
    main()
