"""CP-W3 of product/rover/PLAN.md (D-027 item 11): what would it take for crawler 2B to drive from the floor onto a
steel wall by itself (the inside corner)?

    python sim/crawler_transition.py   -> sim/out/crawler_transition.json, product/rover/crawler_img/transition.png

D-027: crawler 2B is placed on the wall by a person; this desk study asks whether it could drive on by itself. It
uses the CP-W1 magnet plate (under the belly, 5 mm gap) and the CP-W2 drive (four 60 mm rubber wheels).

At the corner the front wheels meet the wall. To go up, the front of the body must rise (pitch about the rear axle):
the front wheels must get an upward force from the wall (grip x how hard they are pushed into it), and that force
must beat the weight's moment and the belly magnet still pulling the body down to the floor. The rear wheels push the
front ones into the wall only as hard as their own floor grip allows, so the upward force is at most grip squared
times the rear wheels' load. Phase 2: with the front wheels up the wall and the belly diagonal, the magnet is far
from both plates, so the front wheels have no pull holding them to the wall.
Concepts (owner's plan): A today's layout, B a longer body, C a front flipper (a servo arm that pushes the nose up),
plus the route the sums point to, D a two-segment body on magnetic wheels.
PLC view: an interlock that cannot be satisfied: the clamp that holds the part (the magnet) also holds it where it
must leave from.
"""
from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "sim" / "out"
IMG = ROOT / "product" / "rover" / "crawler_img"
_spec = importlib.util.spec_from_file_location("crawler_adhesion", ROOT / "sim" / "crawler_adhesion.py")
W1 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(W1)
ADH = json.loads((OUT / "crawler_adhesion.json").read_text(encoding="utf-8"))
DRV = json.loads((OUT / "crawler_drive.json").read_text(encoding="utf-8"))
G = 9.81

A = {
    "mass_kg": (W1.V["mass_kg"], "Owner (CP-W1)"),
    "grip_mu": (W1.V["grip_mu"], "Assumption (CP-W1): rubber on painted steel, floor and wall alike"),
    "magnet_n": (ADH["magnet"]["pull_n"], "Calculated (CP-W1): belly magnet at its 5 mm gap"),
    "wheel_d_mm": (DRV["wheels"]["wheel_d_mm"], "Calculated (CP-W2)"),
    "wheelbase_mm": (W1.V["wheelbase_mm"], "Assumption (CP-W1)"),
    "long_wheelbase_mm": (250.0, "Design (concept B): a body 100 mm longer"),
    "flipper_arm_mm": (60.0, "Design (concept C): flipper arm, pivot to tip"),
    "servo_nm": (1.08, "Supplier-published: MG996R about 11 kg.cm at 6 V stall (Waveshare)"),
    "servo_g": (55.0, "Supplier-published: MG996R"),
    "sf": (1.5, "Design: a transition needs 1.5 x what holds it back"),
}
V = {k: v[0] for k, v in A.items()}


def pull_at(gap_mm):
    m = ADH["magnet"]
    return W1.magnet_pull(m["pole_w_mm"], m["pole_l_mm"], m["magnet_t_mm"], gap_mm, W1.V["wall_t_mm"][0])[0]


def lift_needed(wheelbase_mm, magnet_from_rear_mm):
    """Upward force at the front wheels to pitch the body about the rear axle (weight at mid-length)."""
    W = V["mass_kg"] * G
    return (W * wheelbase_mm / 2 + V["magnet_n"] * magnet_from_rear_mm) / wheelbase_mm


def lift_available():
    """The rear wheels push the front ones into the wall with at most grip x their load; the wall gives grip x that
    upward. With the nose about to lift, the rear wheels carry the weight and the whole magnet pull."""
    W = V["mass_kg"] * G
    return V["grip_mu"] ** 2 * (W + V["magnet_n"])


def phase2_gap_mm(wheelbase_mm):
    """Front wheels a radius up the wall, rear wheels on the floor: the belly's centre is about this far from both
    plates (the module sits mid-length on the diagonal)."""
    # body diagonal at 45 deg in the corner: the belly's mid-point sits about L/2 x sin 45 from each plate (the wheel
    # radius lifts the body as much as the module's 5 mm gap and its depth bring it back: first-order)
    return wheelbase_mm / 2 * math.sin(math.radians(45))


def concepts():
    W = V["mass_kg"] * G
    avail = lift_available()
    out = {}
    for key, L, label in (("A", V["wheelbase_mm"], "today's layout"), ("B", V["long_wheelbase_mm"], "a longer body")):
        need = lift_needed(L, L / 2)
        g2 = phase2_gap_mm(L)
        out[key] = {"label": label, "wheelbase_mm": L, "lift_needed_n": round(need, 1),
                    "lift_available_n": round(avail, 1), "phase1_ok": avail >= V["sf"] * need,
                    "phase2_gap_mm": round(g2, 1), "phase2_pull_n": round(pull_at(g2), 1),
                    "phase2_ok": V["grip_mu"] * pull_at(g2) >= V["sf"] * W}
    # C: the flipper lifts the nose; the servo must hold the lift needed at the arm's tip
    need = lift_needed(V["wheelbase_mm"], V["wheelbase_mm"] / 2)
    torque = need * V["flipper_arm_mm"] / 1000
    g2 = phase2_gap_mm(V["wheelbase_mm"])
    out["C"] = {"label": "a front flipper (servo arm)", "lift_needed_n": round(need, 1),
                "servo_torque_needed_nm": round(torque, 2), "servo_nm": V["servo_nm"],
                "phase1_ok": V["servo_nm"] >= V["sf"] * torque, "phase2_gap_mm": round(g2, 1),
                "phase2_pull_n": round(pull_at(g2), 1), "phase2_ok": V["grip_mu"] * pull_at(g2) >= V["sf"] * W,
                "added_g": V["servo_g"] + 20.0}
    # D: two segments on a hinge, each on magnetic wheels: the adhesion acts at each wheel's own contact, so the front
    # wheels hold to the wall as soon as they touch it and the rear segment's wheels to the floor
    per_wheel = V["sf"] * W / V["grip_mu"] / 2                 # the two front wheels alone must hold the whole robot
    out["D"] = {"label": "two segments on a hinge, magnetic wheels",
                "pull_per_front_wheel_n": round(per_wheel, 1),
                "note": "the route the sums point to: adhesion at each wheel, not under the belly; a CP of its own "
                        "(magnetic wheel size, the hinge, steering) if the owner wants self-transition",
                "phase1_ok": None, "phase2_ok": None}
    return out


def sketch(c):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    IMG.mkdir(parents=True, exist_ok=True)
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.6), dpi=120)
    r = V["wheel_d_mm"] / 2
    for ax, key in zip(axs, ("A", "B", "C")):
        L = c[key].get("wheelbase_mm", V["wheelbase_mm"])
        ax.plot([-320, 30], [0, 0], color="#5f6b73", lw=3)
        ax.plot([30, 30], [0, 320], color="#5f6b73", lw=3)
        fx = 30 - r                                            # front wheel touching the wall
        rx = fx - L
        ax.add_patch(plt.Circle((fx, r), r, color="#2b2b2b"))
        ax.add_patch(plt.Circle((rx, r), r, color="#2b2b2b"))
        ax.plot([rx, fx], [r + 10, r + 10], color="#2f8f9d", lw=8, solid_capstyle="round")
        ax.add_patch(plt.Rectangle(((rx + fx) / 2 - 17, 5), 34, 15, color="#c0392b"))
        ax.annotate("magnet pulls\nto the floor", xy=((rx + fx) / 2, 8), xytext=((rx + fx) / 2 - 90, 150),
                    fontsize=8, arrowprops=dict(arrowstyle="->", color="#c0392b"), color="#c0392b")
        if key == "C":
            ax.plot([fx - 10, fx + 5], [r + 10, -2], color="#d35400", lw=4)
            ax.text(fx - 120, 120, "flipper", color="#d35400", fontsize=9)
        ok = "passes" if c[key]["phase1_ok"] and c[key]["phase2_ok"] else "fails"
        ax.set_title(f"{key}: {c[key]['label']} ({ok})", fontsize=10, loc="left")
        ax.text(-310, 290, f"lift needed {c[key]['lift_needed_n']} N\n"
                + (f"available {c[key]['lift_available_n']} N" if "lift_available_n" in c[key] else
                   f"servo needs {c[key]['servo_torque_needed_nm']} N.m of {c[key]['servo_nm']}"), fontsize=8)
        ax.set_xlim(-330, 60)
        ax.set_ylim(-20, 330)
        ax.set_aspect("equal")
        ax.axis("off")
    fig.suptitle("Crawler 2B at the inside corner (side view, mm; concept sketches from the sums)", fontsize=11)
    fig.tight_layout()
    fig.savefig(IMG / "transition.png", bbox_inches="tight")
    plt.close(fig)


def run():
    c = concepts()
    feasible = [k for k in ("A", "B", "C") if c[k]["phase1_ok"] and c[k]["phase2_ok"]]
    rec = ("Keep D-027: the crawler is placed on the wall by a person. With the belly magnet and rubber wheels none of "
           "A-C drives onto the wall: the magnet that holds it on a wall holds it to the floor at the corner, and once "
           "the nose is up the magnet is too far from both plates to hold the front wheels. Self-transition needs the "
           "adhesion at the wheels (concept D: two segments on a hinge, magnetic wheels): a study of its own if the "
           "owner wants it.") if not feasible else f"Concept {feasible[0]} drives onto the wall."
    return {"inputs": {k: {"value": v[0], "source": v[1]} for k, v in A.items()}, "concepts": c,
            "feasible": feasible, "recommendation": rec,
            "_note": "CP-W3 desk study: first-order statics with labelled inputs; nothing is bought"}


def main():
    r = run()
    OUT.mkdir(exist_ok=True)
    (OUT / "crawler_transition.json").write_text(json.dumps(r, indent=1), encoding="utf-8")
    sketch(r["concepts"])
    for k, v in r["concepts"].items():
        print(k, json.dumps(v))
    print(r["recommendation"])


if __name__ == "__main__":
    main()
