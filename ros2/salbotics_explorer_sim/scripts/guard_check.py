#!/usr/bin/env python3
"""CP-V14 guard check: the surface setups and guards on the four test worlds (run with the sim launched).

    ros2 launch salbotics_explorer_sim sim.launch.py gui:=false world:=<world> y:=<lane>
    ros2 run salbotics_explorer_sim guard_check.py <case> <out.json>

One case per launch (the world and the spawn lane come from the case table below; ROS2.md section 2e runs them all).
Each case drives the simulated Explorer 6 through /cmd_vel and /setup, reads /robot/note (the brain's messages) and
compares with Gazebo's true pose (/odom/ground_truth). <out.json> gathers every case run so far; "pass" is all of them.
Every result is Simulated; every limit is Design unless marked.
"""
import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String

TYRE_FRONT_X = 0.315      # Calculated (CP-V11b F1): the front tyres' fronts ahead of the body origin
BOX_FACE_X = 1.6          # Design (worlds/flat.sdf)
KERB_FACE_X = 1.5         # Design (worlds/kerb.sdf), kerb Owner D-046: 150 mm
RAMP_X0 = 0.8             # Design (worlds/slope.sdf, kerb.sdf): the ramps' foot
SPEED_TOL = 0.03          # Design: m/s over the cap still counted inside it (the soft start and wheel slip)

# case: (world, spawn y, what it checks)
CASES = {
    "flat_box": ("flat", 0.0, "Flat 0.50 m/s cap, the obstacle stop at the box, the Kerb refusal while moving"),
    "flat_floor": ("flat", 2.0, "the floor is never an obstacle at knees 0 / 250 / 500 / 1000 (0.15 m/s under 400); Kerb straight only"),
    "rough": ("rough", 0.0, "Rough 0.35 m/s cap across the stones with no false stop"),
    "slope_10": ("slope", 0.0, "10 deg in Flat: no warning"),
    "slope_14": ("slope", 2.0, "14 deg in Flat: the 12 deg warning and the 0.25 m/s cap"),
    "slope_20": ("slope", 4.0, "20 deg in Slope: 0.25 m/s cap, a spin asked becomes an arc"),
    "slope_32": ("slope", 6.0, "32 deg: the 30 deg tilt hold, then 20 % creep downhill only"),
    "kerb_climb": ("kerb", 0.0, "Kerb: the close note under 450 mm, the touch (over 2.5 A), no refusal; the climb"),
    "kerb_ramp": ("kerb", 3.0, "Kerb on a 15 deg ramp: forward refused after standing (the foot reads as a touch)"),
}


def pitch_of(q):
    return math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Check(Node):
    def __init__(self):
        super().__init__("e6_guard_check", parameter_overrides=[rclpy.Parameter("use_sim_time", value=True)])
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.pub_setup = self.create_publisher(String, "setup", 10)
        self.pub_knees = self.create_publisher(Float64, "knees", 10)
        self.gt = None
        self.notes = []                       # (sim time, text)
        self.track = []                       # (sim time, x, y, z, pitch deg, yaw)
        self.amps_front = 0.0
        self.create_subscription(Odometry, "odom/ground_truth", self.on_gt, 10)
        self.create_subscription(String, "robot/note", self.on_note,
                                 QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
        for w in ("wheel_FL", "wheel_FR"):
            self.create_subscription(Float64, f"e6/{w}/current",
                                     lambda m: setattr(self, "amps_front", max(self.amps_front, m.data)), 10)

    def on_gt(self, m):
        self.gt = m
        p = m.pose.pose
        self.track.append((self.sim_now(), p.position.x, p.position.y, p.position.z, pitch_of(p.orientation),
                           yaw_of(p.orientation)))

    def on_note(self, m):
        self.notes.append((self.sim_now(), m.data))

    def sim_now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def drive(self, s, v=0.0, w=0.0, until=None, send=True):
        t0 = self.sim_now()
        while rclpy.ok() and self.sim_now() - t0 < s:
            if send:
                m = Twist()
                m.linear.x, m.angular.z = float(v), float(w)
                self.pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.02)
            if until and until():
                return True
        return False

    def setup(self, name, wait=0.5):
        self.pub_setup.publish(String(data=name))
        self.drive(wait, send=False)

    def knees(self, pot, wait):
        t0 = self.sim_now()
        while self.sim_now() - t0 < wait:
            self.pub_knees.publish(Float64(data=float(pot)))
            self.drive(0.2, send=False)

    def pose(self):
        return self.track[-1]

    def notes_since(self, t0, text):
        return [n for t, n in self.notes if t >= t0 and text in n]

    def top_speed(self, t0, t1=None, window=0.5):
        """Fastest true ground speed (m/s) over any `window` s between t0 and t1."""
        pts = [p for p in self.track if p[0] >= t0 and (t1 is None or p[0] <= t1)]
        best, j = 0.0, 0
        for i, p in enumerate(pts):
            while pts[j][0] < p[0] - window:
                j += 1
            dt = p[0] - pts[j][0]
            if dt >= 0.8 * window:
                best = max(best, math.dist(p[1:4], pts[j][1:4]) / dt)
        return best


def case_flat_box(n):
    t0 = n.sim_now()
    r = {}
    n.drive(1.0, 0.6, 0.0)
    n.setup("kerb")                                           # moving: refused
    r["kerb_refused_while_moving"] = bool(n.notes_since(t0, "Setup kerb refused: stop first"))
    hit = n.drive(10.0, 0.6, 0.0, until=lambda: n.notes_since(t0, "obstacle"))
    t_trip = n.sim_now()
    n.drive(2.0, send=False)                                  # the trip drops the command: stand still
    x = n.pose()[1]
    r["top_speed_mps"] = round(n.top_speed(t0, t_trip), 3)
    r["obstacle_note"] = (n.notes_since(t0, "obstacle") or [None])[0]
    r["tyre_clearance_m"] = round(BOX_FACE_X - (x + TYRE_FRONT_X), 3)
    r["pass"] = (r["kerb_refused_while_moving"] and hit and r["top_speed_mps"] <= 0.50 + SPEED_TOL
                 and 0.05 <= r["tyre_clearance_m"] <= 0.35)
    return r


def case_flat_floor(n):
    # F5 (fixed 2026-12-08): knees under 400 cap the speed to 0.15 m/s, and the knees-0 floor line is 0.45 m.
    r = {"knees": {}}
    ok = True
    for pot in (500, 250, 0, 1000):
        n.knees(pot, 7.5)                                     # the L16's 6.25 s stroke, and settle
        t0 = n.sim_now()
        x0 = n.pose()[1]
        n.drive(4.0, 0.5, 0.0)
        n.drive(1.5, 0.0, 0.0)
        d = n.pose()[1] - x0
        stops = n.notes_since(t0, "obstacle")
        low = pot < 400
        top = n.top_speed(t0 + 0.5, t0 + 4.0)
        r["knees"][str(pot)] = {"driven_m": round(d, 3), "obstacle_stops": len(stops), "top_speed_mps": round(top, 3),
                                "flat_warnings": len(n.notes_since(t0, "select Slope"))}
        ok = (ok and not stops and d >= (0.4 if low else 1.0) and not r["knees"][str(pot)]["flat_warnings"]
              and (top <= 0.15 + SPEED_TOL if low else True))
        n.drive(4.0, -0.5, 0.0)                               # back to the start for the next height
        n.drive(1.5, 0.0, 0.0)
    n.knees(500, 7.5)
    t0 = n.sim_now()
    n.setup("kerb")
    r["kerb_selected_standing"] = bool(n.notes_since(t0, "Setup: kerb"))
    y0, a0 = n.pose()[2], n.pose()[5]
    n.drive(3.0, 0.3, 0.5)                                    # a turn asked in Kerb: straight only, 0.15 m/s
    t1 = n.sim_now()
    r["kerb_top_speed_mps"] = round(n.top_speed(t0 + 1.5, t1), 3)
    r["kerb_turn_deg"] = round(math.degrees(abs(n.pose()[5] - a0)), 1)
    r["kerb_straight_note"] = bool(n.notes_since(t0, "straight only"))
    n.drive(1.0, 0.0, 0.0)
    n.setup("flat")
    r["flat_back"] = bool(n.notes_since(t1, "Setup: flat"))
    r["pass"] = (ok and r["kerb_selected_standing"] and r["kerb_top_speed_mps"] <= 0.15 + SPEED_TOL
                 and r["kerb_turn_deg"] <= 2.0 and r["kerb_straight_note"] and r["flat_back"])
    return r


def case_rough(n):
    t0 = n.sim_now()
    n.setup("rough")
    x0 = n.pose()[1]
    n.drive(20.0, 0.6, 0.0, until=lambda: n.pose()[1] >= 3.6)
    t1 = n.sim_now()
    n.drive(1.0, 0.0, 0.0)
    r = {"selected": bool(n.notes_since(t0, "Setup: rough")), "crossed_m": round(n.pose()[1] - x0, 3),
         "top_speed_mps": round(n.top_speed(t0 + 0.5, t1), 3), "obstacle_stops": len(n.notes_since(t0, "obstacle")),
         "time_s": round(t1 - t0, 2)}
    r["pass"] = (r["selected"] and r["crossed_m"] >= 3.4 and r["top_speed_mps"] <= 0.35 + SPEED_TOL
                 and r["obstacle_stops"] == 0)
    return r


def climb(n, v, s, w=0.0):
    t0 = n.sim_now()
    n.drive(s, v, w, until=lambda: n.pose()[1] >= RAMP_X0 + 2.6)
    return t0, n.sim_now()


def ramp_part(n, t0, t1):
    """The part of a run on the ramp proper (pitch within 3 deg of its steepest)."""
    pts = [p for p in n.track if t0 <= p[0] <= t1]
    top = max(abs(p[4]) for p in pts) if pts else 0.0
    on = [p for p in pts if abs(p[4]) >= top - 3.0]
    return top, (on[0][0], on[-1][0]) if on else (t1, t1)


def case_slope(n, deg):
    r = {"lane_deg": deg}
    t0 = n.sim_now()
    if deg == 20:
        n.setup("slope")
        r["selected"] = bool(n.notes_since(t0, "Setup: slope"))
    a, b = climb(n, 0.4, 14.0)
    top, (ra, rb) = ramp_part(n, a, b)
    r["climbed_m"] = round(n.pose()[1] - RAMP_X0, 3)
    r["true_pitch_deg"] = round(top, 1)
    r["top_speed_on_ramp_mps"] = round(n.top_speed(ra + 1.0, rb), 3)
    r["obstacle_stops"] = len(n.notes_since(t0, "obstacle"))
    r["flat_warning"] = bool(n.notes_since(t0, "select Slope"))
    if deg == 10:
        r["pass"] = not r["flat_warning"] and r["climbed_m"] >= 1.5 and r["obstacle_stops"] == 0
    elif deg == 14:
        r["pass"] = (r["flat_warning"] and r["top_speed_on_ramp_mps"] <= 0.25 + SPEED_TOL and r["climbed_m"] >= 1.5
                     and r["obstacle_stops"] == 0)
    else:
        n.drive(1.0, 0.0, 0.0)
        t2 = n.sim_now()
        p0 = n.pose()
        n.drive(3.0, 0.0, 0.5)                                # a spin asked on the slope
        p1 = n.pose()
        r["spin_became_arc"] = bool(n.notes_since(t2, "arcs only"))
        r["arc_moved_m"] = round(math.dist(p0[1:3], p1[1:3]), 3)
        r["arc_turned_deg"] = round(math.degrees(abs(p1[5] - p0[5])), 1)
        n.drive(1.0, 0.0, 0.0)
        r["pass"] = (r["selected"] and r["top_speed_on_ramp_mps"] <= 0.25 + SPEED_TOL and r["spin_became_arc"]
                     and r["arc_moved_m"] >= 0.05 and r["arc_turned_deg"] >= 5.0 and r["obstacle_stops"] == 0)
    return r


def case_slope_32(n):
    r = {"lane_deg": 32}
    t0 = n.sim_now()
    n.setup("slope")
    held = n.drive(20.0, 0.3, 0.0, until=lambda: n.notes_since(t0, "held"))
    th = n.sim_now()
    r["held"] = held
    r["held_note"] = (n.notes_since(t0, "held") or [None])[0]
    r["true_pitch_at_hold_deg"] = round(abs(n.pose()[4]), 1)
    n.drive(1.0, 0.0, 0.0)
    x0 = n.pose()[1]
    n.drive(3.0, 0.5, 0.0)                                    # forward (up) while held: nothing
    r["up_while_held_m"] = round(n.pose()[1] - x0, 3)
    t1 = n.sim_now()
    x1 = n.pose()[1]
    n.drive(30.0, -0.5, 0.0, until=lambda: n.notes_since(t1, "Tilt under 27"))   # reverse (down): 20 % creep
    t2 = n.sim_now()
    r["down_creep_m"] = round(x1 - n.pose()[1], 3)
    r["creep_top_speed_mps"] = round(n.top_speed(t1, t2, window=0.2), 3)   # the body pitches as it leaves the ramp
    r["creep_time_s"] = round(t2 - t1, 2)
    r["creep_mean_mps"] = round(r["down_creep_m"] / max(r["creep_time_s"], 1e-3), 3)
    r["released"] = bool(n.notes_since(t1, "Tilt under 27"))
    n.drive(1.0, 0.0, 0.0)
    creep_cap = 0.2 * 0.52                                    # Owner D-045: 20 % of the 0.52 m/s top (Calculated)
    r["pass"] = (held and r["up_while_held_m"] <= 0.02 and r["down_creep_m"] >= 0.05 and r["released"]
                 and r["creep_mean_mps"] <= creep_cap + SPEED_TOL and th > t0)
    return r


def case_kerb_climb(n):
    t0 = n.sim_now()
    n.setup("kerb")
    z0 = n.pose()[3]
    n.amps_front = 0.0
    n.drive(20.0, 0.3, 0.0, until=lambda: n.pose()[1] >= KERB_FACE_X + 0.6)
    t1 = n.sim_now()
    n.drive(1.0, 0.0, 0.0)
    close = [(t, m) for t, m in n.notes if t >= t0 and "Kerb close" in m]
    x_close = None
    if close:
        tc = close[0][0]
        x_close = min(n.track, key=lambda p: abs(p[0] - tc))[1]
    r = {"selected": bool(n.notes_since(t0, "Setup: kerb")),
         "close_note_tyre_gap_m": None if x_close is None else round(KERB_FACE_X - (x_close + TYRE_FRONT_X), 3),
         "front_amps_peak": round(n.amps_front, 2), "body_rise_m": round(n.pose()[3] - z0, 3),
         "top_speed_mps": round(n.top_speed(t0 + 1.0, t1), 3), "refused": bool(n.notes_since(t0, "Forward refused")),
         "time_s": round(t1 - t0, 1)}
    r["climbed"] = r["body_rise_m"] >= 0.12                 # reported, not a guard: the contact model decides it
    r["pass"] = (r["selected"] and x_close is not None and 0.0 < r["close_note_tyre_gap_m"] <= 0.45
                 and r["front_amps_peak"] > 2.5 and not r["refused"] and r["top_speed_mps"] <= 0.15 + SPEED_TOL)
    return r


def case_kerb_ramp(n):
    """Kerb on a 15 deg ramp. The ramp's foot pushes the front wheels over 2.5 A, which the gate takes as the kerb
    touch (disarmed for the climb). So: onto the ramp, stand 1.5 s (the gate arms again after 1 s still), forward."""
    t0 = n.sim_now()
    n.setup("kerb")
    n.amps_front = 0.0
    n.drive(20.0, 0.3, 0.0, until=lambda: n.pose()[1] >= RAMP_X0 + 0.5)
    r = {"foot_touch_amps": round(n.amps_front, 2), "refused_on_the_way_up": bool(n.notes_since(t0, "Forward refused"))}
    n.drive(1.5, 0.0, 0.0)
    t1 = n.sim_now()
    p = n.pose()
    n.drive(3.0, 0.3, 0.0, until=lambda: n.notes_since(t1, "Forward refused"))
    n.drive(2.0, 0.3, 0.0)                                    # forward held on: still refused
    moved = n.pose()[1] - p[1]
    r.update({"refused_after_standing": bool(n.notes_since(t1, "Forward refused")), "true_pitch_deg": round(abs(p[4]), 1),
              "moved_after_refusal_m": round(moved, 3)})
    p = n.pose()
    n.drive(2.0, -0.15, 0.0)                                  # backing off is allowed
    r["backed_off_m"] = round(p[1] - n.pose()[1], 3)
    n.drive(1.0, 0.0, 0.0)
    r["pass"] = (r["refused_after_standing"] and abs(r["moved_after_refusal_m"]) <= 0.05 and r["backed_off_m"] >= 0.1)
    return r


RUN = {"flat_box": case_flat_box, "flat_floor": case_flat_floor, "rough": case_rough,
       "slope_10": lambda n: case_slope(n, 10), "slope_14": lambda n: case_slope(n, 14),
       "slope_20": lambda n: case_slope(n, 20), "slope_32": case_slope_32,
       "kerb_climb": case_kerb_climb, "kerb_ramp": case_kerb_ramp}


def main():
    case, out_path = sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None
    rclpy.init()
    n = Check()
    deadline = time.time() + 60
    while (n.gt is None or not n.notes_since(0, "Level learnt")) and time.time() < deadline:
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.gt is None:
        print("no /odom/ground_truth: is the sim running?")
        sys.exit(2)
    n.drive(1.0, send=False)
    res = RUN[case](n)
    res["world"], res["spawn_y"], res["checks"] = CASES[case]
    res["notes"] = [m for _, m in n.notes]
    print(json.dumps(res, indent=1))
    if out_path:
        allr = {}
        if os.path.exists(out_path):
            with open(out_path, encoding="utf-8") as f:
                allr = json.load(f).get("cases", {})
        allr[case] = res
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump({"cases": allr, "pass": all(v["pass"] for v in allr.values()) and set(allr) == set(CASES)},
                      f, indent=1)
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if res["pass"] else 1)


if __name__ == "__main__":
    main()
