"""Explorer 6 picture manual: the build steps as data (no drawing here).

Order: datums.STEPS, whose tool access is checked by access_check.py. Every part and every screw of the CAD must appear in
exactly one step; e6_manual_draw.py checks it and stops if one is missing or used twice.
Names: {s} = side (L, Rt), {c} = corner (F, M, R). A step is drawn for the first side and corner and covers them all.
P(name, move, piece)  a part, moved away from its place by `move` mm; piece = one solid of a compound
S(joint, text, head, nut)  the screws of a CAD joint; head / nut = how far they are pulled out along their axis
U(letter, move)  a finished workshop unit;  T(count, text)  something the CAD does not draw
"""
LR = ("L", "Rt")


def P(name, move=(0, 0, 0), piece=None, col=None):
    return dict(k="part", name=name, move=move, piece=piece, col=col)


def S(joint, text="", head=40, nut=25, only=None):
    return dict(k="screw", joint=joint, text=text, head=head, nut=nut, only=only)


def U(letter, move=(0, 0, 0)):
    return dict(k="unit", letter=letter, move=move)


def T(n, text):
    return dict(k="text", n=n, text=text)


OUT = (1.0, 1.25, .62)          # from the front left, a little above
BACK = (-1.0, 1.15, .62)
TOP = (.75, 1.0, 1.25)
LOW = (1.0, 1.15, -.55)
INS = (.9, -1.2, .6)            # the left side seen from inside

UNITS = {
    "A": ("Body tray", 1), "B": ("Deck and hatch", 1), "C": ("Electronics shelf", 1), "D": ("Sensor brackets", 1),
    "E": ("Battery tray", 1), "F": ("Rear arm", 2), "G": ("Front arm", 2), "H": ("Bogie", 2), "J": ("Corner seat", 6),
    "K": ("Wheel motor", 6), "L": ("Steering servo", 4),
}

STEPS = [
    # ------------------------------------------------------------------ part 1: workshop units
    dict(id="A1", title="Rivet nuts into the tray's edges", view=TOP, base=[], new=[P("tray"), T(12, "rivet nut M3 (not drawn in the CAD)")],
         mark="J20", tools=["rivet nut tool"], note="One in each ringed hole. The deck is screwed into them later."),
    dict(id="A2", title="Plates and clamp posts, set on one bar", view=(.55, 1.0, 1.15), base=["A1"], ss=LR, bar=True,
         new=[P("wall_doubler_{s}", (0, 0, 105)), P("rocker_block_{s}", (0, 0, 105)), S("J01", "dowel", 45)],
         tools=["25 mm ground bar", "2.8 mm drill", "3H7 reamer", "small hammer"],
         note="Slide the bar through both posts first: it puts left and right in line. Then drill, ream and tap in the dowels.",
         warn="Stamp L and R on the posts. Each fits only its own side."),
    dict(id="A3", title="Screw the posts to the wall, floor and edge", view=(.8, 1.25, .5), base=["A1", "A2"], ss=LR,
         new=[S("J01", "rocker block to wall", 45), S("J01", "post to floor", 45), S("J01", "post to lip", 40)],
         glue="243", note="All heads must sit flush: the arm turns 2 mm from this wall.",
         warn="Mark each screw when it is tight. The deck and the arm cover them later."),
    dict(id="A4", arrows=1, title="Hollow pivot shafts", view=(-.95, 1.0, 1.0), base=["A1", "A2", "A3"], ss=LR,
         new=[P("rocker_shaft_{s}", (0, 80, 0)), P("pivot_grommet_{s}", (0, 110, 0), 1), P("pivot_grommet_{s}", (0, -30, 0), 0),
              S("J02", "pinch bolt", 40)],
         tools=["torque wrench"], torque="2 N·m", note="The shaft stands 1 mm out of the post on the inside. Then tighten the two pinch bolts and press in the rubber rings.",),
    dict(id="B1", title="Bar bracket on the deck", view=(.8, 1.0, -.75), base=[], new=[P("deck"), P("diff_bracket", (0, 0, 45)), S("J17", "", 40),
         S("J16", "balance-bar pivot bolt", 55, 0, only="head"), T(2, "rivet nut M4 (hatch, not drawn)")], view2=(.8, 1.0, .75),
         glue="243", note="Top picture: seen from below. Bottom picture: from above. The long middle bolt is stainless (A2) and stays in the bracket for good."),
    dict(id="B2", title="Two posts under the hatch", view=(.8, 1.0, -.75), base=[], new=[P("deck_hatch"), P("hatch_posts", (0, 0, -45))],
         note="Glue them to the underside of the hatch. They hold the batteries down."),
    dict(id="C1", title="Brain board on its shelf", view=OUT, base=[], new=[P("elec_shelf"), P("standoffs_brain", (0, 0, 28)), P("brain", (0, 0, 62)),
         S("J25", "brain carrier standoff", 32), S("J25", "brain carrier to standoff", 90)], note="Touch bare metal first: static can kill the board."),
    dict(id="D1", title="Three laser sensors", view=(-1.0, .55, .75), base=[], new=[P("nose_bracket"), P("tof_F", (-45, 0, 10)), P("tof_FL", (-45, 20, 10)),
         P("tof_FR", (-45, -20, 10)), T(6, "screw M2 x 6 for plastic"), T(2, "heat-set insert M3")], tools=["PH1 screwdriver", "soldering iron"],
         note="Melt the two inserts into the bracket first. Each chip looks out through its window."),
    dict(id="D2", title="Floor sensors, front and rear", view=(.5, 1.2, .7), at={"grid_bracket_rear": (300, 0, 0), "grid_R": (300, 0, 0)}, base=[], new=[P("grid_bracket_front"), P("grid_FL", (40, 0, 5)), P("grid_FR", (40, 0, 5)),
         P("grid_bracket_rear"), P("grid_RL", (-40, 0, 5)), P("grid_RR", (-40, 0, 5)), T(8, "screw M2 x 6, or a drop of glue")],
         tools=["PH1 screwdriver"], note="Front bracket on the left, rear bracket on the right. Mark F and R on them: the angles differ."),
    dict(id="E1", title="Batteries into their tray", view=OUT, base=[], new=[P("battery_tray"), P("motor_pack", (0, 0, 45)), P("control_pack", (0, 0, 85)),
         P("tray_handle", (0, 0, 125)), T(1, "strap")], note="The motor pack goes below, the control pack on top. The handle clips over the walls.",
         warn="Cover the battery plugs with tape. A short circuit can start a fire."),
    dict(id="F1", title="Rear arm: ring and plates", view=OUT, base=[], ss=LR, new=[P("rocker_{s}"), P("rocker_ring_{s}", (0, -45, 0)), P("rocker_doubler_{s}", (0, 45, 0)),
         P("rocker_root_{s}", (0, -45, 0)), S("J03", "dowel", 75), S("J03", "rear doubler", 80), S("J16", "rear arm root", 75, 85)],
         glue="243", tools=["3H7 reamer"], note="Dowels first, then screws. Bore the bearing seat (42H7) after this, through all layers at once.",
         warn="Make one left and one right: they are mirror images."),
    dict(id="F2", title="Rear arm: square tube", view=OUT, base=["F1"], ss=LR, new=[P("rocker_tube_{s}", (0, 45, 0)), P("rocker_tsp_{s}", (0, 95, 0)), P("spacer_knee_rear_{s}", (0, 95, 0), 0),
         P("rocker_sw_a_{s}", (0, 135, 0)), P("rocker_sw_b_{s}", (0, 135, 0)), S("J16", "rocker tube joint", 45, 165)],
         note="The small sleeves sit inside the tube, on the bolts, so the bolts can't crush it. The fifth, larger sleeve is for the knee pin: ream its hole to 8H7.", tools=["8H7 reamer"]),
    dict(id="F3", title="Rear arm: bearings", view=OUT, base=["F1", "F2"], ss=LR, new=[P("bearing_rocker_a_{s}", (0, 45, 0)), P("bearing_rocker_b_{s}", (0, 75, 0))],
         glue="641", tools=["press or vice"], note="Side by side, flush with both faces.", warn="Glue on the outer ring only. Glue inside the bearing ruins it."),
    dict(id="G1", title="Front arm: ring and plates", view=OUT, base=[], ss=LR, new=[P("front_arm_{s}"), P("front_ring_{s}", (0, -45, 0)), P("front_doubler_{s}", (0, 45, 0)),
         S("J04", "dowel", 75), S("J04", "front doubler", 80)], glue="243", tools=["3H7 reamer"],
         note="Dowels first, then screws. Bore the bearing seat (42H7) after this.", warn="Make one left and one right: they are mirror images."),
    dict(id="G2", title="Front arm: square tube", view=INS, base=["G1"], ss=LR, new=[P("front_arm_tube_{s}", (0, -45, 0)), P("front_arm_tsp_{s}", (0, -90, 0)),
         P("front_sw_a_{s}", (0, -125, 0)), P("front_sw_b_{s}", (0, -125, 0)), P("front_dbl_b_{s}", (0, 40, 0)), S("J16", "front_arm tube joint", 170, 60)],
         note="Seen from the inside of the robot. The heads sit flush on this side. Ream the pin holes: 8H7 at the top, 10H7 for the bogie bolt.", tools=["8H7 reamer", "10H7 reamer"]),
    dict(id="G3", title="Front arm: bearings", view=OUT, base=["G1", "G2"], ss=LR, new=[P("bearing_front_a_{s}", (0, 40, 0)), P("spacer_shaft_{s}", (0, 60, 0), 3),
         P("bearing_front_b_{s}", (0, 80, 0))], glue="641", tools=["press or vice"], note="The thin 1 mm ring goes between them. The inner bearing is flush; the outer one stands 1 mm out."),
    dict(id="H1", title="Bogie: rings", view=OUT, base=[], ss=LR, new=[P("bogie_{s}"), P("bogie_ring_in_{s}", (0, 45, 0)), P("bogie_ring_out_{s}", (0, 80, 0)),
         S("J05", "dowel", 45), S("J05", "bogie arm and inner ring", 45)], glue="243", tools=["3H7 reamer"],
         note="The screws go in from the inside. Use the stainless (A2) ones here: an angle sensor with a magnet sits close by. Bore the bearing seat (32H7) after this.", warn="Make one left and one right: they are mirror images."),
    dict(id="H2", arrow_at=(330, 1150), title="Bogie: two square tubes", view=OUT, base=["H1"], ss=LR, new=[P("bogie_tube_m_{s}", (0, 45, 0)), P("bogie_tube_f_{s}", (0, 45, 0)), P("bogie_tsp_m_{s}", (0, 90, 0)),
         P("bogie_tsp_f_{s}", (0, 90, 0)), P("bogie_sw_ma_{s}", (0, 125, 0)), P("bogie_sw_mb_{s}", (0, 125, 0)), P("bogie_sw_fa_{s}", (0, 125, 0)),
         P("bogie_sw_fb_{s}", (0, 125, 0)), S("J16", "bogie_", 45, 155)], note="Same idea as the rear arm: sleeves inside the tube, plates outside."),
    dict(id="H3", title="Bogie: bearings", view=OUT, base=["H1", "H2"], ss=LR, new=[P("bearing_bogie_a_{s}", (0, 45, 0)), P("bearing_bogie_b_{s}", (0, 80, 0)),
         T(1, "inner spacer 12 x 16 x 1 mm (between them)")], glue="641", tools=["press or vice"], note="Put the 1 mm inner spacer between the two bearings."),
    dict(id="J1", title="Corner plate on its arm", view=OUT, base=["H1", "H2"], ss=LR, cs="FMR", new=[P("head_{c}_{s}", (0, 60, 0)), S("J06|J07", "dowel", 95),
         S("J06|J07", "corner head {c}", 105, 30)], tools=["3H7 reamer"], also=["F1", "F2"],
         note="One on each rear arm, two on each bogie. Dowels first, then screws.", warn="The rear plate is a different shape: check the letter F, M or R."),
    dict(id="J2", title="Seat plates: the four corners that steer", view=(1, 1.25, .45), base=["H1", "H2", "J1"], ss=LR, cs="FR", new=[P("head_doubler_{c}_{s}", (0, 0, -40)),
         P("head_pad_{c}_{s}", (0, 0, 45)), P("standoffs_{c}_{s}", (0, 0, 75)), S("J08", "head doubler {c}", 75)], tools=["22H7 reamer", "printed square jig"],
         note="The four brass posts hold the plates together; the servo sits on them later. Ream the bearing hole with the jig, square to the arm."),
    dict(id="J3", title="Seat plates: the two middle corners", view=(1, 1.25, .45), base=["H1", "H2", "J1"], ss=LR, cs="M", new=[P("head_doubler_{c}_{s}", (0, 0, -40)),
         P("head_pad_{c}_{s}", (0, 0, 45)), S("J08", "head doubler {c}", 75, 70)], tools=["22H7 reamer", "printed square jig"],
         note="Same plates, but with lock nuts: the middle wheels don't steer."),
    dict(id="J4", title="Corner bearings", view=(1, 1.25, .45), base=["H1", "H2", "J1", "J2"], ss=LR, cs="FMR", new=[P("bearing_head_a_{c}_{s}", (0, 0, -45)),
         P("spacer_kingpin_{c}_{s}", (0, 0, 35), 1), P("bearing_head_b_{c}_{s}", (0, 0, 62))], glue="641",
         note="One bearing from below, one from above, with the 4 mm sleeve trapped between them.", warn="Glue on the outer ring only."),
    dict(id="K1", title="Motor on its wheel plate", view=(1, 1.25, .5), base=[], ss=LR, cs="FMR", new=[P("knuckle_{c}_{s}"), P("motor_{c}_{s}", (0, -75, 0)), P("motor_shaft_{c}_{s}", (0, -75, 0)),
         S("J10", "motor {c} to", 45)], glue="243", note="The cable leaves the motor upward and toward the robot. Mark every tight screw: the wheel hides them.",
         warn="Never use a longer screw: it can push into the motor and break it."),
    dict(id="L1", title="Clamp on the servo disc", view=(1, 1.25, .75), base=[], ss=LR, cs="FR", new=[P("steer_clamp_{c}_{s}"), P("horn_{c}_{s}", (0, 0, 22)), S("J38", "servo disc {c} to clamp", 22)],
         glue="243", tools=["hex key 2 mm", "3.4 mm drill and countersink"], note="Open the disc's four holes to 3.4 mm and countersink them: the screw heads must sit flush.",
         warn="Buy the disc and measure it before the clamp is made. Sellers' sizes differ."),
    dict(id="L2", title="Servo on its plate", view=(1, 1.25, .75), base=[], ss=LR, cs="FR", new=[P("servo_plate_{c}_{s}"), P("servo_{c}_{s}", (0, 0, 40)), S("J13", "servo {c} ear", 75)], glue="243", tools=["hex key 3 mm"],
         note="The toothed shaft points down through the plate."),
    dict(id="L3", title="Disc and clamp on the servo", view=(1, 1.25, -.75), base=["L2"], ss=LR, cs="FR", new=[U("L1", (0, 0, -28)), S("J38", "servo disc {c} centre screw", 62)], glue="243",
         note="Seen from below. Turn the servo's shaft slowly from stop to stop and leave it in the middle. Push the disc onto the teeth. The centre screw comes with the servo; it goes in through the clamp."),
    # ------------------------------------------------------------------ part 2: the build
    dict(id="1", title="Drive board", view=TOP, base="robot", new=[P("pin_tray", (0, 0, 45)), P("standoffs_drive", (0, 0, 45)), P("drive_board", (0, 0, 90)),
         S("J24", "drive board standoff", 45), S("J24", "drive board to standoff", 125)], start=["A"], note="Tap in the two small battery pins too. Start with the body tray, unit A."),
    dict(id="2", title="Small boards on the floor", view=TOP, base="robot", new=[P("standoffs_imu", (0, 0, 45)), P("imu", (0, 0, 75)), P("standoffs_grid_hub", (0, 0, 45)), P("grid_hub", (0, 0, 75)),
         P("bec", (0, 0, 60)), T(4, "nylon screw M3 x 6 (tilt sensor)"), T(4, "small screw (sensor hub)"), T(2, "small screw (servo supply)")], tools=["PH2 screwdriver"],
         note="The arrow X on the tilt sensor points to the front of the robot."),
    dict(id="3", title="Relays and plug brackets", view=(-.8, 1.0, 1.1), base="robot", new=[P("relay_k1", (0, 0, 70)), P("relay_k2", (0, 0, 70)), P("plug_bracket_L", (0, 0, 80)), P("plug_bracket_Rt", (0, 0, 80)),
         P("inline_plugs_L", (0, 0, 120)), P("inline_plugs_Rt", (0, 0, 120)), S("J29", "", 45, 110), T(2, "screw M3 x 10 and nut (relays)"), T(2, "foam tape pad 20 x 20")],
         note="The plugs come with the cables. The relays plug into their sockets after wiring."),
    dict(id="4", title="Brain shelf", view=OUT, base="robot", new=[P("standoffs_shelf", (0, 0, 45)), U("C", (0, 0, 95)), S("J25", "shelf standoff", 45), S("J25", "shelf to standoff", 165)],
         stop="STOP. Wire the drive board, relays and plug tails first (wiring chapter). The shelf covers them."),
    dict(id="5", title="Four motor drivers on the side walls", view=(.7, 1.2, 1.0), hide=["elec_shelf", "brain", "standoffs_brain", "standoffs_shelf", "fast_body_J25"], base="robot", new=[P("standoffs_mdd3a_1", (0, -30, 0)), P("standoffs_mdd3a_2", (0, -30, 0)), P("mdd3a_1", (0, -55, 0)), P("mdd3a_2", (0, -55, 0)),
         P("standoffs_mdd3a_3", (0, 30, 0)), P("standoffs_mdd3a_4", (0, 30, 0)), P("mdd3a_3", (0, 55, 0)), P("mdd3a_4", (0, 55, 0)), S("J26", "standoff to the side wall", 45), S("J26", "motor driver to standoff", 75)],
         note="The shelf is left out of this picture. Two drivers on each side, components facing inward. Screws from outside hold the posts; short screws hold the boards."),
    dict(id="6", title="Rear wall: switches, RESET, floor sensors", view=(-1.25, .55, .5), base="robot", new=[P("switch_motor", (-55, 0, 0)), P("switch_control", (-55, 0, 0)), P("reset_button", (-125, 0, 0)),
         P("grid_bracket_rear", (-70, 0, -15)), P("grid_RL", (-70, 0, -15)), P("grid_RR", (-70, 0, -15)), T(2, "screw M3 and lock nut (sensor bracket)")], fromunits=["D2"], tools=["16 mm spanner", "PH1 screwdriver"],
         note="The switches click into their holes. The RESET button's nut goes on inside."),
    dict(id="7", title="Front wall: laser and floor sensors", view=(1.0, .5, .85), base="robot", new=[P("nose_bracket", (-20, 0, 75)), P("tof_F", (-20, 0, 75)), P("tof_FL", (-20, 0, 75)), P("tof_FR", (-20, 0, 75)),
         P("grid_bracket_front", (70, 0, 0)), P("grid_FL", (70, 0, 0)), P("grid_FR", (70, 0, 0)), T(2, "screw M3 x 8 (laser bracket)"), T(2, "screw M3 and lock nut (floor bracket)")], fromunits=["D1", "D2"], tools=["PH1 screwdriver"],
         note="Lasers inside, looking through the three windows. Floor sensors outside, looking down."),
    dict(id="8", title="Deck and emergency stop", view=(.6, .9, .9), base="robot", new=[U("B1", (0, 0, 80)), P("estop", (0, 0, 150), 0), P("estop", (0, 0, 150), 1), P("estop", (0, 0, 55), 2), P("estop", (0, 0, 20), 3), S("J20", "", 125)], torque="hand-tight", tools=["32 mm spanner"], stop="STOP. All boards must be wired and checked before the deck goes on.",
         note="The red button goes through the deck from above. Its ring nut and contact block go on from below, then its wires go to the relays."),
    dict(id="9", title="Pins and ball joint on the rear arm", view=OUT, base=[], ss=LR, start=["F", "J:R"], new=[P("pin_knee_rear_{s}", (0, 55, 0)), P("spacer_knee_rear_{s}", (0, 28, 0), 1), P("horn_ball_{s}", (0, -35, 0)),
         S("J14", "rear knee pin e-clip", 40)], tools=["clip pliers"], note="On the table. The big clip locks the pin on the inside: you can't reach it once the arm is on."),
    dict(id="10", title="Rear arms onto the shafts", view=OUT, base="robot", ss=LR, new=[P("spacer_shaft_{s}", (0, 45, 0), 0), U("F", (0, 120, 0)), U("J:R", (0, 120, 0)), U("9", (0, 120, 0))],
         note="First the 6 mm ring, then the arm. It must turn freely, 2 mm away from the wall."),
    dict(id="11", title="Balance bar", view=(.7, 1.0, .95), base="robot", new=[P("diff_bar", (0, 0, 35)), S("J16", "balance-bar pivot bolt", 0, 65, only="nut"), P("sensor_cap_diff", (0, 0, 105)), P("bar_ball_L", (0, 0, 70)), P("bar_ball_Rt", (0, 0, 70)),
         P("link_L", (0, 45, 45)), P("link_Rt", (0, -45, 45)), T(1, "magnet, on the bolt's end")],
         note="Tighten the lock nut only until the play is gone: the bar must swing. Set both links to the same length, so the bar sits square."),
    dict(id="12", arrows=1, title="Pins and bogie bolt on the front arm", view=INS, base=[], ss=LR, start=["G"], new=[P("bogie_bolt_{s}", (0, 60, 0)), P("bogie_nut_{s}", (0, -30, 0), 0), P("bogie_nut_{s}", (0, -45, 0), 1),
         P("pin_knee_front_{s}", (0, 55, 0)), S("J14", "front knee pin nut", -45), P("pin_damper_top_{s}", (0, 50, 0)), S("J15", "=pin e-clip", 35, only="inner")],
         tools=["torque wrench", "16 mm spanner"], torque="17 N·m (M10 nut)", glue="paste", note="On the table, seen from the inside. Paste goes on the big bolt's thread: titanium seizes."),
    dict(id="13", title="Front arms onto the shafts", view=OUT, base="robot", ss=LR, new=[P("spacer_shaft_{s}", (0, 25, 0), 1), U("G", (0, 95, 0)), U("12", (0, 95, 0)), P("spacer_shaft_{s}", (0, 150, 0), 2), S("J02", "circlip", -175), T(1, "thin shims 25 x 35 (as needed)")],
         tools=["circlip pliers"], note="1 mm ring, arm, 1 mm ring, circlip. If you feel play under the circlip, add a thin shim."),
    dict(id="14", title="Knee actuators", view=OUT, base="robot", ss=LR, new=[P("actuator_{s}", (0, 60, 0)), P("actuator_rod_{s}", (0, 60, 0)), P("spacer_knee_rear_{s}", (0, 90, 0), 2), P("spacer_knee_front_{s}", (0, 90, 0)), S("J14", "=pin e-clip", -110)],
         tools=["clip pliers"], note="The motor end goes to the rear.", warn="Do not force the rod: it moves slowly, with a screw inside."),
    dict(id="15", title="Bogies", view=OUT, base="robot", ss=LR, new=[U("H", (0, 80, 0)), U("J:F", (0, 80, 0)), U("J:M", (0, 80, 0)), P("bogie_nut_{s}", (0, 135, 0), 2), P("pin_damper_bottom_{s}", (0, 45, 0))],
         glue="243", tools=["16 mm spanner"], torque="snug", note="Screw the small damper pin into the bogie first. The bogie must swing freely on its bolt."),
    dict(id="16", title="Oil dampers", view=OUT, base="robot", ss=LR, new=[P("damper_{s}", (0, 60, 0)), P("damper_rod_{s}", (0, 60, 0)), S("J15", "=pin e-clip", -85, only="outer"), T(1, "spacer 4.5 mm (on the rod, inside the damper)")],
         tools=["clip pliers"], note="Take the spring off and put the 4.5 mm spacer on the rod inside: it limits the bogie's swing."),
    dict(id="17", title="Angle sensors on the bogies", view=OUT, base="robot", ss=LR, new=[P("sensor_cap_bogie_{s}", (0, 60, 0)), T(1, "magnet, on the bolt's end"), T(2, "screw M2 x 6 (sensor board)")],
         tools=["PH1 screwdriver"], note="About 1 mm of air between magnet and sensor. Centre the cap on the ring."),
    dict(id="18", arrows=1, title="Hang the six wheel plates", view=OUT, base="robot", ss=LR, cs="FMR", new=[P("kingpin_{c}_{s}", (0, 0, 60)), P("spacer_kingpin_{c}_{s}", (0, 0, -20), 0), U("K", (0, 0, -55)), P("kingpin_nut_{c}_{s}", (0, 0, -75)), T(1, "thin shims 8 x 14 (as needed)")],
         tools=["hex key 4 mm", "10 mm spanner", "torque wrench"], torque="6 N·m (M6 nut)", glue="243", note="The 2 mm ring goes between the plate and the bearing. If the plate rocks, add a shim under the bolt's head. Paint a line across the nut and the plate: the servo turns the wheel through this nut's grip."),
    dict(id="19", title="Lock the two middle corners", view=(1, 1.25, .35), base="robot", ss=LR, cs="M", new=[S("J09", "middle corner lock", 50, 35), T(2, "spacer M3 x 3 mm (between the plates)")],
         note="Only the middle corners. These two bolts stop them from turning."),
    dict(id="20", title="Wheel hubs", view=(.8, 1.3, .4), base="robot", ss=LR, cs="FMR", new=[P("hub_{c}_{s}", (0, 50, 0)), T(1, "set screw M3 (in the hub)")], tools=["hex key 1.5 mm"], glue="243",
         note="Push the hub fully home. The set screw presses on the flat side of the shaft."),
    dict(id="21", title="Steering servos onto their posts", view=(1, 1.25, .75), base="robot", ss=LR, cs="FR", new=[U("L2", (0, 0, 60)), U("L3", (0, 0, 60)), S("J13", "servo plate {c}", 95)], tools=["hex key 2 mm"],
         note="Only the four outer corners. The clamp goes over the round head of the wheel bolt. The servo's body points to the middle of the robot. Leave the plate's screws loose for now."),
    dict(id="22", title="Set the wheel straight, then clamp", view=(1, 1.25, .35), base="robot", ss=LR, cs="FR", new=[S("J38", "steering clamp screw {c}", 40)], tools=["hex key 2.5 mm", "torque screwdriver"], torque="1 N·m (clamp screw)",
         show=("servo_F_L", "knuckle_F_L"), tint=("steer_clamp_F_L",),
         note="Servo in the middle of its travel, wheel plate straight ahead. Tighten the clamp screw, then the plate's four screws. The same screw lets you set the wheel again later."),
    dict(id="23", title="Wheels", view=(.8, 1.3, .4), base="robot", ss=LR, cs="FMR", new=[P("wheel_{c}_{s}", (0, 90, 0)), T(1, "screw M3 x 8")], tools=["hex key 2 mm"], note="The wheel slides onto the six-sided hub. One screw holds it."),
    dict(id="24", title="Batteries and hatch, last of all", view=(-.6, 1.0, .95), base="robot", new=[U("E", (0, 0, 120)), U("B2", (0, 0, 190)), S("J21", "", 220)],
         stop="STOP. Do all the checks on the next page before the batteries go in.", note="The tray drops onto its two pins. The hatch screws only need your fingers."),
]
