"""Carrier PCB rev 1 layout (CP-P4, D-023): places the parts from carrier.py, routes with Freerouting, pours ground,
checks DRC and writes the fab pack. Run with KiCad 10's Python (pcbnew); the placement data below is plain Python, so
the tests can read it with any Python.

    "<KiCad 10>/bin/python.exe" product/rover/pcb/layout.py     (per-user install: %LOCALAPPDATA%/Programs/KiCad/10.0)
Needs Freerouting 1.9.0 (jar, Java 17+; FREEROUTING / JAVA env vars, defaults below). It opens its window while it
routes (about 2 minutes) and runs with -da (no usage reporting). The 2.5.0 native CLI crashes on this board.
Writes product/rover/pcb/: carrier.kicad_pcb / .kicad_pro, fab/ (Gerbers zip, drill, BOM, placement, DRC report),
carrier.step, carrier_top.png, carrier_bottom.png.

Robot frame (x forward, y left): the board sits on the top deck's rear half, on 4 x 6 mm standoffs at deck grid
holes. KiCad's y axis points down, so KiCad (X, Y) = (OX + x, OY - y). Every position here is in robot mm.
"""
import os
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import carrier as C  # noqa: E402

PCB = HERE / "carrier.kicad_pcb"
FAB = HERE / "fab"
# KiCad 10: KICAD_BIN env var, else the KiCad whose Python runs this script, else the per-user install folder.
_KICAD_HERE = Path(sys.executable).parent
KICAD_BIN = Path(os.environ.get("KICAD_BIN") or (_KICAD_HERE if (_KICAD_HERE / "kicad-cli.exe").exists()
                 else Path(os.environ.get("LOCALAPPDATA", "")) / "Programs" / "KiCad" / "10.0" / "bin"))
KICAD_FP = KICAD_BIN.parent / "share" / "kicad" / "footprints"
FREEROUTING = Path(os.environ.get("FREEROUTING", "D:/Tools/freerouting/freerouting-1.9.0.jar"))
JAVA = Path(os.environ.get("JAVA", "D:/jdk17/bin/java.exe"))
OX, OY = 150.0, 100.0

# ---- board (robot mm) ----
BOARD = {"x0": -105.0, "x1": 55.0, "y0": -53.0, "y1": 53.0}       # 160 x 106 mm (deck columns at y +/-60)
CABLE_CUT = (0.0, 0.0, 13.0)                                       # x, y, radius: 1 mm all round the deck's 24 mm cable hole
MOUNT_HOLES = [(-100.0, 40.0), (-100.0, -40.0), (40.0, 40.0), (40.0, -40.0)]   # deck grid points (20 mm pitch)
DECK_PITCH = 20.0
COPPER_OZ = 1.0

# ref: (x, y, rotation deg CCW, side note). x, y is the footprint origin (pad 1 for connectors and passives).
PLACE = {
    # Power block, right front: battery plug, fuse, switch terminal, driver supply terminals, bulk capacitor
    "J1": (-13.0, -39.5, 180, "battery plug, mating face at the right-side board edge"),
    "F1": (1.0, -38.5, 0, ""),
    "J2": (24.0, -47.2, 90, "2 wires to the motor switch on the rear flange (D-025: moved down for R11)"),
    "R11": (26.58, -36.0, 180, "motor current shunt, standing; pad 1 (switch side) under the body (D-025)"),
    "U3": (53.2, -51.0, 270, "INA219 module socket by the front-right corner, under J16 (its 3V3, SDA, SCL); "
                             "the module stands in it"),
    "J4": (24.0, -27.5, 0, "right MDD3A VB+ / VB-"),
    "J3": (11.0, -21.5, 0, "left MDD3A VB+ / VB-"),
    "C1": (0.0, -30.0, 0, ""),
    "F2": (-7.0, -29.0, 180, ""),
    # Driver cables (MDD3As on standoffs at the rear, input pins at their rear edge)
    "J5": (-100.0, 4.0, 0, "left MDD3A cable"),
    "J6": (-100.0, -4.0, 0, "right MDD3A cable"),
    # ESP32-S3-DevKitC-1: rows 25.4 mm apart, pin 1 (3V3) at the antenna end (-y), USB end at +y (left side)
    "J7": (-19.3, -26.67, 180, "DevKitC-1 header J1"),
    "J8": (-44.7, -26.67, 180, "DevKitC-1 header J3"),
    # 5 V regulator and diode, left front
    "U2": (8.0, 40.0, 0, ""),
    "D1": (-2.5, 20.0, 180, ""),
    "C2": (1.0, 19.0, 0, ""),
    # Encoder plugs beside the cable hole
    "J9": (18.0, 4.0, 90, "FL encoder"),
    "J10": (26.0, 4.0, 90, "RL encoder"),
    "J11": (18.0, -12.0, 90, "FR encoder"),
    "J12": (26.0, -12.0, 90, "RR encoder"),
    # I2C ports and pack header, column A
    "J13": (36.0, 20.0, 90, "IMU"),
    "J14": (36.0, 4.0, 90, "spare I2C; forklift: PCA9685 steering servo board"),
    "J18": (36.5, -12.0, 0, "pack header"),
    # Laser sensor ports, front edge (column B)
    "J15": (49.0, 22.0, 90, "laser front-left"),
    "J17": (49.0, -5.0, 90, "laser front"),
    "J16": (49.0, -32.0, 90, "laser front-right"),
    # Small parts in the strip between the MDD3As and the DevKit (low parts only)
    "R1": (-53.5, 36.0, 90, ""), "R2": (-53.5, 22.0, 90, ""), "C3": (-53.5, 8.0, 90, ""),
    "R3": (-53.5, -6.0, 90, ""), "R4": (-53.5, -20.0, 90, ""), "R10": (-53.5, -34.0, 90, ""),
    "D2": (-53.5, -48.0, 90, ""),
    "R5": (-49.5, 36.0, 90, ""), "R6": (-49.5, 22.0, 90, ""), "R7": (-49.5, 8.0, 90, ""),
    "R8": (-49.5, -6.0, 90, ""), "R9": (-49.5, -20.0, 90, ""),
    # Servo supply (D-024): fused battery out to the forklift pack's 6 V module, in the clear space by the IMU plug
    "J19": (17.0, 22.5, 180, "servo supply out (forklift pack)"),
    "F3": (29.0, 23.0, 180, ""),
    # Buzzer and its transistor at the DevKit's antenna end
    # Control pack in (D-025): front-left corner, by the regulator's input end
    "J20": (38.58, 49.5, 180, "control pack: + from its switch, - from the pack"),
    "F4": (47.5, 44.0, 270, "control pack fuse"),
    "BZ1": (-40.0, -43.5, 0, ""),
    "Q1": (-27.0, -42.0, 0, ""),
}
# MDD3A boards on 4 x M3 x 10 mm standoffs (footprint = 4 holes + outline), centre and rotation
MDD3A_MOUNTS = {"MD1": (-80.4, 29.0, 0, "left MDD3A"), "MD2": (-80.4, -29.0, 0, "right MDD3A")}
MDD3A_SIZE = (48.26, 41.66)        # Supplier-published (Cytron datasheet figure 2)
DEVKIT_OUTLINE = (-46.0, -34.5, -18.0, 34.5)      # x0, y0, x1, y1 (Assumption: 69 x 28 mm board)
ANTENNA_KEEPOUT = (-46.0, -36.0, -18.0, -28.6)    # no copper under the Wi-Fi antenna end
POWER_KEEPOUT_B = (-17.0, -52.5, 20.0, -30.0)     # bottom layer stays solid ground under the power block
# D-025: the same block east of x 20, minus a slot (y -34.5..-40) for R11's VIN- sense line on the bottom layer
POWER_KEEPOUT_B_MORE = [(20.0, -34.5, 30.0, -30.0), (20.0, -52.5, 30.0, -40.0)]

# High-current copper drawn before routing (top layer), locked. (net, width mm, design current A, [points]).
# Currents (Calculated, carrier.py CURRENTS): 4 motors stalled 8.2 A, one driver 4.1 A, pack feed 1.1 A (PTC).
POWER_TRACKS = [
    ("BAT_IN", 6.0, 8.2, [(-7.0, -39.5), (1.0, -39.5)]),          # J1 BAT+ to F1 pad 1
    ("BAT_FUSED", 5.5, 8.2, [(12.5, -41.0), (18.3, -47.2), (24.0, -47.2)]),   # F1 pad 2 to J2 IN, under J2 OUT
    ("VMOT", 3.5, 5.2, [(24.0, -27.0), (11.0, -27.0)]),           # left driver + pack feed
    ("VMOT", 2.5, 4.1, [(11.0, -27.0), (11.0, -21.5)]),           # J3 VB+ (left driver)
    ("VMOT", 2.5, 1.1, [(11.0, -27.0), (-7.0, -27.0), (-7.0, -29.0)]),   # C1 and F2 (pack feed)
    ("VMOT", 2.5, 1.1, [(0.0, -27.0), (0.0, -30.0)]),
    # Control pack (D-025), hand-drawn along the top edge so the router keeps its corridor under U2 for I2C
    ("CTRL_IN", 0.8, 0.57, [(38.58, 49.5), (43.0, 49.5), (47.5, 45.0), (47.5, 44.0)]),            # J20 VIN -> F4.1
    ("VCTRL", 0.8, 0.57, [(46.3, 38.9), (51.0, 40.5), (51.0, 51.8), (-11.3, 51.8), (-11.3, 47.9)]),  # F4.2 -> U2 IN+
]
# Short necks through the shunt (D-025): J2 OUT -> R11 -> J4 VB+. Under 8 mm long, so they are sized for a 20 C
# rise (IPC-2221 is for long tracks; the wide copper either side carries the heat away). (net, width, A, pts, rise C)
POWER_NECKS = [
    ("VMOT_SW", 4.0, 8.2, [(24.0, -42.12), (26.58, -38.5), (26.58, -36.0)], 20.0),
    ("VMOT", 4.0, 8.2, [(21.5, -36.0), (21.5, -30.0), (24.0, -27.5)], 20.0),
]
# Kelvin sense lines (D-025): straight from R11's pads to the INA219 socket, so no motor current flows in them
# (net, width, layer, points): VIN+ on top; VIN- on the bottom, through a slot in the ground keepout under R11
SENSE_TRACKS = [
    ("VMOT", 0.3, "B", [(21.5, -36.0), (23.5, -38.6), (29.5, -38.6), (36.5, -47.5), (43.04, -47.5),
                        (43.04, -51.0)]),                                                            # pad 2 -> VIN-
    ("VMOT_SW", 0.3, "F", [(26.58, -36.0), (29.0, -39.0), (36.0, -46.0), (40.5, -50.5), (40.5, -51.0)]),  # pad 1 -> VIN+
    # U3's own supply and I2C, hand-drawn to the front-right laser plug J16 just above it (the router then keeps
    # the I2C bus as it was)
    ("+3V3", 0.3, "B", [(53.2, -51.0), (53.2, -31.0), (50.5, -29.5), (49.0, -29.5)]),
    ("SCL", 0.3, "F", [(48.12, -51.0), (51.8, -47.3), (51.8, -27.0), (49.0, -24.5)]),
    ("SDA", 0.3, "B", [(45.58, -51.0), (45.58, -46.5), (47.0, -45.0), (47.0, -28.5), (49.0, -27.0)]),
]
POWER_NETS = ["BAT_IN", "BAT_FUSED", "VMOT_SW", "VMOT", "GND", "5V_REG", "+5V", "VBAT_PACK", "VBAT_SERVO",
              "CTRL_IN", "VCTRL"]
FULL_ZONE_PADS = ["J1", "J3", "J4", "C1", "J19"]     # solid (not thermal) ground connection: high current
FULL_ZONE_PADS += ["J20", "U3"]                      # D-025: small parts, spokes would crowd them
FULL_ZONE_PADS += ["J5", "J6", "J9", "J10", "J11", "J12", "J13", "J14", "J15", "J16", "J17", "J18"]  # small plugs: tracks crowd spokes
CABLE_KEEPOUT_R = 14.2                        # no tracks within 1.2 mm of the cable cut-out

SILK = [
    ("FRONT ->", -80.0, -51.2, 1.5),
    ("Salbotics carrier rev 1", -30.0, 50.5, 1.5),
    ("USB", -32.0, 40.0, 1.5),
    ("MDD3A LEFT on standoffs", -80.4, 29.0, 1.5),
    ("MDD3A RIGHT on standoffs", -80.4, -29.0, 1.5),
    ("ESP32-S3-DevKitC-1", -32.0, 0.0, 1.5),
    ("CABLES", 0.0, 0.0, 1.5),
]
LABELS = {  # cable tags (product/rover/wiring.py, CP-P10): the tag on each pre-made cable is printed by its plug
    "J1": "BAT", "J2": "SW", "J3": "PWR-L", "J4": "PWR-R", "J5": "SIG-L", "J6": "SIG-R", "J9": "MOT-FL",
    "J10": "MOT-RL", "J11": "MOT-FR", "J12": "MOT-RR", "J13": "IMU", "J14": "I2C", "J15": "LAS-FL",
    "J16": "LAS-FR", "J17": "LAS-F", "J18": "PACK", "J19": "SERVO", "J20": "CTRL"}
# Tags that would land under a neighbouring part get a fixed spot in clear space: (x, y, angle deg), robot mm
LABEL_POS = {"J5": (-79.0, 4.5, 0), "J6": (-79.0, -3.5, 0), "J9": (14.0, 8.0, 90), "J11": (14.0, -8.0, 90),
             "J10": (26.5, 15.8, 0), "J12": (26.5, -16.6, 0), "J3": (3.5, -19.5, 0), "J4": (26.5, -19.4, 0),
             "J2": (16.0, -51.0, 0), "J19": (13.5, 15.9, 0), "J20": (47.5, 50.5, 0)}


def on_grid(x, y, pitch=DECK_PITCH):
    return abs(x / pitch - round(x / pitch)) < 1e-9 and abs(y / pitch - round(y / pitch)) < 1e-9


def board_size():
    return BOARD["x1"] - BOARD["x0"], BOARD["y1"] - BOARD["y0"]


# ---------------------------------------------------------------- KiCad part (needs pcbnew)
def build():
    import pcbnew as P

    def V(x, y):
        return P.VECTOR2I(P.FromMM(OX + x), P.FromMM(OY - y))

    board = P.NewBoard(str(PCB))
    ds = board.GetDesignSettings()
    ds.SetCopperLayerCount(2)
    ds.m_TrackMinWidth = P.FromMM(0.2)
    ds.m_MinClearance = P.FromMM(0.2)
    ds.m_ViasMinSize = P.FromMM(0.6)
    ds.m_MinThroughDrill = P.FromMM(0.3)
    ds.m_HoleClearance = P.FromMM(0.25)
    ds.m_CopperEdgeClearance = P.FromMM(0.4)
    ns = ds.m_NetSettings
    dflt = ns.GetDefaultNetclass()
    dflt.SetTrackWidth(P.FromMM(0.3))
    dflt.SetClearance(P.FromMM(0.2))
    dflt.SetViaDiameter(P.FromMM(0.8))
    dflt.SetViaDrill(P.FromMM(0.4))
    pw = P.NETCLASS("Power")
    pw.SetTrackWidth(P.FromMM(0.8))
    pw.SetClearance(P.FromMM(0.25))
    pw.SetViaDiameter(P.FromMM(1.2))
    pw.SetViaDrill(P.FromMM(0.6))
    ns.SetNetclass("Power", pw)

    n = C.nets()
    netinfo = {}
    for name in sorted(n):
        ni = P.NETINFO_ITEM(board, name)
        board.Add(ni)
        netinfo[name] = ni
        if name in POWER_NETS:
            ns.SetNetclassPatternAssignment(name, "Power")
    node_net = {node: net for net, nodes in n.items() for node in nodes}

    def load(fp):
        lib, name = fp.split(":")
        path = HERE / "Salbotics.pretty" if lib == "Salbotics" else KICAD_FP / f"{lib}.pretty"
        m = P.FootprintLoad(str(path), name)
        assert m is not None, f"footprint {fp} not found"
        return m

    for ref, (value, fp, pins, _note) in C.PARTS.items():
        x, y, rot, _ = PLACE[ref]
        m = load(fp)
        m.SetReference(ref)
        m.SetValue(value)
        m.SetPosition(V(x, y))
        m.SetOrientationDegrees(rot)
        board.Add(m)
        for pad in m.Pads():
            num = pad.GetNumber()
            if not num.isdigit():
                continue
            name = pins[int(num) - 1]
            net = node_net.get(f"{ref}.{name}")
            if net:
                pad.SetNet(netinfo[net])
            if ref in FULL_ZONE_PADS and net == "GND":
                pad.SetLocalZoneConnection(P.ZONE_CONNECTION_FULL)
        m.SetLocked(True)

    for ref, (x, y, rot, _) in MDD3A_MOUNTS.items():
        m = load("Salbotics:MDD3A_mount")
        m.SetReference(ref)
        m.SetPosition(V(x, y))
        m.SetOrientationDegrees(rot)
        m.Reference().SetVisible(False)
        board.Add(m)
    for i, (x, y) in enumerate(MOUNT_HOLES, start=1):
        m = load("MountingHole:MountingHole_3.2mm_M3")
        m.SetReference(f"H{i}")
        m.SetPosition(V(x, y))
        m.Reference().SetVisible(False)
        board.Add(m)

    def seg(layer, a, b, w=0.1):
        s = P.PCB_SHAPE(board)
        s.SetShape(P.SHAPE_T_SEGMENT)
        s.SetStart(V(*a))
        s.SetEnd(V(*b))
        s.SetLayer(layer)
        s.SetWidth(P.FromMM(w))
        board.Add(s)

    def rect(layer, x0, y0, x1, y1, w=0.1):
        for a, b in (((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))):
            seg(layer, a, b, w)

    rect(P.Edge_Cuts, BOARD["x0"], BOARD["y0"], BOARD["x1"], BOARD["y1"], 0.1)
    cx, cy, r = CABLE_CUT
    c = P.PCB_SHAPE(board)
    c.SetShape(P.SHAPE_T_CIRCLE)
    c.SetCenter(V(cx, cy))
    c.SetEnd(V(cx + r, cy))
    c.SetLayer(P.Edge_Cuts)
    c.SetWidth(P.FromMM(0.1))
    board.Add(c)
    rect(P.F_SilkS, *DEVKIT_OUTLINE, 0.15)

    def text(s, x, y, size, layer=None, angle=0):
        t = P.PCB_TEXT(board)
        t.SetText(s)
        t.SetPosition(V(x, y))
        if angle:
            t.SetTextAngleDegrees(angle)
        t.SetLayer(layer if layer is not None else P.F_SilkS)
        t.SetTextSize(P.VECTOR2I(P.FromMM(size), P.FromMM(size)))
        t.SetTextThickness(P.FromMM(size * 0.15))
        board.Add(t)

    for s, x, y, size in SILK:
        text(s, x, y, size)
    for ref, lab in LABELS.items():
        board.FindFootprintByReference(ref).Reference().SetVisible(False)   # the cable tag replaces "J9" etc.
        if ref in LABEL_POS:
            x, y, ang = LABEL_POS[ref]
            text(lab, x, y, 1.0, angle=ang)
            continue
        fp = board.FindFootprintByReference(ref)
        bb = fp.GetBoundingBox(False)
        text(lab, P.ToMM(bb.Centre().x) - OX, -(P.ToMM(bb.GetTop()) - OY) + 1.2, 1.0)

    def area(x0, y0, x1, y1, layers, net=None, keepout=False, priority=0):
        z = P.ZONE(board)
        ls = P.LSET()
        for layer in layers:
            ls.AddLayer(layer)
        z.SetLayerSet(ls)
        o = z.Outline()
        o.NewOutline()
        for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            o.Append(P.FromMM(OX + x), P.FromMM(OY - y))
        if keepout:
            z.SetIsRuleArea(True)
            z.SetDoNotAllowTracks(True)
            z.SetDoNotAllowVias(True)
            z.SetDoNotAllowPads(False)
            z.SetDoNotAllowFootprints(False)
            z.SetDoNotAllowZoneFills(keepout == "all")
        else:
            z.SetNet(netinfo[net])
            z.SetAssignedPriority(priority)
            z.SetLocalClearance(P.FromMM(0.3))
            z.SetMinThickness(P.FromMM(0.3))
            z.SetThermalReliefGap(P.FromMM(0.5))
            z.SetThermalReliefSpokeWidth(P.FromMM(0.8))
        board.Add(z)
        return z

    area(*ANTENNA_KEEPOUT, [P.F_Cu, P.B_Cu], keepout="all")
    ring = P.ZONE(board)
    ls = P.LSET()
    ls.AddLayer(P.F_Cu)
    ls.AddLayer(P.B_Cu)
    ring.SetLayerSet(ls)
    ring.Outline().NewOutline()
    import math
    for k in range(32):
        a = 2 * math.pi * k / 32
        ring.Outline().Append(P.FromMM(OX + cx + CABLE_KEEPOUT_R * math.cos(a)), P.FromMM(OY - cy - CABLE_KEEPOUT_R * math.sin(a)))
    ring.SetIsRuleArea(True)
    ring.SetDoNotAllowTracks(True)
    ring.SetDoNotAllowVias(True)
    ring.SetDoNotAllowPads(False)
    ring.SetDoNotAllowFootprints(False)
    ring.SetDoNotAllowZoneFills(False)
    board.Add(ring)
    area(*POWER_KEEPOUT_B, [P.B_Cu], keepout="tracks")
    for r in POWER_KEEPOUT_B_MORE:
        area(*r, [P.B_Cu], keepout="tracks")

    drawn = [(net, w, "F", pts) for net, w, _a, pts in POWER_TRACKS]
    drawn += [(net, w, "F", pts) for net, w, _a, pts, _r in POWER_NECKS] + SENSE_TRACKS
    for net, width, side, pts in drawn:
        for a, b in zip(pts, pts[1:]):
            t = P.PCB_TRACK(board)
            t.SetStart(V(*a))
            t.SetEnd(V(*b))
            t.SetWidth(P.FromMM(width))
            t.SetLayer(P.F_Cu if side == "F" else P.B_Cu)
            t.SetNet(netinfo[net])
            t.SetLocked(True)
            board.Add(t)

    board.BuildConnectivity()
    P.SaveBoard(str(PCB), board)
    return board


def route(board):
    import pcbnew as P
    dsn, ses = HERE / "carrier.dsn", HERE / "carrier.ses"
    assert P.ExportSpecctraDSN(board, str(dsn)), "DSN export failed"
    if ses.exists():
        ses.unlink()
    r = subprocess.run([str(JAVA), "-jar", str(FREEROUTING), "-da", "-de", str(dsn), "-do", str(ses), "-mp", "100"],
                       capture_output=True, text=True, timeout=1800)
    log = (r.stdout or "") + (r.stderr or "")
    (HERE / "fab").mkdir(exist_ok=True)
    (FAB / "freerouting.log").write_text(log, encoding="utf-8")
    assert ses.exists(), "Freerouting wrote no session file:\n" + log[-2000:]
    assert P.ImportSpecctraSES(board, str(ses)), "SES import failed"
    dsn.unlink()
    ses.unlink()


def pour(board):
    import pcbnew as P
    netinfo = board.GetNetInfo().GetNetItem("GND")
    for layer, prio in ((P.B_Cu, 1), (P.F_Cu, 0)):
        z = P.ZONE(board)
        z.SetLayer(layer)
        o = z.Outline()
        o.NewOutline()
        for x, y in ((BOARD["x0"], BOARD["y0"]), (BOARD["x1"], BOARD["y0"]), (BOARD["x1"], BOARD["y1"]),
                     (BOARD["x0"], BOARD["y1"])):
            o.Append(P.FromMM(OX + x), P.FromMM(OY - y))
        z.SetNet(netinfo)
        z.SetPadConnection(P.ZONE_CONNECTION_FULL)   # solid: no starved thermal spokes (solder with a 60 W iron)
        z.SetAssignedPriority(prio)
        z.SetLocalClearance(P.FromMM(0.3))
        z.SetMinThickness(P.FromMM(0.3))
        z.SetThermalReliefGap(P.FromMM(0.5))
        z.SetThermalReliefSpokeWidth(P.FromMM(0.8))
        board.Add(z)
    P.ZONE_FILLER(board).Fill(board.Zones())
    P.SaveBoard(str(PCB), board)


def cli(*args):
    r = subprocess.run([str(KICAD_BIN / "kicad-cli.exe"), *args], capture_output=True, text=True)
    out = "\n".join(line for line in (r.stdout + r.stderr).splitlines() if "couldn't be created" not in line)
    return r.returncode, out


def fab_pack():
    FAB.mkdir(exist_ok=True)
    g = FAB / "gerber"
    if g.exists():
        shutil.rmtree(g)
    g.mkdir()
    code, out = cli("pcb", "drc", "--format", "json", "--severity-all", "--units", "mm", "--refill-zones",
                    "--save-board", "-o", str(FAB / "drc.json"), str(PCB))
    print(out)
    layers = "F.Cu,B.Cu,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts"
    print(cli("pcb", "export", "gerbers", "--layers", layers, "--subtract-soldermask", "-o", str(g) + os.sep,
              str(PCB))[1])
    print(cli("pcb", "export", "drill", "--format", "excellon", "--excellon-separate-th", "--generate-map",
              "--map-format", "pdf", "-o", str(g) + os.sep, str(PCB))[1])
    with zipfile.ZipFile(FAB / "carrier_rev1_gerbers.zip", "w", zipfile.ZIP_DEFLATED) as z:
        for f in sorted(g.iterdir()):
            if f.suffix != ".pdf":
                z.write(f, f.name)
    print(cli("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both", "-o",
              str(FAB / "kicad_pos.csv"), str(PCB))[1])
    print(cli("pcb", "export", "step", "--force", "--no-dnp", "-o", str(HERE / "carrier.step"), str(PCB))[1])
    for side in ("top", "bottom"):
        print(cli("pcb", "render", "--side", side, "--quality", "high", "-w", "1800", "-h", "1200",
                  "--background", "opaque", "-o", str(HERE / f"carrier_{side}.png"), str(PCB))[1])


# ---------------------------------------------------------------- fab documents (plain Python)
DOC_FILE = HERE / "LAYOUT.md"
BOM_FILE = FAB / "carrier_rev1_bom_jlc.csv"
CPL_FILE = FAB / "carrier_rev1_cpl_jlc.csv"
# JLCPCB online price calculator, 12 Nov 2026, not signed in (Supplier-published): (boards, board price USD, UPS shipping USD)
QUOTE = {"date": "2026-11-12", "maker": "JLCPCB online price calculator, not signed in",
         "spec": "2 layers, FR-4 TG135, 1.6 mm, 1 oz copper, HASL, green, 160 x 106 mm, 5-6 day build",
         "rows": [(5, 12.20, 26.60), (50, 75.90, 51.27)], "usd_rm": 4.10,
         "usd_rm_note": "Assumption: USD/MYR was about 4.06 on 1 Nov 2026, rounded up"}
# Parts soldered on one carrier, RM each (Assumption: typical local / AliExpress prices, Nov 2026)
BOARD_PARTS = [
    ("Pin socket 1x22 2.54 mm (DevKit)", 2, 2.00), ("JST-XH vertical header 4P / 5P / 6P", 11, 0.30),
    ("Screw terminal 2P 5.08 mm", 5, 0.80), ("XT30PW-M PCB plug", 1, 2.50), ("ATO blade fuse holder (PCB)", 1, 3.00),
    ("Box header 2x6", 1, 0.80), ("Electrolytic 470 uF + 100 uF", 1, 1.20), ("Disc 100 nF", 1, 0.10),
    ("Resistors (10)", 10, 0.05), ("S8050 + 1N4148", 1, 0.15), ("PTC 1.1 A", 3, 0.50),
    ("Shunt 0.01 ohm 2 W, 1 % (D-025)", 1, 1.50), ("Pin socket 1x6 2.54 mm (INA219 module, D-025)", 1, 0.50),
    ("Pin header strip for the LM2596 legs", 1, 0.20),
]
SOLDER_HOURS, LABOUR_RM_H = 0.5, 40.0      # Assumption: hand soldering 40 THT parts at an assumed hourly rate


def quote_rows():
    """(boards, usd board, usd ship, rm total, rm per board)."""
    fx = QUOTE["usd_rm"]
    return [(n, b, s, (b + s) * fx, (b + s) * fx / n) for n, b, s in QUOTE["rows"]]


def board_parts_rm():
    return round(sum(q * p for _, q, p in BOARD_PARTS), 2)


def carrier_cost():
    """Assembled and tested carrier, RM per board at 1, 10 and 50 kits (bare board + parts + soldering)."""
    q = {n: per for n, _, _, _, per in quote_rows()}
    parts, solder = board_parts_rm(), SOLDER_HOURS * LABOUR_RM_H
    return {"rm_1": round(q[5] + parts + solder, 2),           # 1 kit still buys the 5-board minimum
            "rm_10": round(20.0 + parts * 0.85 + solder, 2),     # Assumption: bare board RM 20 at 10
            "rm_50": round(q[50] + parts * 0.75 + solder, 2)}    # Assumption: parts 25 % cheaper in bulk


def power_track_rows():
    rows = [(net, w, a, C.trace_width_mm(a, COPPER_OZ), w >= C.trace_width_mm(a, COPPER_OZ))
            for net, w, a, _ in POWER_TRACKS]
    rows += [(net, w, a, C.trace_width_mm(a, COPPER_OZ, rise), w >= C.trace_width_mm(a, COPPER_OZ, rise))
             for net, w, a, _, rise in POWER_NECKS]
    return rows


def drc_summary(path=None):
    import json
    from collections import Counter
    d = json.loads(Path(path or FAB / "drc.json").read_text(encoding="utf-8"))
    v = d.get("violations", [])
    return {"errors": sum(1 for x in v if x["severity"] == "error"),
            "warnings": Counter(x["type"] for x in v if x["severity"] == "warning"),
            "unconnected": len(d.get("unconnected_items", []))}


def read_pos():
    import csv
    with open(FAB / "kicad_pos.csv", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def jlc_bom():
    groups = {}
    for ref, (value, fp, _, _) in C.PARTS.items():
        groups.setdefault((value, fp.split(":")[1]), []).append(ref)
    lines = ["Comment,Designator,Footprint,Quantity,LCSC Part #"]
    for (value, fp), refs in sorted(groups.items(), key=lambda kv: kv[1][0]):
        lines.append(f'"{value}","{",".join(refs)}","{fp}",{len(refs)},')
    return "\n".join(lines) + "\n"


def jlc_cpl():
    lines = ["Designator,Mid X,Mid Y,Layer,Rotation"]
    for r in read_pos():
        lines.append(f'{r["Ref"]},{float(r["PosX"]):.3f}mm,{float(r["PosY"]):.3f}mm,'
                     f'{"Top" if r["Side"] == "top" else "Bottom"},{float(r["Rot"]):.0f}')
    return "\n".join(lines) + "\n"


def markdown():
    w, h = board_size()
    d = drc_summary()
    cc = carrier_cost()
    L = ["# Carrier PCB rev 1: layout and fab pack (CP-P4, D-023)", "",
         "Generated by `product/rover/pcb/layout.py`; do not edit by hand. Concept, not built or tested.", "",
         "![Top](carrier_top.png)", "",
         "## The board", "",
         f"- {w:.0f} x {h:.0f} mm, 2 layers, 1.6 mm FR-4, {COPPER_OZ:g} oz copper, HASL. Ground pour on both "
         "layers; every ground pad is solid to the pour, so solder with a 60 W iron.",
         f"- Sits on the top deck's rear half on 4 x M3 x 6 mm standoffs at deck holes "
         f"{', '.join(f'({x:g}, {y:g})' for x, y in MOUNT_HOLES)} mm (robot frame, 20 mm grid).",
         f"- A {2 * CABLE_CUT[2]:g} mm hole over the deck's 24 mm cable hole: battery, motor and encoder leads come "
         "up through both.",
         "- ESP32-S3-DevKitC-1 in two 1x22 sockets, rows 25.4 mm apart (Espressif's board drawing; KiCad's stock "
         "DevKitC footprint uses 22.86 mm). USB faces the robot's left side. No copper under the antenna end.",
         f"- Each MDD3A sits on 4 x M3 x 10 mm standoffs over its outline ({MDD3A_SIZE[0]} x {MDD3A_SIZE[1]} mm, "
         "holes 43.18 x 36.58 mm, Supplier-published). Its input pins point up, so a 10 cm cable (JST-XH 6P to "
         "a 1x6 Dupont socket) joins them to J5 / J6. Mark the M1A wire: a cable turned round puts the MDD3A's "
         "5 V output on ground.",
         "- Low parts only under the MDD3As (the 10 mm standoffs leave about 8 mm).",
         "- Two packs (D-025): the motor pack comes in at J1 and its switch at J2; the control pack's switched + "
         "and its - come in at J20 (front-left corner, by the regulator's input) through F4. R11 (0.01 ohm, "
         "standing) carries all motor current; two thin Kelvin lines run from its pads to the INA219 socket U3. "
         "The INA219 module stands in U3 at the front-right corner, under the front-right laser plug.", "",
         "## High-current copper (top layer, drawn before routing)", "",
         "| Net | Width (mm) | Current (A) | Needs (mm, IPC-2221, 10 C rise; 20 C for the short necks through the shunt) | OK |", "|---|---:|---:|---:|---|"]
    for net, wd, a, need, ok in power_track_rows():
        L.append(f"| {net} | {wd:g} | {a:g} | {need:.2f} | {'yes' if ok else 'NO'} |")
    L += ["", "Ground returns through the bottom-layer pour; no signal tracks may cross the power block on the "
          "bottom layer (rule area), so the pour stays solid there.", "",
          "## Checks", "",
          f"- KiCad 10 DRC: **{d['errors']} errors, {d['unconnected']} unconnected**. Warnings (silkscreen only): "
          + (", ".join(f"{k} {n}" for k, n in sorted(d["warnings"].items())) or "none") + ".",
          "- Routed by Freerouting 1.9.0 (`fab/freerouting.log`), power tracks locked, then ground poured.",
          "- `base_station/tests/test_rover_layout.py` checks the grid holes, the deck fit, the copper widths, the "
          "DRC report and that these files are current.", "",
          "## Fab files (`fab/`)", "",
          "| File | What |", "|---|---|",
          "| `carrier_rev1_gerbers.zip` | Gerbers + drill files: upload this to the PCB maker |",
          "| `carrier_rev1_bom_jlc.csv` | Parts list in JLCPCB's assembly format (LCSC numbers chosen at order time) |",
          "| `carrier_rev1_cpl_jlc.csv` | Placement (centre, side, rotation) in JLCPCB's format |",
          "| `kicad_pos.csv`, `drc.json`, `freerouting.log` | KiCad placement, DRC report, router log |",
          "| `../carrier.step` | 3D model for the body CAD (CP-P5) |", "",
          "Order settings: " + QUOTE["spec"] + ". Leave everything else at the default.", "",
          f"## Bare board cost estimate ({QUOTE['date']}, {QUOTE['maker']})", "",
          "| Boards made | Per board with UPS shipping (RM, estimate) |", "|---:|---:|"]
    for n, b, s, rm, per in quote_rows():
        L.append(f"| {n} | {per:.2f} |")
    L += ["", f"From supplier-published prices; RM at {QUOTE['usd_rm']:.2f} per USD ({QUOTE['usd_rm_note']}). Bare "
          "boards: assembly by hand (prototype). Slower shipping options cost less.", "",
          "## Parts on one board (Assumption prices)", "", "| Part | Qty | RM each |", "|---|---:|---:|"]
    for name, q, p in BOARD_PARTS:
        L.append(f"| {name} | {q} | {p:.2f} |")
    L += ["", f"Board parts RM {board_parts_rm():.2f}; soldering {SOLDER_HOURS:g} h at RM {LABOUR_RM_H:.0f}/h. "
          f"Assembled and tested carrier: RM {cc['rm_1']:.2f} (1 kit; buys 5 boards), RM {cc['rm_10']:.2f} (10), "
          f"RM {cc['rm_50']:.2f} (50). `kit_bom.csv` uses these.", "",
          "## Measure before ordering (Assumptions)", "",
          "1. LM2596 module: the 4 leg positions (pads at +/-19.3, +/-7.9 mm from its centre).",
          "2. ESP32-S3-DevKitC-1: header rows 25.4 mm apart and the pin order (`carrier.py` DEVKIT_J1 / J3).",
          "3. XT30: the battery lead's + goes to the pad marked + (KiCad's footprint: pad 2).",
          "4. Rocker switch on J2: rated 10 A DC or more.",
          "5. Board outline and holes against the deck in the CAD (CP-P5).",
          "6. INA219 module: header order VCC, GND, SCL, SDA, VIN-, VIN+ (Adafruit-style); remove its 0.1 ohm "
          "shunt and bridge A0 (address 0x41) before it goes in U3.",
          "7. R11: a 2 W 0.01 ohm shunt that stands on 5.08 mm pads (body 4.5 mm across, Assumption).", ""]
    return "\n".join(L)


def write_docs():
    BOM_FILE.write_text(jlc_bom(), encoding="utf-8", newline="\n")
    CPL_FILE.write_text(jlc_cpl(), encoding="utf-8", newline="\n")
    DOC_FILE.write_text(markdown(), encoding="utf-8", newline="\n")
    print(f"wrote {DOC_FILE.name}, {BOM_FILE.name}, {CPL_FILE.name}")


def main():
    board = build()
    route(board)
    pour(board)
    fab_pack()
    write_docs()


if __name__ == "__main__":
    if sys.argv[1:] == ["docs"]:
        write_docs()          # plain Python: refresh the documents from the fab outputs
    else:
        main()
