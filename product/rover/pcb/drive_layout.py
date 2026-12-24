"""Rover 2A drive board rev 1 layout (CP-R5, D-027): places the parts from drive.py, draws the motor-pack copper, routes
with Freerouting, pours ground, checks DRC and writes the fab pack. Run with KiCad 10's Python (pcbnew); the placement
data is plain Python, so the tests can read it with any Python.

    "<KiCad 10>/bin/python.exe" product/rover/pcb/drive_layout.py     (per-user install: %LOCALAPPDATA%/Programs/KiCad/10.0)
    python product/rover/pcb/drive_layout.py docs      # refresh DRIVE_LAYOUT.md and the JLC files only
Needs Freerouting 1.9.0 and Java 17 (as layout.py). Writes product/rover/pcb/: drive.kicad_pcb, fab_drive/ (Gerbers zip,
drill, BOM, placement, DRC report), drive.step, drive_top.png, drive_bottom.png.

Robot frame (x forward, y left), as layout.py: KiCad (X, Y) = (OX + x, OY - y). Every position here is in robot mm.
The board mounts on the rover 2A body's 20 mm grid (CP-R6 drills the 4 holes); the MDD3A boards mount on the body too.
"""
import os
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import drive as D  # noqa: E402

PCB = HERE / "drive.kicad_pcb"
FAB = HERE / "fab_drive"
# KiCad 10: KICAD_BIN env var, else the KiCad whose Python runs this script, else the per-user install folder.
_KICAD_HERE = Path(sys.executable).parent
KICAD_BIN = Path(os.environ.get("KICAD_BIN") or (_KICAD_HERE if (_KICAD_HERE / "kicad-cli.exe").exists()
                 else Path(os.environ.get("LOCALAPPDATA", "")) / "Programs" / "KiCad" / "10.0" / "bin"))
KICAD_FP = KICAD_BIN.parent / "share" / "kicad" / "footprints"
FREEROUTING = Path(os.environ.get("FREEROUTING", "D:/Tools/freerouting/freerouting-1.9.0.jar"))
JAVA = Path(os.environ.get("JAVA", "D:/jdk17/bin/java.exe"))
OX, OY = 150.0, 100.0

BOARD = {"x0": -85.0, "x1": 85.0, "y0": -55.0, "y1": 55.0}       # 170 x 110 mm
MOUNT_HOLES = [(-80.0, 40.0), (-80.0, -40.0), (80.0, 40.0), (80.0, -40.0)]   # body grid points (20 mm pitch)
GRID = 20.0
# 4 layers (owner, CP-R5): F.Cu signals + motor copper, In1 ground plane, In2 signals, B.Cu signals + the motor
# copper again. Two layers failed: 2 oz copper needs 0.85 mm vias, too big to fan out the RP2040's 0.4 mm
# pitch (seven routing rounds each left a net open).
LAYERS = 4
COPPER_OZ = 1.0                  # outer layers; the motor copper runs on both, so each carries half the current
RULES = {"track": 0.15, "clearance": 0.15, "via": 0.7, "drill": 0.3}
# JLCPCB multilayer, 1 oz outer: 0.09 / 0.09 mm track / gap, PTH annular ring 0.20 mm recommended (0.15 minimum),
# via hole to track 0.2 mm (Supplier-published, jlcpcb.com/capabilities, 16 Nov 2026). 0.15 mm leaves margin;
# 0.7 / 0.3 mm vias have the recommended 0.2 mm ring.
NARROW = {"U5": 0.45}           # INA219 SOT-23-8: KiCad's 0.5 mm pads at 0.65 mm pitch leave 0.15 mm; 0.45 leaves 0.2
EP_VIA = (0.7, 0.3)              # RP2040 exposed-pad vias (pad, drill mm): the footprint's 0.2 mm drill is under JLC's ring
PLANES = [("In1.Cu", "GND", (BOARD["x0"], BOARD["y0"], BOARD["x1"], BOARD["y1"]))]
# In2 is a routing layer: as a +3V3 plane the router's tracks cut it into islands. The router may also cross In1
# where it must (DRIVE_LAYOUT.md gives the length).


def place() -> dict:
    """ref: (x, y, rotation deg CCW). x, y = the footprint origin (pad 1 for connectors and passives)."""
    P = {
        # motor pack block, rear: XT60 (mating face at the rear edge), fuse, shunt, current monitor
        "J1": (-68.0, -10.0, 90), "F1": (-60.0, -2.8, 0), "R1": (-36.0, -2.8, 0), "U5": (-36.0, -10.0, 0),
        "C24": (-36.0, -14.0, 0),
        # MDD3A supply terminals at the side edges (wires to the drivers on the body), bulk capacitors
        "J2": (-66.0, 47.0, 0), "J3": (-48.0, 47.0, 0), "J4": (-66.0, -47.0, 0), "J5": (-48.0, -47.0, 0),
        "C1": (-56.0, 28.0, 0), "C2": (-56.0, -28.0, 0),
        "F2": (-22.0, -26.0, 0), "J28": (-24.0, -47.0, 0),
        # RP2040, flash, crystal, decoupling
        "U1": (20.0, 0.0, 0), "U2": (14.0, 12.0, 0), "C22": (7.5, 12.0, 90),
        # decoupling in clusters at the four corners, so every side of the QFN is free for its tracks to escape
        "C10": (14.6, 5.6, 90), "C15": (13.0, 5.6, 90), "C21": (11.4, 5.6, 90), "C16": (9.8, 5.6, 90),
        "C14": (25.4, 5.6, 90), "C17": (27.0, 5.6, 90), "C18": (28.6, 5.6, 90), "C19": (30.2, 5.6, 90),
        "C11": (14.6, -5.6, 90), "C12": (13.0, -5.6, 90), "C20": (11.4, -5.6, 90), "C13": (25.4, -5.6, 90),
        "Y1": (18.0, -9.0, 0), "C6": (14.0, -9.5, 90), "C7": (22.0, -9.5, 90), "R4": (22.0, -12.5, 0),
        # buttons, SWD, heartbeat, main I2C pull-ups
        "SW1": (-12.0, 14.0, 0), "SW2": (-12.0, -14.0, 0), "R5": (-2.0, 16.0, 0), "R12": (-6.0, -24.0, 0),
        "J17": (3.0, -12.0, 90),                        # SWD beside its pins on the RP2040's bottom side
        "D3": (36.0, 6.0, 0), "R6": (36.0, 3.0, 0), "R7": (36.0, -2.0, 0), "R8": (36.0, -5.0, 0),
        # logic power, USB and the brain link at the front-right
        "U3": (62.0, -20.0, 0), "C4": (62.0, -16.0, 0), "C5": (65.5, -20.0, 90),
        "D1": (71.0, -23.0, 0), "D2": (80.5, -16.0, 90),
        "J16": (81.5, -7.0, 90), "R2": (77.9, -14.0, 270), "R3": (76.0, -14.0, 270),   # D- inside D+, as the plug
        "J18": (64.0, -47.0, 0),
        # servos: PCA9685, 6 V in, headers at the front
        "U4": (55.0, 10.0, 0), "C23": (49.0, 14.0, 90), "J27": (66.0, -8.0, 0), "C3": (50.0, -10.0, 0),
        # angle sensors: mux, plugs along the left edge; knee pots (D-041; the home switch plug J22 removed in CP-V2b)
        "U6": (45.0, 30.0, 0), "C25": (40.0, 30.0, 90), "R13": (51.0, 30.0, 90),
        "R9": (64.0, 22.0, 0), "R10": (68.0, 22.0, 0), "C26": (72.0, 22.0, 0),
        "J29": (74.0, 30.0, 0), "J30": (53.5, 25.0, 0),
        "R14": (64.0, 25.0, 0), "R15": (68.0, 25.0, 0), "C27": (72.0, 24.5, 0),
        # knee MDD3A cable and its pull-downs (left M1, right M2)
        "J9": (37.0, -47.0, 0), "R32": (38.0, -39.0, 0), "R33": (41.5, -39.0, 0),
        "R34": (45.0, -39.0, 0), "R35": (48.5, -39.0, 0),
    }
    for s in range(4):
        P[f"J{23 + s}"] = (66.0 + 4 * s, 8.0, 0)
        P[f"R{80 + s}"] = (66.0 + 4 * s, 14.0, 90)
    for m in range(6):                 # encoder plugs: left wheels on the left edge, right wheels on the right
        x0, side = (-8.0, 7.0, 22.0)[m % 3], (1 if m < 3 else -1)
        P[f"J{10 + m}"] = (x0, 47.0 * side, 0)
        for k, ref in enumerate((f"R{40 + 2 * m}", f"R{41 + 2 * m}", f"R{60 + 2 * m}", f"R{61 + 2 * m}")):
            P[ref] = (x0 - 1.0 + 3.5 * k, 39.0 * side, 0)
    for s in range(3):
        x0 = (37.0, 51.5, 66.0)[s]
        P[f"J{19 + s}"] = (x0, 47.0, 0)
        P[f"R{90 + 2 * s}"] = (x0 + 1.0, 39.0, 0)
        P[f"R{91 + 2 * s}"] = (x0 + 4.5, 39.0, 0)
    for d in range(3):                 # wheel MDD3A cables and the PWM pull-downs in front of them
        x0 = (5.0, 25.0, 45.0)[d]
        P[f"J{6 + d}"] = (x0, -25.0, 0)
        for k, dx in enumerate((-0.5, 3.0, 9.5, 13.0)):
            P[f"R{20 + 4 * d + k}"] = (x0 + dx, -18.0, 0)
    return P


PLACE = place()
# Motor pack copper, drawn before routing on the top layer and locked: (net, width mm, design current A, points[,
# rise C]). The three 18 A pieces are under 9 mm long between wide pads, so they are sized for a 20 C rise (as
# layout.py's shunt necks); the rest for 10 C.
# The bottom layer under the power block stays solid ground for the return current.
TRUNK_X, BRANCH_Y = -28.0, 38.0
POWER_TRACKS = [
    ("BAT_IN", 7.0, 18.0, [(-68.0, -2.8), (-60.0, -2.8)], 20.0),                 # J1 + to F1
    ("VBAT_F", 7.0, 18.0, [(-47.2, -2.8), (-41.5, -2.8)], 20.0),                 # F1 to the shunt
    ("VMOT", 7.0, 18.0, [(-30.5, -2.8), (TRUNK_X, -2.8)], 20.0),                 # shunt to the trunk
    ("VMOT", 5.0, 12.0, [(TRUNK_X, -2.8), (TRUNK_X, BRANCH_Y), (-60.92, BRANCH_Y)]),   # left: MDD3A 1, 2
    ("VMOT", 5.0, 9.0, [(TRUNK_X, -2.8), (TRUNK_X, -BRANCH_Y), (-60.92, -BRANCH_Y)]),  # right: MDD3A 3, lift
    ("VMOT", 2.5, 6.0, [(-60.92, BRANCH_Y), (-60.92, 47.0)]), ("VMOT", 2.5, 6.0, [(-42.92, BRANCH_Y), (-42.92, 47.0)]),
    ("VMOT", 2.5, 6.0, [(-60.92, -BRANCH_Y), (-60.92, -47.0)]),
    ("VMOT", 2.5, 3.0, [(-42.92, -BRANCH_Y), (-42.92, -47.0)]),
    ("VMOT", 2.5, 2.0, [(-56.0, BRANCH_Y), (-56.0, 28.0)]), ("VMOT", 2.5, 2.0, [(-56.0, -BRANCH_Y), (-56.0, -28.0)]),
    ("VMOT", 1.5, 3.0, [(TRUNK_X, -26.0), (-22.0, -26.0)]),                      # servo BEC feed PTC
    ("+6V", 1.6, 5.0, [(66.0, -8.0), (63.0, -5.0), (63.0, 5.46), (78.0, 5.46)]),  # 6 V in to the servo V+ pins
]
# Into the shunt's 2512 pads: as wide as the pad and under 2.6 mm long (the pad, not the track, is the limit).
SHUNT_NECKS = [("VBAT_F", 3.2, [(-41.5, -2.8), (-38.96, -2.8)]), ("VMOT", 3.2, [(-33.04, -2.8), (-30.5, -2.8)])]
# Hand fan-out, drawn before routing on the top layer and locked: (net, width mm, points). Square or 45 degree
# segments only (Freerouting stops on others). VBUS steps round the USB plug's shell peg.
FANOUT = [
    ("VBUS", 0.4, [(80.04, -8.3), (78.5, -8.3), (78.5, -11.6), (80.5, -11.6), (80.5, -14.0)]),
]
# Drawn after routing (the router leaves it open, and as a locked track before routing it stalls Freerouting 1.9):
POST_ROUTE = [("+5V", 0.8, [(61.05, -16.0), (61.05, -19.05)])]              # C4 to the LDO's input
FANOUT_VIAS = []
# The shunt's pads are top only: these vias bring the bottom copper's half of the current up beside it (about 1 A
# each, Assumption for a 0.3 mm plated hole; 9 A each side).
STITCH = [("VBAT_F", (x, y)) for x in (-45.6, -44.4, -43.2) for y in (-5.2, -4.0, -2.8, -1.6, -0.4)]
STITCH += [("VMOT", (x, y)) for x in (-29.8, -28.6) for y in (-5.2, -4.0, -2.8, -1.6, -0.4)]
POWER_NETS = ["+5V", "5V_LINK", "BEC_IN", "+6V"]   # router-drawn supply nets: 0.8 mm (VBUS: USB bench power, thin pins)
FULL_ZONE_PADS = ["J1", "J2", "J3", "J4", "J5", "C1", "C2", "C3", "J27", "J28", "SW1", "SW2", "C6", "C7"]
FULL_ZONE_PADS += [f"J{i}" for i in range(6, 27)]          # small plugs: tracks crowd the spokes (as layout.py)
FULL_ZONE_PADS += [f"C{i}" for i in range(10, 26)]         # decoupling caps among the RP2040 fan-out
FULL_ZONE_PADS += ["C4", "C5", "U1", "U3", "U4", "U5", "U6", "Y1"]          # ground pins among fine tracks: solid, no spokes
SILK = [("FRONT ->", 40.0, -53.2, 1.5), ("Salbotics rover 2A drive board rev 1", -25.0, 53.2, 1.2),
        ("MOTOR PACK", -76.0, 6.0, 1.2), ("USB", 76.0, -2.0, 1.0), ("BRAIN", 70.0, -41.5, 1.0)]


def on_grid(x, y, pitch=GRID):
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
    ds.SetCopperLayerCount(LAYERS)
    board.SetCopperLayerCount(LAYERS)
    ds.m_TrackMinWidth = P.FromMM(RULES["track"])
    ds.m_MinClearance = P.FromMM(RULES["clearance"])
    ds.m_ViasMinSize = P.FromMM(RULES["via"])
    ds.m_MinThroughDrill = P.FromMM(RULES["drill"])
    ds.m_HoleClearance = P.FromMM(0.25)
    ds.m_CopperEdgeClearance = P.FromMM(0.4)
    ns = ds.m_NetSettings
    dflt = ns.GetDefaultNetclass()
    dflt.SetTrackWidth(P.FromMM(RULES["track"]))
    dflt.SetClearance(P.FromMM(RULES["clearance"]))
    dflt.SetViaDiameter(P.FromMM(RULES["via"]))
    dflt.SetViaDrill(P.FromMM(RULES["drill"]))
    pw = P.NETCLASS("Power")
    pw.SetTrackWidth(P.FromMM(0.8))
    pw.SetClearance(P.FromMM(0.25))
    pw.SetViaDiameter(P.FromMM(1.2))
    pw.SetViaDrill(P.FromMM(0.6))
    ns.SetNetclass("Power", pw)

    n = D.nets()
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
        m = P.FootprintLoad(str(KICAD_FP / f"{lib}.pretty"), name)
        assert m is not None, f"footprint {fp} not found"
        return m

    for ref, (value, fp, pins, _note) in D.PARTS.items():
        x, y, rot = PLACE[ref]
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
            if ref in NARROW:                                  # narrow fine-pitch pads across the pitch
                sz, w = pad.GetSize(P.F_Cu), P.FromMM(NARROW[ref])
                pad.SetSize(P.F_Cu, P.VECTOR2I(w, sz.y) if sz.x < sz.y else P.VECTOR2I(sz.x, w))
            if ref == "U1" and pad.GetAttribute() == P.PAD_ATTRIB_PTH:   # exposed-pad vias
                pad.SetDrillSize(P.VECTOR2I(P.FromMM(EP_VIA[1]), P.FromMM(EP_VIA[1])))
                pad.SetSize(P.F_Cu, P.VECTOR2I(P.FromMM(EP_VIA[0]), P.FromMM(EP_VIA[0])))
            net = node_net.get(f"{ref}.{pins[int(num) - 1]}")
            if net:
                pad.SetNet(netinfo[net])
            if ref in FULL_ZONE_PADS and net == "GND":
                pad.SetLocalZoneConnection(P.ZONE_CONNECTION_FULL)
        m.SetLocked(True)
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

    x0, x1, y0, y1 = BOARD["x0"], BOARD["x1"], BOARD["y0"], BOARD["y1"]
    for a, b in (((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))):
        seg(P.Edge_Cuts, a, b)
    for s, x, y, size in SILK:
        t = P.PCB_TEXT(board)
        t.SetText(s)
        t.SetPosition(V(x, y))
        t.SetLayer(P.F_SilkS)
        t.SetTextSize(P.VECTOR2I(P.FromMM(size), P.FromMM(size)))
        t.SetTextThickness(P.FromMM(size * 0.15))
        board.Add(t)

    for layer, net, (zx0, zy0, zx1, zy1) in PLANES:     # inner planes: the router joins pins to them by vias
        lid = board.GetLayerID(layer)
        board.SetLayerType(lid, P.LT_SIGNAL)       # as 'power', Freerouting 1.9 drops no vias to the plane
        z = P.ZONE(board)
        z.SetLayer(lid)
        o = z.Outline()
        o.NewOutline()
        for x, y in ((zx0, zy0), (zx1, zy0), (zx1, zy1), (zx0, zy1)):
            o.Append(P.FromMM(OX + x), P.FromMM(OY - y))
        z.SetNet(netinfo[net])
        z.SetPadConnection(P.ZONE_CONNECTION_THERMAL)
        z.SetLocalClearance(P.FromMM(0.3))
        z.SetMinThickness(P.FromMM(0.25))
        z.SetThermalReliefGap(P.FromMM(0.4))
        z.SetThermalReliefSpokeWidth(P.FromMM(0.5))
        board.Add(z)
    drawn = [(t[0], t[1], t[3], (P.F_Cu, P.B_Cu)) for t in POWER_TRACKS]          # motor copper on both sides
    drawn += [(n_, w_, p_, (P.F_Cu,)) for n_, w_, p_ in SHUNT_NECKS + FANOUT]
    for net, width, pts, layers in drawn:
        for (a, b), layer in ((ab, ly) for ab in zip(pts, pts[1:]) for ly in layers):
            t = P.PCB_TRACK(board)
            t.SetStart(V(*a))
            t.SetEnd(V(*b))
            t.SetWidth(P.FromMM(width))
            t.SetLayer(layer)
            t.SetNet(netinfo[net])
            t.SetLocked(True)
            board.Add(t)
    for net, (x, y) in FANOUT_VIAS + STITCH:
        v = P.PCB_VIA(board)
        v.SetPosition(V(x, y))
        v.SetViaType(P.VIATYPE_THROUGH)
        v.SetLayerPair(P.F_Cu, P.B_Cu)
        try:
            v.SetWidth(P.F_Cu, P.FromMM(RULES["via"]))
        except TypeError:
            v.SetWidth(P.FromMM(RULES["via"]))
        v.SetDrill(P.FromMM(RULES["drill"]))
        v.SetNet(netinfo[net])
        v.SetLocked(True)
        board.Add(v)
    board.BuildConnectivity()
    P.ZONE_FILLER(board).Fill(board.Zones())        # filled planes go to the router as planes
    P.SaveBoard(str(PCB), board)
    return board


def overlaps(board):
    """Courtyard overlaps and parts off the board, before routing (cheaper than a DRC run)."""
    import pcbnew as P
    boxes, bad = [], []
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        if ref.startswith("H"):
            continue
        cy = fp.GetCourtyard(P.F_CrtYd)
        bb = cy.BBox() if cy.OutlineCount() else fp.GetBoundingBox(False)
        r = (P.ToMM(bb.GetLeft()) - OX, OY - P.ToMM(bb.GetBottom()), P.ToMM(bb.GetRight()) - OX, OY - P.ToMM(bb.GetTop()))
        if r[0] < BOARD["x0"] - 0.01 or r[2] > BOARD["x1"] + 1.0 or r[1] < BOARD["y0"] - 0.01 or r[3] > BOARD["y1"] + 0.01:
            bad.append(f"{ref} off the board {tuple(round(v, 2) for v in r)}")
        boxes.append((ref, r))
    for x, y in MOUNT_HOLES:
        boxes.append((f"hole({x:g},{y:g})", (x - 3.5, y - 3.5, x + 3.5, y + 3.5)))
    for i, (a, ra) in enumerate(boxes):
        for b, rb in boxes[i + 1:]:
            if ra[0] < rb[2] and rb[0] < ra[2] and ra[1] < rb[3] and rb[1] < ra[3]:
                bad.append(f"{a} overlaps {b}")
    return bad


def post_route(board):
    import pcbnew as P
    for net, width, pts in POST_ROUTE:
        for a, b in zip(pts, pts[1:]):
            t = P.PCB_TRACK(board)
            t.SetStart(P.VECTOR2I(P.FromMM(OX + a[0]), P.FromMM(OY - a[1])))
            t.SetEnd(P.VECTOR2I(P.FromMM(OX + b[0]), P.FromMM(OY - b[1])))
            t.SetWidth(P.FromMM(width))
            t.SetLayer(P.F_Cu)
            t.SetNet(board.GetNetInfo().GetNetItem(net))
            board.Add(t)


def drop_dangling(board):
    """Remove the router's dead-end stubs (unlocked tracks with a free end); returns how many."""
    import pcbnew as P
    gone = 0
    while True:
        board.BuildConnectivity()
        c = board.GetConnectivity()
        stubs = [t for t in board.GetTracks() if t.GetClass() == "PCB_TRACK" and not t.IsLocked()
                 and c.TestTrackEndpointDangling(t, False)]
        if not stubs:
            return gone
        for t in stubs:
            board.Delete(t)
        gone += len(stubs)


def route(board):
    import pcbnew as P
    dsn, ses = HERE / "drive.dsn", HERE / "drive.ses"
    assert P.ExportSpecctraDSN(board, str(dsn)), "DSN export failed"
    if ses.exists():
        ses.unlink()
    r = subprocess.run([str(JAVA), "-jar", str(FREEROUTING), "-da", "-de", str(dsn), "-do", str(ses), "-mp", "30"],
                       capture_output=True, text=True, timeout=1500)   # a good run takes 3-14 min
    FAB.mkdir(exist_ok=True)
    (FAB / "freerouting.log").write_text((r.stdout or "") + (r.stderr or ""), encoding="utf-8")
    assert ses.exists(), "Freerouting wrote no session file"
    assert P.ImportSpecctraSES(board, str(ses)), "SES import failed"
    dsn.unlink()
    ses.unlink()


def pour(board, path=None):
    import pcbnew as P
    gnd = board.GetNetInfo().GetNetItem("GND")
    for layer, prio in ((P.B_Cu, 1), (P.F_Cu, 0)):
        z = P.ZONE(board)
        z.SetLayer(layer)
        o = z.Outline()
        o.NewOutline()
        for x, y in ((BOARD["x0"], BOARD["y0"]), (BOARD["x1"], BOARD["y0"]), (BOARD["x1"], BOARD["y1"]),
                     (BOARD["x0"], BOARD["y1"])):
            o.Append(P.FromMM(OX + x), P.FromMM(OY - y))
        z.SetNet(gnd)
        z.SetPadConnection(P.ZONE_CONNECTION_THERMAL)    # spokes for reflow and hand soldering; power pads solid
        z.SetAssignedPriority(prio)
        z.SetLocalClearance(P.FromMM(0.3))
        z.SetMinThickness(P.FromMM(0.25))
        z.SetThermalReliefGap(P.FromMM(0.4))
        z.SetThermalReliefSpokeWidth(P.FromMM(0.5))
        board.Add(z)
    P.ZONE_FILLER(board).Fill(board.Zones())
    P.SaveBoard(str(path or PCB), board)


def cli(*args):
    r = subprocess.run([str(KICAD_BIN / "kicad-cli.exe"), *args], capture_output=True, text=True)
    return r.returncode, "\n".join(x for x in (r.stdout + r.stderr).splitlines() if "couldn't be created" not in x)


def fab_pack():
    FAB.mkdir(exist_ok=True)
    g = FAB / "gerber"
    if g.exists():
        shutil.rmtree(g)
    g.mkdir()
    print(cli("pcb", "drc", "--format", "json", "--severity-all", "--units", "mm", "--refill-zones", "--save-board",
              "-o", str(FAB / "drc.json"), str(PCB))[1])
    layers = "F.Cu,In1.Cu,In2.Cu,B.Cu,F.SilkS,B.SilkS,F.Mask,B.Mask,F.Paste,Edge.Cuts"
    print(cli("pcb", "export", "gerbers", "--layers", layers, "--subtract-soldermask", "-o", str(g) + os.sep, str(PCB))[1])
    print(cli("pcb", "export", "drill", "--format", "excellon", "--excellon-separate-th", "--generate-map",
              "--map-format", "pdf", "-o", str(g) + os.sep, str(PCB))[1])
    with zipfile.ZipFile(FAB / "drive_rev1_gerbers.zip", "w", zipfile.ZIP_DEFLATED) as zf:
        for f in sorted(g.iterdir()):
            if f.suffix != ".pdf":
                zf.write(f, f.name)
    print(cli("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both", "-o",
              str(FAB / "kicad_pos.csv"), str(PCB))[1])
    print(cli("pcb", "export", "step", "--force", "--no-dnp", "-o", str(HERE / "drive.step"), str(PCB))[1])
    for side in ("top", "bottom"):
        print(cli("pcb", "render", "--side", side, "--quality", "high", "-w", "1800", "-h", "1200",
                  "--background", "opaque", "-o", str(HERE / f"drive_{side}.png"), str(PCB))[1])


# ---------------------------------------------------------------- fab documents (plain Python)
DOC_FILE = HERE / "DRIVE_LAYOUT.md"
BOM_FILE = FAB / "drive_rev1_bom_jlc.csv"
CPL_FILE = FAB / "drive_rev1_cpl_jlc.csv"
THT = ("J", "F", "SW", "C1", "C2", "C3")           # hand-soldered refs (prefixes; C1-C3 are the big electrolytics)


def is_tht(ref: str) -> bool:
    return ref.startswith(("J", "F", "SW")) or ref in ("C1", "C2", "C3")


def power_track_rows():
    rows = []
    for net, w, a, _pts, *rise in POWER_TRACKS:
        need = D.trace_width_mm(a / 2, COPPER_OZ, rise[0] if rise else 10.0)   # half on each outer layer
        rows.append((net, w, a, rise[0] if rise else 10.0, need, w >= need))
    return rows


def drc_summary(path=None):
    import json
    from collections import Counter
    d = json.loads(Path(path or FAB / "drc.json").read_text(encoding="utf-8"))
    v = d.get("violations", [])
    return {"errors": sum(1 for x in v if x["severity"] == "error"),
            "error_types": Counter(x["type"] for x in v if x["severity"] == "error"),
            "warnings": Counter(x["type"] for x in v if x["severity"] == "warning"),
            "unconnected": len(d.get("unconnected_items", []))}


def read_pos():
    import csv
    with open(FAB / "kicad_pos.csv", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def jlc_bom():
    """SMT parts JLCPCB places (LCSC numbers picked at order time); hand-soldered parts are listed in DRIVE_LAYOUT.md."""
    groups = {}
    for ref, (value, fp, _, _) in D.PARTS.items():
        if not is_tht(ref):
            groups.setdefault((value, fp.split(":")[1]), []).append(ref)
    lines = ["Comment,Designator,Footprint,Quantity,LCSC Part #"]
    for (value, fp), refs in sorted(groups.items(), key=lambda kv: kv[1][0]):
        lines.append(f'"{value}","{",".join(refs)}","{fp}",{len(refs)},')
    return "\n".join(lines) + "\n"


def jlc_cpl():
    lines = ["Designator,Mid X,Mid Y,Layer,Rotation"]
    for r in read_pos():
        if r["Ref"] in D.PARTS and not is_tht(r["Ref"]):
            lines.append(f'{r["Ref"]},{float(r["PosX"]):.3f}mm,{float(r["PosY"]):.3f}mm,'
                         f'{"Top" if r["Side"] == "top" else "Bottom"},{float(r["Rot"]):.0f}')
    return "\n".join(lines) + "\n"


def in1_note():
    """How much signal copper the router put in the ground plane (read from the board; plain text for the docs)."""
    import re
    if not PCB.exists():
        return ""
    total = 0.0
    pat = r'\(segment\s+\(start ([-\d.]+) ([-\d.]+)\)\s+\(end ([-\d.]+) ([-\d.]+)\)\s+\(width [\d.]+\)\s+\(layer "In1\.Cu"\)'
    for m in re.finditer(pat, PCB.read_text(encoding="utf-8")):
        x0, y0, x1, y1 = map(float, m.groups())
        total += ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5
    return (f"The router also runs {total:.0f} mm of signal track on the ground layer, so the plane has cuts: "
            "check return paths of the encoder and PWM lines at bring-up.")


def markdown():
    w, h = board_size()
    d = drc_summary()
    smt = [r for r in D.PARTS if not is_tht(r)]
    tht = [r for r in D.PARTS if is_tht(r)]
    L = ["# Rover 2A drive board rev 1: layout and fab pack (CP-R5, D-027)", "",
         "Generated by `product/rover/pcb/drive_layout.py`; do not edit by hand. Concept, not built or tested. "
         "Schematic: `DRIVE.md`.", "", "![Top](drive_top.png)", "",
         "## The board", "",
         f"- {w:.0f} x {h:.0f} mm, {LAYERS} layers, 1.6 mm FR-4, {COPPER_OZ:g} oz outer copper, HASL lead free. Top: "
         "signals and the motor copper. Inner 1: ground plane. Inner 2: signals. Bottom: signals and the motor copper "
         f"again, so each side carries half. Ground pour on top and bottom. {in1_note()}",
         "- Why 4 layers: on 2 layers the motor current needed 2 oz copper, whose 0.85 mm vias could not fan out the "
         "RP2040's 0.4 mm pitch (seven routing rounds each left one net open). Owner's call, CP-R5.",
         f"- Mounts on 4 x M3 standoffs at {', '.join(f'({x:g}, {y:g})' for x, y in MOUNT_HOLES)} mm (robot frame, "
         "the body's 20 mm grid: CP-R6 drills them). The four MDD3A boards mount on the body near their motors, each "
         "wired with a supply pair (J2-J5) and a 6-wire signal cable (J6-J9).",
         "- Rear edge: the motor pack XT60. Left edge: left-wheel encoders, MDD3A 1 / 2 supplies, the angle sensor "
         "plugs. Right edge: right-wheel encoders, MDD3A 3 / lift supplies, the BEC feed, the lift MDD3A cable. "
         "Front: servo headers, 6 V in, USB, the brain link.",
         f"- Rules: {RULES['track']} mm track and gap, {RULES['via']} / {RULES['drill']} mm vias (JLCPCB multilayer, "
         "1 oz outer: 0.09 / 0.09 mm, annular ring 0.20 mm recommended, Supplier-published 16 Nov 2026). The RP2040's "
         f"exposed pad has its vias opened to {EP_VIA[1]} mm drill, {EP_VIA[0]} mm pad, to the ground plane; the "
         f"INA219's pads are narrowed to {NARROW['U5']} mm (KiCad's 0.5 mm leave a 0.15 mm gap).", "",
         f"## Parts: {len(smt)} SMT (JLCPCB assembly, top side), {len(tht)} through-hole (by hand)", "",
         "Hand-soldered: " + ", ".join(f"{r} ({D.PARTS[r][0]})" for r in tht) + ".", "",
         "## Motor pack copper (top and bottom, drawn before routing)", "",
         "| Net | Width (mm) | Current (A) | Rise (C) | Needs per side (mm, IPC-2221, 1 oz, half the current) | OK |", "|---|---:|---:|---:|---:|---|"]
    for net, wd, a, rise, need, ok in power_track_rows():
        L.append(f"| {net} | {wd:g} | {a:g} | {rise:g} | {need:.2f} | {'yes' if ok else 'NO'} |")
    L += ["", f"The shunt's pads are top only: {len(STITCH)} vias ({RULES['drill']} mm, Assumption about 1 A each) "
          "beside them bring the bottom copper's half up. Into the 2512 pads the copper is as wide as the pad (3.2 mm) "
          "for under 2.6 mm: the shunt's own pads carry the same current (check its temperature at bring-up). The three 18 A pieces (plug to fuse, fuse to shunt, shunt to trunk) are under 9 mm "
          "long between wide copper, so they are sized for a 20 C rise; the long runs for 10 C.", "",
          "## Checks", "",
          f"- KiCad 10 DRC: **{d['errors']} errors, {d['unconnected']} unconnected**. Warnings (silkscreen and "
          "library notes only): " + (", ".join(f"{k} {n}" for k, n in sorted(d["warnings"].items())) or "none") + ".",
          "- ERC: `drive.py` checks every pin is wired or marked no-connect, power inputs sit on supplies, no net has "
          "two drivers, every supply has a source.",
          "- Routed by Freerouting 1.9.0 (`fab_drive/freerouting.log`), motor copper and VBUS locked; C4's 5 V link "
          "drawn after routing; then ground poured.",
          "- `base_station/tests/test_drive_pcb.py` checks the nets against `drive_board.json`, the holes, the copper, "
          "the DRC report and that these files are current.", "",
          "## Fab files (`fab_drive/`)", "", "| File | What |", "|---|---|",
          "| `drive_rev1_gerbers.zip` | Gerbers (with paste layer) + drill files: upload this to the PCB maker |",
          "| `drive_rev1_bom_jlc.csv` | SMT parts in JLCPCB's assembly format (pick LCSC numbers at order time) |",
          "| `drive_rev1_cpl_jlc.csv` | SMT placement (centre, side, rotation) in JLCPCB's format |",
          "| `kicad_pos.csv`, `drc.json`, `freerouting.log` | KiCad placement, DRC report, router log |",
          "| `../drive.step` | 3D model for the body CAD (CP-R6) |", "",
          f"Order settings: {LAYERS} layers, FR-4, 1.6 mm, {COPPER_OZ:g} oz outer / 0.5 oz inner copper, HASL lead free, "
          f"{w:.0f} x {h:.0f} mm, layer order F.Cu, In1 (GND), In2, B.Cu; "
          "PCBA top side, standard. CP-R11 gets the quote.", "",
          "## Check before ordering (Assumptions)", "",
          "1. JLCPCB's 4-layer rules and stack-up on the quote page (0.09 / 0.09 mm published; this board uses 0.15 mm).",
          "2. Every SMT part in stock at JLCPCB/LCSC (RP2040, W25Q16JVSSIQ, AP2112K-3.3, PCA9685PW, INA219AIDCNR, "
          "TCA9548APWR); pick the LCSC numbers then.",
          "3. XT60: the battery lead's + to the pad marked + (KiCad's footprint: pad 2).",
          "4. Lift motor stall current (3 A here) once CP-R7 picks it.",
          "5. Pololu encoder outputs: the 10k / 15k divider assumes push-pull or a pull-up of 10k or less.",
          "6. MDD3A signal cable: mark the M1A wire (a cable turned round puts the MDD3A's 5 V output on ground).", ""]
    return "\n".join(L)


def write_docs():
    BOM_FILE.write_text(jlc_bom(), encoding="utf-8", newline="\n")
    CPL_FILE.write_text(jlc_cpl(), encoding="utf-8", newline="\n")
    DOC_FILE.write_text(markdown(), encoding="utf-8", newline="\n")
    print(f"wrote {DOC_FILE.name}, {BOM_FILE.name}, {CPL_FILE.name}")


def main():
    board = build()
    bad = overlaps(board)
    if bad:
        raise SystemExit("placement problems:\n  " + "\n  ".join(bad))
    if sys.argv[1:] == ["place"]:
        print("placement ok")
        return
    import pcbnew as P
    best, keep, trial = None, HERE / "drive_best.kicad_pcb", HERE / "drive_best_trial.kicad_pcb"
    for attempt in range(3):              # further passes start from the last one; keep the best
        try:
            route(board)
            if attempt == 0:
                post_route(board)
        except subprocess.TimeoutExpired:  # Freerouting can circle on a board it cannot finish
            print(f"routing pass {attempt + 1}: timed out")
            break
        P.SaveBoard(str(trial), board)           # count after the ground pour, which joins the GND pins
        poured = P.LoadBoard(str(trial))
        pour(poured, trial)
        poured.BuildConnectivity()
        left = poured.GetConnectivity().GetUnconnectedCount(False)
        print(f"routing pass {attempt + 1}: {left} unconnected after the pour")
        if best is not None and left >= best:
            break
        best = left
        P.SaveBoard(str(keep), board)
        if left == 0:
            break
    if best is None:
        raise SystemExit("Freerouting gave no board (timed out on the first pass)")
    board = P.LoadBoard(str(keep))
    print(f"removed {drop_dangling(board)} dangling router stubs")
    keep.unlink()
    for f in HERE.glob("drive_best*"):
        f.unlink()
    pour(board)
    fab_pack()
    write_docs()


if __name__ == "__main__":
    if sys.argv[1:] == ["docs"]:
        write_docs()
    else:
        main()
