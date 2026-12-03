"""Explorer 6 fasteners (CP-E4): every bolt, nut, washer, dowel and e-clip drawn in its hole, with its length picked
from the stack and its thread engagement checked, and the CP-E3 holes (clearance, dowel, slot, oblong) cut.

Used by build_rover2.py. Each item is placed in the robot frame (mm, left side, at rest) and belongs to a motion group
(body, rocker, front, bogie, kn_R, kn_F) so the clash sweep moves it with its parts. Dowels go in after the mirror,
because the left and right dowel patterns differ (owner decision, CP-E3).

Standard sizes below are the nominal values of the named standards (Supplier-published by every fastener maker);
the choice of standard per joint is Design.
"""
from __future__ import annotations

import math

import FreeCAD as App
import Part

V = App.Vector

# ---------------------------------------------------------------- standard parts (nominal, mm)
PITCH = {3: 0.5, 4: 0.7, 8: 1.25}
SHCS = {3: (5.5, 3.0), 4: (7.0, 4.0), 8: (13.0, 8.0)}             # ISO 4762: head d, k
BUTTON = {3: (5.7, 1.65), 4: (7.6, 2.2)}                          # ISO 7380-1: head d, k
CSK = {3: (6.72, 1.86), 4: (8.96, 2.48)}                          # ISO 10642: head d, k
NUT = {3: (5.5, 2.4), 4: (7.0, 3.2), 8: (13.0, 6.8)}               # ISO 4032: s, m
NYLOC = {3: (5.5, 4.0), 4: (7.0, 5.0), 8: (13.0, 8.0)}             # ISO 10511: s, h
WASHER = {3: (7.0, 0.5), 4: (9.0, 0.8), 8: (16.0, 1.6)}            # ISO 7089: d2, h
ECLIP = {3.2: (7.3, 0.6), 6: (12.3, 0.7), 7: (15.3, 0.9)}                          # ISO 6799 (DIN 6799) size: outer d, s
LENGTHS = {3: [4, 5, 6, 8, 10, 12, 14, 16, 20, 25, 30, 35], 4: [6, 8, 10, 12, 16, 20, 25, 30, 35, 40],
           8: [16, 20, 25, 30, 35, 40, 45, 50, 55, 60]}
DOWEL_L = [4, 5, 6, 8, 10, 12, 14, 16, 20]                        # ISO 8734, 3 mm
CLEAR = {3: 3.4, 4: 4.5, 8: 9.0}                                   # ISO 273 medium (CP-E3)
MIN_ENG = {"alu": 1.0, "standoff": 0.8, "steel": 0.6, "rivnut": 1.0}   # Design: engagement / d (alu 4 mm plates
                                                                      # with threadlocker; steel motor face;
                                                                      # board standoffs: light loads)


def _cyl(p, d, r, h):
    return Part.makeCylinder(r, h, V(*p), V(*d))


def _hex(p, d, s, h):
    """Hex prism, across-flats s, from p along d (unit), height h."""
    r = s / math.sqrt(3)
    d = V(*d)
    ref = V(0, 0, 1) if abs(d.z) < 0.9 else V(1, 0, 0)
    u = d.cross(ref).normalize()
    w = d.cross(u).normalize()
    pts = [V(*p) + u * (r * math.cos(math.radians(60 * i))) + w * (r * math.sin(math.radians(60 * i))) for i in range(7)]
    return Part.Face(Part.makePolygon(pts)).extrude(d * h)


def _add(p, d, k):
    return tuple(p[i] + d[i] * k for i in range(3))


class Kit:
    """Collects the drawn items per group and the hardware records."""

    def __init__(self):
        self.groups = {}
        self.rows = []
        self.cuts = []                                         # (part base names, cutter solid) for clearance holes

    def _put(self, group, joint, solid):
        self.groups.setdefault(group, {}).setdefault(joint, []).append(solid)

    def screw(self, group, joint, p, d, size, stack, head="shcs", end="nut", eng_avail=None, own=(), clear_in=(),
              washer_head=True, washer_nut=True, a2=False, what="", flush=False):
        """flush (CP-P1b): a countersunk screw's length runs from the face, as ISO 10642 measures it (the other
        countersunk joints add the head's height: longer screws, kept as they are). p: the head's bearing face; d: unit axis from the head toward the tip. stack: clamped thickness (mm).
        end: 'nut' / 'nyloc' / 'alu' / 'steel' / 'standoff' / 'rivnut' (tapped). eng_avail: tapped depth there."""
        hd, hk = {"shcs": SHCS, "button": BUTTON, "csk": CSK}[head][size]
        wh = WASHER[size][1] if (washer_head and head != "csk") else 0.0
        wn = WASHER[size][1] if (washer_nut and end in ("nut", "nyloc")) else 0.0
        if end in ("nut", "nyloc"):
            m = (NUT if end == "nut" else NYLOC)[size][1]
            need = wh + stack + wn + m + 2 * PITCH[size]       # two threads past the nut (nyloc: past its insert)
            L = next(x for x in LENGTHS[size] if x >= need)
            eng, ok = None, L - need <= 6.0
        else:
            under = stack + wh + (hk if head == "csk" and not flush else 0.0)
            lo = under + MIN_ENG[end] * size
            hi = under + eng_avail - 0.5
            cand = [x for x in LENGTHS[size] if lo - 1e-6 <= x <= hi + 1e-6]
            L = cand[-1] if cand else next((x for x in LENGTHS[size] if x >= lo), LENGTHS[size][-1])
            eng, ok = round(L - under, 2), bool(cand)
        s = []
        pb = _add(p, d, -wh) if head != "csk" else _add(p, d, hk)
        if head == "csk":
            s.append(Part.makeCone(hd / 2, size / 2, hk, V(*p), V(*d)))
        else:
            s.append(_cyl(pb, tuple(-x for x in d), hd / 2, hk))
            if wh:
                s.append(_cyl(pb, d, WASHER[size][0] / 2, wh).cut(_cyl(pb, d, CLEAR[size] / 2, wh)))
        s.append(_cyl(pb, d, 0.4 * size, L - (hk if head == "csk" else 0.0)))
        if end in ("nut", "nyloc"):
            pn = _add(p, d, stack)
            if wn:
                s.append(_cyl(pn, d, WASHER[size][0] / 2, wn).cut(_cyl(pn, d, CLEAR[size] / 2, wn)))
            m = (NUT if end == "nut" else NYLOC)[size]
            s.append(_hex(_add(pn, d, wn), d, m[0], m[1]))
        self._put(group, joint, Part.makeCompound(s).copy() if len(s) > 1 else s[0])
        if clear_in:
            self.cuts.append((tuple(clear_in), _cyl(_add(p, d, -1.0), d, CLEAR[size] / 2, stack + 2.0)))
        std = {"shcs": "ISO 4762", "button": "ISO 7380-1", "csk": "ISO 10642"}[head]
        self.rows.append({"joint": joint, "group": group, "what": what, "item": f"{std} M{size} x {L}",
                          "stack_mm": round(stack, 2), "end": end, "engagement_mm": eng, "ok": ok, "a2": a2,
                          "own": list(own), "head_p": [round(v, 2) for v in p], "axis": list(d),
                          "nut": {"nut": f"ISO 4032 M{size}", "nyloc": f"ISO 10511 M{size}"}.get(end),
                          "washers": int(bool(wh)) + int(bool(wn)), "washer": f"ISO 7089 {size}"})
        return L

    def dowel(self, group, joint, p, d, depth, own=(), what=""):
        L = max(x for x in DOWEL_L if x <= depth - 0.5)
        self._put(group, joint, _cyl(_add(p, d, 0.25), d, 1.5, L))
        self.rows.append({"joint": joint, "group": group, "what": what, "item": f"ISO 8734 3 x {L} m6",
                          "stack_mm": depth, "end": "dowel", "engagement_mm": None, "ok": True, "a2": False,
                          "own": list(own), "head_p": [round(v, 2) for v in p], "axis": list(d), "nut": None,
                          "washers": 0, "washer": None})

    def eclip(self, group, joint, p, axis, size, own=(), what=""):
        od, t = ECLIP[size]
        self._put(group, joint, _cyl(p, axis, od / 2, t).cut(_cyl(p, axis, size / 2, t)))
        self.rows.append({"joint": joint, "group": group, "what": what, "item": f"ISO 6799 e-clip {size}",
                          "stack_mm": None, "end": "clip", "engagement_mm": None, "ok": True, "a2": False,
                          "own": list(own), "head_p": [round(v, 2) for v in p], "axis": list(axis), "nut": None,
                          "washers": 0, "washer": None})

    def circlip(self, group, joint, p, axis, d2, od, s, own=(), what=""):
        """D-039: a DIN 471 shaft circlip (lugs drawn as a ring of od) from p along axis, in its d2 groove."""
        self._put(group, joint, _cyl(p, axis, od / 2, s).cut(_cyl(p, axis, d2 / 2, s)))
        self.rows.append({"joint": joint, "group": group, "what": what, "item": f"DIN 471 {round(d2 + 1.1)} x {s}",
                          "stack_mm": None, "end": "clip", "engagement_mm": None, "ok": True, "a2": False,
                          "own": list(own), "head_p": [round(v, 2) for v in p], "axis": list(axis), "nut": None,
                          "washers": 0, "washer": None})

    def nut(self, group, joint, p, d, size, own=(), what=""):
        s, m = NUT[size]
        wd, wt = WASHER[size]
        self._put(group, joint, Part.makeCompound([_cyl(p, d, wd / 2, wt).cut(_cyl(p, d, CLEAR[size] / 2, wt)),
                                                   _hex(_add(p, d, wt), d, s, m)]))
        self.rows.append({"joint": joint, "group": group, "what": what, "item": f"ISO 4032 M{size}", "stack_mm": None,
                          "end": "nut", "engagement_mm": None, "ok": True, "a2": False, "own": list(own),
                          "head_p": [round(v, 2) for v in p], "axis": list(d), "nut": None, "washers": 1,
                          "washer": f"ISO 7089 {size}"})

    def solids(self, group):
        return {f"fast_{j}": Part.makeCompound(v) for j, v in self.groups.get(group, {}).items()}


def stadium(p, d, w, length, along, depth):
    """Oblong-hole cutter: width w, overall length `length` along the unit vector `along`, through depth from p on d."""
    half = (length - w) / 2
    a = V(*along)
    c = V(*p)
    s = _cyl(tuple(c - a * half), d, w / 2, depth).fuse(_cyl(tuple(c + a * half), d, w / 2, depth))
    if half > 1e-6:
        dv = V(*d)
        n = dv.cross(a).normalize()
        pts = [c - a * half + n * (w / 2), c + a * half + n * (w / 2), c + a * half - n * (w / 2),
               c - a * half - n * (w / 2)]
        pts.append(pts[0])
        s = s.fuse(Part.Face(Part.makePolygon(pts)).extrude(dv * depth))
    return s.removeSplitter()
