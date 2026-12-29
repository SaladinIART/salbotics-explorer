"""The Explorer 6 picture manual as a Word file (A4), from the pictures and counts of e6_manual_draw.py.

    python cad/rover/e6_manual_docx.py OUT.docx        needs python-docx; run e6_manual_draw.py draw and book first
"""
from __future__ import annotations

import collections
import json
import sys
from pathlib import Path

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_ALIGN_VERTICAL, WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Mm, Pt, RGBColor

IMG = Path(__file__).resolve().parent / "out" / "manual"
D = json.loads((IMG / "steps.json").read_text(encoding="utf-8"))
DARK, PALE, RED, AMBER, GREY = "1F3B57", "EAF2FA", "D62828", "FFF3D6", "5B6670"
for _s in D["steps"]:
    for _b in _s["box"]:
        if _b[2] == "corner plate F":
            _b[2] = "corner plate (F, M or R)"
W = 180                                                     # usable width, mm
GLUE = {"243": "medium threadlocker (243) on these threads", "641": "bearing glue (641), outer ring only",
        "paste": "anti-seize paste on the bolt's thread"}

doc = Document()


def shade(cell, col):
    s = OxmlElement("w:shd")
    for k, v in (("val", "clear"), ("color", "auto"), ("fill", col)):
        s.set(qn("w:" + k), v)
    cell._tc.get_or_add_tcPr().append(s)


def borders(tab, col="C5D3E0", sz=6, inside=True):
    b = OxmlElement("w:tblBorders")
    for k in ("top", "left", "bottom", "right") + (("insideH", "insideV") if inside else ()):
        e = OxmlElement("w:" + k)
        for a, v in (("val", "single"), ("sz", str(sz)), ("space", "0"), ("color", col)):
            e.set(qn("w:" + a), v)
        b.append(e)
    tab._tbl.tblPr.append(b)


def table(rows, widths, col=None):
    t = doc.add_table(rows, len(widths))
    t.alignment, t.autofit = WD_TABLE_ALIGNMENT.CENTER, False
    for r in t.rows:
        no = OxmlElement("w:cantSplit")
        r._tr.get_or_add_trPr().append(no)
        for c, w in zip(r.cells, widths):
            c.width = Mm(w)
            c.vertical_alignment = WD_ALIGN_VERTICAL.CENTER
    for g, w in zip(t._tbl.tblGrid.findall(qn("w:gridCol")), widths):
        g.set(qn("w:w"), str(int(w * 56.7)))
    if col:
        borders(t, col)
    return t


def put(p, text, size=11, bold=False, col=None):
    r = p.add_run(text)
    r.font.size, r.bold = Pt(size), bold
    if col:
        r.font.color.rgb = RGBColor.from_string(col)
    return r


def para(text="", size=11, bold=False, col=None, after=4, align=None, where=None):
    p = (where or doc).add_paragraph()
    p.paragraph_format.space_after, p.paragraph_format.space_before = Pt(after), Pt(0)
    if align:
        p.alignment = align
    if text:
        put(p, text, size, bold, col)
    return p


def cellp(cell, first=True):
    p = cell.paragraphs[0] if first else cell.add_paragraph()
    p.paragraph_format.space_after = p.paragraph_format.space_before = Pt(0)
    return p


def pic(p, name, w=None, h=None, alt=""):
    s = p.add_run().add_picture(str(name), width=Mm(w) if w else None, height=Mm(h) if h else None)
    s._inline.docPr.set("descr", alt)


def field(p, code, size=9, col=GREY, text="1"):
    for kind in ("begin", None, "separate", "t", "end"):
        r = put(p, "", size, False, col)
        if kind is None:
            e = OxmlElement("w:instrText")
            e.set(qn("xml:space"), "preserve")
            e.text = code
        elif kind == "t":
            e = OxmlElement("w:t")
            e.text = text
        else:
            e = OxmlElement("w:fldChar")
            e.set(qn("w:fldCharType"), kind)
        r._r.append(e)


def h1(text, new_page=True):
    p = doc.add_heading(text, 1)
    p.paragraph_format.page_break_before = new_page
    return p


def note(text, col, fill, head=None):
    t = table(1, [W], col)
    c = t.rows[0].cells[0]
    shade(c, fill)
    p = cellp(c)
    p.paragraph_format.space_before = p.paragraph_format.space_after = Pt(3)
    if head:
        put(p, head + "  ", 11, True, col)
    put(p, text, 11)
    para(after=2, size=4).paragraph_format.line_spacing = Pt(5)


def bullets(items):
    for i in items:
        p = doc.add_paragraph(style="List Bullet")
        p.paragraph_format.space_after = Pt(3)
        put(p, i)


def grid(rows, widths, head=True, size=10.5):
    t = table(len(rows), widths, "C5D3E0")
    for i, r in enumerate(rows):
        for c, x in zip(t.rows[i].cells, r):
            p = cellp(c)
            p.paragraph_format.space_before = p.paragraph_format.space_after = Pt(2)
            put(p, x, size, head and i == 0, "FFFFFF" if head and i == 0 else None)
            if head and i == 0:
                shade(c, DARK)
    if head:
        e = OxmlElement("w:tblHeader")
        t.rows[0]._tr.get_or_add_trPr().append(e)
    para(after=4, size=4)
    return t


def boxes(items, n=5, ph=21, size=10):
    """The parts box: a picture, a count and a name for each kind."""
    rows = (len(items) + n - 1) // n
    t = table(rows, [W / n] * n)
    borders(t, "9DB8D2", 8, False)
    for k in range(rows * n):
        c = t.rows[k // n].cells[k % n]
        shade(c, PALE)
        if k >= len(items):
            cellp(c)
            continue
        f, q, lab = items[k]
        p = cellp(c)
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        if f:
            pic(p, IMG / "parts" / f, h=ph, alt=lab)
            p = cellp(c, False)
            p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        put(p, f"{q}x ", 12, True, DARK)
        put(p, lab, size)
    para(after=2, size=4).paragraph_format.line_spacing = Pt(6)


def make_text(s):
    if s["id"] in ("A2", "A3", "A4"):
        return "Do both sides"
    n = s["make"]
    if n == 1:
        return ""
    if s["id"][0].isalpha():
        return f"Make {n}: {n // 2} left + {n // 2} right"
    return {2: "Do 2: " + ("both middle corners" if s["corners"] else "left and right"), 4: "Do 4: the outer corners", 6: "Do all 6"}[n]


def step(s):
    big = 22 if s["id"][0].isalpha() else 26
    t = table(1, [128, 52])
    b, c = t.rows[0].cells
    for x in (b, c):
        shade(x, DARK)
    p = cellp(b)
    p.style = doc.styles["Heading 2"]
    p.paragraph_format.page_break_before = True
    put(p, s["id"], big, True, "F2B134")
    put(p, "   " + s["title"], 15, True, "FFFFFF")
    p = cellp(c)
    p.alignment = WD_ALIGN_PARAGRAPH.RIGHT
    put(p, make_text(s), 12, True, "F2B134")
    para(after=0, size=4).paragraph_format.line_spacing = Pt(6)
    if s["stop"]:
        note(s["stop"].replace("STOP. ", ""), RED, "FDE8E8", "STOP")
    head = "Lay out" + (" (for one)" if s["make"] > 1 else "")
    para(head, 10, True, DARK, 2)
    boxes([tuple(x) for x in s["box"]])
    p = para(after=2, align=WD_ALIGN_PARAGRAPH.CENTER)
    pic(p, IMG / f"step_{s['id']}.png", w=178 if len(s["box"]) <= 5 else 150, alt=f"Step {s['id']}: {s['title']}")
    rows = []
    if s["tools"]:
        rows.append(("Tools", ", ".join(s["tools"])))
    if s["torque"]:
        rows.append(("Tighten", s["torque"]))
    if s["glue"]:
        rows.append(("Glue", GLUE[s["glue"]]))
    if s["note"]:
        rows.append(("How", s["note"]))
    t = table(len(rows), [22, W - 22], "C5D3E0")
    for r, (k, v) in zip(t.rows, rows):
        shade(r.cells[0], PALE)
        put(cellp(r.cells[0]), k, 10.5, True, DARK)
        put(cellp(r.cells[1]), v, 11, k == "Tighten")
    para(after=2, size=4).paragraph_format.line_spacing = Pt(6)
    if s["warn"]:
        note(s["warn"], "B26A00", AMBER, "Watch out")


# ---------------------------------------------------------------- page set-up and styles
sec = doc.sections[0]
sec.page_width, sec.page_height = Mm(210), Mm(297)
sec.left_margin = sec.right_margin = Mm(15)
sec.top_margin, sec.bottom_margin, sec.footer_distance = Mm(13), Mm(16), Mm(7)
st = doc.styles["Normal"]
st.font.name, st.font.size = "Calibri", Pt(11)
for name, size in (("Heading 1", 22), ("Heading 2", 15), ("Heading 3", 13)):
    q = doc.styles[name]
    q.font.name, q.font.size, q.font.bold, q.font.color.rgb = "Calibri", Pt(size), True, RGBColor.from_string(DARK)
    rf = q.element.get_or_add_rPr().get_or_add_rFonts()
    for a in ("asciiTheme", "hAnsiTheme", "eastAsiaTheme", "cstheme"):
        rf.attrib.pop(qn("w:" + a), None)
    rf.set(qn("w:ascii"), "Calibri")
    rf.set(qn("w:hAnsi"), "Calibri")
    q.paragraph_format.space_before, q.paragraph_format.space_after = Pt(0 if name != "Heading 3" else 8), Pt(6 if name != "Heading 2" else 0)
doc.core_properties.title, doc.core_properties.author = "Explorer 6: picture assembly manual", "Salbotics"
sec.different_first_page_header_footer = True
for f in (sec.footer, sec.first_page_footer):
    p = f.paragraphs[0]
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    put(p, "Drawn from the CAD. No Explorer 6 has been built yet, so the first build may change this order.  ", 9, False, GREY)
    if f is sec.footer:
        put(p, "Page ", 9, False, GREY)
        field(p, "PAGE")

# ---------------------------------------------------------------- cover
para("EXPLORER 6", 40, True, DARK, 0, WD_ALIGN_PARAGRAPH.CENTER).paragraph_format.space_before = Pt(24)
para("Picture assembly manual", 22, False, GREY, 14, WD_ALIGN_PARAGRAPH.CENTER)
pic(para(after=10, align=WD_ALIGN_PARAGRAPH.CENTER), IMG / "cover.png", w=176, alt="The finished robot")
n1 = [s for s in D["steps"] if s["id"][0].isalpha()]
n2 = [s for s in D["steps"] if not s["id"][0].isalpha()]
grid([["Part 1: Workshop", "Part 2: Build the robot"],
      [f"{len(n1)} steps. For the supervisor or a workshop: gluing, reaming and pressing. Makes the ready-made units A to K.",
       f"{len(n2)} steps. For students, with hand tools: builds the robot from the units."]], [90, 90])
note("Version for the first real build, 29 December 2026. Write every change on the last page and correct the book after it.", "B26A00", AMBER, "Not proven yet")
note("The cables are not in this book. When you see STOP, go to the wiring chapter (03_wiring.md) and come back.", DARK, PALE, "Cables")

# ---------------------------------------------------------------- how to read, contents
h1("How to read this book")
t = table(6, [62, 118], "C5D3E0")
ROW = [("4x", "How many you need. \"For one\" means for one unit or one corner."),
       ("Yellow", "Screws, nuts, washers and pins of this step. Other colours are the new parts."),
       ("Grey", "Already fitted. Leave it alone."),
       ("Orange arrow", "The way the part moves. A dashed line ends where it belongs."),
       ("Make 2", "Do the page again for the other side. The pictures show the robot's left side."),
       ("STOP", "Do something else first, for example the cables.")]
for r, (k, v) in zip(t.rows, ROW):
    c = {"Yellow": "B8860B", "Orange arrow": "E4572E", "STOP": RED, "Grey": GREY}.get(k, DARK)
    shade(r.cells[0], PALE)
    put(cellp(r.cells[0]), k, 14, True, c)
    put(cellp(r.cells[1]), v, 11)
para(after=4, size=4)
doc.add_heading("Left, right, front, rear", 3)
para("Left and right are the robot's own, as if you sat on it looking forward. L and R parts are mirror images: they look alike and don't swap. "
     "Corner F is front, M is middle, R is rear.", after=2)
pic(para(after=2, align=WD_ALIGN_PARAGRAPH.CENTER), IMG / "side.png", w=150, alt="The robot from its left side")
t = table(1, [50, 50, 50])
for c, x, al in zip(t.rows[0].cells, ("F  front wheel", "M  middle wheel", "R  rear wheel"),
                    (WD_ALIGN_PARAGRAPH.LEFT, WD_ALIGN_PARAGRAPH.CENTER, WD_ALIGN_PARAGRAPH.RIGHT)):
    p = cellp(c)
    p.alignment = al
    put(p, x, 12, True, DARK)
h1("Contents")
s2 = doc.add_section(WD_SECTION.CONTINUOUS)
co = s2._sectPr.find(qn("w:cols"))
co = co if co is not None else s2._sectPr.append(OxmlElement("w:cols")) or s2._sectPr.find(qn("w:cols"))
co.set(qn("w:num"), "2")
co.set(qn("w:space"), "500")
field(para(), 'TOC \\o "1-2" \\h \\z', 10, None, "Right-click here and choose Update Field.")
s3 = doc.add_section(WD_SECTION.NEW_PAGE)
s3._sectPr.find(qn("w:cols")).set(qn("w:num"), "1")
for q in (s2, s3):
    q.different_first_page_header_footer = False

# ---------------------------------------------------------------- safety, tools
h1("Safety and tools", False)
bullets(["Batteries go in last, after every check at the end of this book. Never short their plugs: they can start a fire.",
         "Keep fingers out of the arms, the bogies and the balance bar. They swing freely and can pinch.",
         "The finished robot weighs about 12 kg. Two people lift it, by the body, never by an arm or a wheel.",
         "Wear safety glasses when you drill, ream, press or fit clips. A circlip can fly off.",
         "Glue and paste: wear gloves, open a window, read the label.",
         "Boards: touch bare metal first, and hold them by the edges."])
doc.add_heading("Hand tools (Part 2)", 3)
h = lambda ss: sorted({t for s in ss for t in s["tools"]}, key=lambda x: (x.split()[0] != "hex", x))
para(", ".join(h(n2)) + ".")
doc.add_heading("Extra workshop tools (Part 1)", 3)
para(", ".join(x for x in h(n1) if x not in h(n2)) + ". The bearing seats are bored after the rings are joined: 42H7 in the arms, 32H7 in the bogies, 22H7 in the corner seats.")
doc.add_heading("Glue and grease", 3)
grid([["What", "Where"], ["Medium threadlocker (243)", "Screws that go into tapped aluminium, and nuts on turning joints"],
      ["Bearing glue (641)", "Outside of the bearings only, never inside"], ["Anti-seize paste", "The titanium bogie bolt: titanium seizes without it"]], [60, 120])
doc.add_heading("How tight?", 3)
grid([["Where", "How tight", "Where the number comes from"], ["Bogie bolt, M10 nut", "17 N·m", "design value"], ["Wheel plate bolt, thin M6 nut", "6 N·m", "design value"], ["Steering clamp, M3 screw", "1 N·m", "design value"],
      ["Clamp posts, M4 x 40", "2 N·m", "assumption, to be tested"], ["All other screws", "firm by hand with the short end of the key", "no value set yet"]], [66, 60, 54])

# ---------------------------------------------------------------- screws at real size
h1("Screws at real size")
para("Lay the screw on its picture. First check your print: this bar must be exactly 50 mm long. If it isn't, print again at 100 %.", after=2)
t = table(1, [50])
shade(t.rows[0].cells[0], DARK)
p = cellp(t.rows[0].cells[0])
p.alignment = WD_ALIGN_PARAGRAPH.CENTER
put(p, "50 mm", 10, True, "FFFFFF")
para(after=2, size=4)
ch = D["chart"]
half = (len(ch) + 1) // 2
t = table(half, [51, 39, 51, 39], "C5D3E0")
for k, c in enumerate(ch):
    a, b = t.rows[k % half].cells[2 * (k // half):2 * (k // half) + 2]
    pic(cellp(a), IMG / c["file"], w=c["mm"], alt=c["label"])
    put(cellp(b), c["label"], 9.5)
    put(cellp(b, False), f"{c['qty']} in the robot", 9, True, DARK)
para("Length: measured under the head; flat-head screws with their head. The hatch also gets 2 thumb screws M4 x 10.", 10, after=0).paragraph_format.space_before = Pt(3)

# ---------------------------------------------------------------- all parts
h1("All parts")
para("Counted from the steps, for one whole robot. Screws are on the page before. Tick each part off before you start.", after=4)
tot, texts = collections.OrderedDict(), collections.Counter()
for s in D["steps"]:
    mk = s["make"]
    for f, q, lab in s["box"]:
        if f is None:
            texts[lab] += q * mk
        elif not f.startswith("screw_") and not lab.startswith("unit "):
            k = (s["title"] if lab in ("tube", "sleeve", "side plate a", "side plate b", "hub ring", "hub plate") else "", lab)
            if k not in tot:
                tot[k] = [f, 0, lab, s["id"]]
            tot[k][1] += q * mk
NAMES = {"F": "rear arm", "G": "front arm", "H": "bogie"}
SPLIT = {"corner plate (F, M or R)": "corner plate (2 F, 2 M, 2 R)"}
items = []
for f, q, lab, sid in tot.values():
    who = f" ({NAMES[sid[0]]})" if lab in ("tube", "sleeve", "side plate a", "side plate b", "hub ring", "hub plate") else ""
    items.append((f, q, SPLIT.get(lab, lab) + who))
boxes(items, 6, 14, 9)
doc.add_heading("Also needed, not drawn in the CAD", 3)
extra = [[f"{q}x", lab.replace(" (not drawn in the CAD)", "").replace(", not drawn", "")] for lab, q in texts.items()]
extra += [["", ""]] * (len(extra) % 2)
mid = len(extra) // 2
grid([["", "What", "", "What"]] + [a + b for a, b in zip(extra[:mid], extra[mid:])], [12, 78, 12, 78], size=9.5)

# ---------------------------------------------------------------- part 1
h1("Part 1: Workshop units")
para("Make these first. Mark each finished unit with its letter, and with L or R.", after=4)
t = table((len(D["units"]) + 1) // 2, [90, 90], "C5D3E0")
for k, (u, (name, n)) in enumerate(D["units"].items()):
    c = t.rows[k // 2].cells[k % 2]
    p = cellp(c)
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    pic(p, IMG / f"unit_{u}.png", h=28, alt=name)
    p = cellp(c, False)
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    put(p, f"{u}  ", 14, True, DARK)
    put(p, name, 11)
    put(p, f"   make {n}" if n > 1 else "", 11, True, "B26A00")
para(after=2, size=4)
para("Unit J, the corner seat, goes straight onto units F and H, so finish it there.", 10.5)
for s in n1:
    step(s)

# ---------------------------------------------------------------- part 2
h1("Part 2: Build the robot")
para("You need all the units from Part 1, hand tools and a clear table. Put the body on a box about 200 mm high from step 9 on, so the arms can hang.", after=6)
grid([["Steps", "What you build"], ["1 to 7", "Boards, switches and sensors in the body"], ["8", "Deck and emergency stop"], ["9 to 11", "Rear arms and balance bar"],
      ["12 to 14", "Front arms and knee actuators"], ["15 to 17", "Bogies, dampers and angle sensors"], ["18 to 23", "Wheels and steering"], ["24", "Batteries, only after the checks"]], [30, 150])
pic(para(after=4, align=WD_ALIGN_PARAGRAPH.CENTER), IMG / "done_rear.png", w=165, alt="The finished robot from behind")
for s in n2:
    step(s)

# ---------------------------------------------------------------- checks
h1("Checks before any power")
para("No batteries in the robot. If one line fails, stop and repair it first.", after=4)
grid([["OK", "Check", "How", "What you should see"],
      ["☐", "Arms free", "Lift one rear wheel by hand", "The other side's rear wheel goes down. Nothing rubs."],
      ["☐", "Bogies free", "Lift a front wheel 150 mm", "The bogie turns. The damper slows it, without springing back."],
      ["☐", "Knees", "Move the actuator rod by hand, power off", "Slow and stiff. The body rises and falls. No rubbing."],
      ["☐", "Steering", "Turn each outer wheel slowly to its stops, power off", "60° each way, touching nothing"],
      ["☐", "Middle motors", "Turn a bogie to its stop, each way", "The motor's end stays clear of the pivot"],
      ["☐", "Screws", "Look for the paint mark on every screw", "No screw without a mark"],
      ["☐", "Left over", "Look in the parts boxes", "Nothing left but spare shims"],
      ["☐", "Cables", "Do the tests in the wiring chapter", "All passed, before the batteries go in"]], [12, 32, 64, 72])
note("Raise the robot on blocks, wheels in the air, for the first power-up. Follow the manual's power-up chapter, with one hand near the red button.", RED, "FDE8E8", "First power")
doc.add_heading("Still open: settle these on the first build", 3)
bullets(["The size of the bought servo disc. Measure it before the steering clamp is made: sellers' sizes differ.",
         "The exact screws for the sensor hub and servo supply (step 2), and the lock nuts for the floor sensor brackets (steps 6 and 7).",
         "The tightening value for all other screws.",
         "Whether every tool really reaches. The project checked this by calculation only."])
h1("First build notes")
para("Write down what was different. That is how this book becomes proven.", after=4)
t = grid([["Step", "What was different", "Change the book to"]] + [["", "", ""] for _ in range(20)], [18, 81, 81])
for r in t.rows[1:]:
    r.height = Mm(10.5)

doc.save(sys.argv[1])
print("saved", sys.argv[1], len(D["steps"]), "steps")
