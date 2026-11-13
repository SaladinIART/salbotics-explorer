"""Build the shareable build manual page (CP-P10): mechanical assembly + wiring in one self-contained HTML file.

    python product/rover/manual/make_page.py [out.html]      (default: product/rover/manual/out/build_manual.html)
Content comes from the same sources as the manual chapters, so the page cannot drift from them:
cad/rover/hardware_bom.py (stages, fasteners, how each joint goes together), the step pictures in img/,
product/rover/wiring.py (power path, plug map, cables, checks) and pcb/carrier.py (plug pins).
"""
import base64
import html
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "cad" / "rover"))
sys.path.insert(0, str(ROOT / "product" / "rover"))
import hardware_bom as HB  # noqa: E402
import wiring as W  # noqa: E402

C, L = W.C, W.L
OUT = HERE / "out" / "build_manual.html"
E = html.escape

# stage -> (pictures, short title shown on the page, kit)
STAGE_PICS = {1: ["step1_brackets.png", "step1_under.png", "joint_foot.png"], 2: ["step2_motors.png"],
              3: ["step3_wheels.png"], 4: ["step4_boards.png"], 5: ["step5_deck.png", "joint_column.png"],
              6: ["step6_carrier_bench.png"], 7: ["step7_carrier.png"], 8: ["step6_controller.png"],
              9: ["laser_pack.png"]}
STAGE_NOTES = {
    3: "Push each wheel onto its hex coupler; tighten the coupler set screws on the motor shaft's flat.",
    4: "Before the deck goes on: plug MOT-FL, MOT-RL, MOT-FR, MOT-RR into the motors, IMU into the IMU, BAT onto "
       "the protection board and SW onto the switch. Gather the free ends at the centre with a cable tie. "
       "Cells stay out.",
    5: "Thread the cable bundle up through the deck's centre hole while you lower the deck.",
    7: "Thread the bundle through the carrier's round hole as you lower it. USB end faces the robot's left.",
    8: "ESP32 into its sockets, MDD3As onto their standoffs (terminal block to the front), then every plug: see "
       "Wiring, step 4.",
    9: "FYP Pro only. With the forklift fitted, the front sensor moves onto the fork carriage.",
}


def img(name, alt):
    data = base64.b64encode((HERE / "img" / name).read_bytes()).decode("ascii")
    return f'<figure class="plate"><img src="data:image/png;base64,{data}" alt="{E(alt)}" loading="lazy"></figure>'


def fastener_table(rows):
    want = {}
    for r in rows:
        for k, q in r["items"].items():
            want[k] = want.get(k, 0) + q * r["n"]
    if not want:
        return '<p class="muted">No fasteners in this step.</p>'
    body = "".join(f"<tr><td>{E(k)}</td><td class=num>{q}</td></tr>" for k, q in sorted(want.items()))
    return f'<table class="parts"><thead><tr><th>Hardware</th><th class=num>Qty</th></tr></thead><tbody>{body}</tbody></table>'


def mechanical():
    res = HB.build()
    out = []
    for st, name in HB.STAGES.items():
        rows = [r for r in res["rows"] if r["stage"] == st]
        how = "".join(f"<li><b>{E(r['type'])}</b> (x{r['n']}): {E(r['how'])}</li>" for r in rows)
        note = f'<p class="note">{E(STAGE_NOTES[st])}</p>' if st in STAGE_NOTES else ""
        pics = "".join(img(p, f"Stage {st}: {name}") for p in STAGE_PICS[st])
        out.append(f'''<section class="stage" id="stage-{st}">
  <header class="stage-head"><span class="stage-no">Stage {st}</span><h3>{E(name)}</h3></header>
  <div class="stage-body"><div class="pics">{pics}</div>
  <div class="text">{note}<ul class="how">{how}</ul>{fastener_table(rows)}</div></div>
</section>''')
    return "\n".join(out)


def power_svg():
    # Two left-to-right chains (D-025: motor pack, control pack), each with the branches off its bus.
    w, gap = 104, 26
    chains = [
        ("Motor pack", [("2 x 18650", "cells"), ("BMS", "protection"), ("J1", "XT30"), ("F1", "10 A fuse"),
                        ("J2", "motor switch"), ("VMOT", "R11 shunt, bus")], ["", "BAT", "", "", "SW", ""],
         [("J3 → PWR-L → left MDD3A", "FL, RL motors"), ("J4 → PWR-R → right MDD3A", "FR, RR motors"),
          ("U3 INA219 across R11", "motor pack volts and amps (I2C)"), ("F2 / F3 1.1 A", "pack header, servo")]),
        ("Control pack", [("2 x 18650", "cells"), ("BMS", "protection"), ("switch", "control switch"),
                          ("J20", "terminal"), ("F4", "1.1 A PTC"), ("VCTRL", "control bus")],
         ["", "CTRL", "CTRL", "", "", ""],
         [("U2 5.2 V → D1 → 5 V rail", "ESP32 5V, buzzer, pack header"),
          ("R1 / R2 divider → GPIO 1", "control pack volts")]),
    ]
    parts, y = [], 18
    for title, boxes, tags, branches in chains:
        parts.append(f'<text class="b1" x="8" y="{y - 4}">{E(title)}</text>')
        y += 8
        for i, ((a, b), t) in enumerate(zip(boxes, tags)):
            x = 8 + i * (w + gap)
            cls = "bus" if i == len(boxes) - 1 else "box"
            parts.append(f'<rect class="{cls}" x="{x}" y="{y}" width="{w}" height="46" rx="6"/>'
                         f'<text class="t1" x="{x + w / 2}" y="{y + 20}">{E(a)}</text>'
                         f'<text class="t2" x="{x + w / 2}" y="{y + 37}">{E(b)}</text>')
            if i:
                x0 = x - gap
                parts.append(f'<line class="wire" x1="{x0}" y1="{y + 23}" x2="{x - 4}" y2="{y + 23}" '
                             'marker-end="url(#ar)"/>')
                if t:
                    parts.append(f'<text class="tag" x="{x0 + gap / 2}" y="{y + 12}">{t}</text>')
        bx = 8 + (len(boxes) - 1) * (w + gap) + w / 2
        for k, (a, b) in enumerate(branches):
            yy = y + 78 + k * 34
            parts.append(f'<path class="wire" d="M{bx} {y + 46} V{yy + 13} H{bx - 220}" marker-end="url(#ar)"/>'
                         f'<text class="b1" x="{bx - 228}" y="{yy + 10}">{E(a)}</text>'
                         f'<text class="b2" x="{bx - 228}" y="{yy + 25}">{E(b)}</text>')
        y += 78 + len(branches) * 34 + 24
    return (f'<svg class="power" viewBox="0 0 {8 + 6 * (w + gap)} {y}" role="img" aria-label="Power path">'
            '<defs><marker id="ar" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" '
            'orient="auto-start-reverse"><path d="M0 0 L10 5 L0 10 z" class="arrow"/></marker></defs>'
            + "".join(parts) + "</svg>")


def wiring():
    cs = W.cables()
    by_ref = {c["a_ref"]: c["tag"] for c in cs}
    plugs = []
    for ref, (value, _fp, pins, note) in C.PARTS.items():
        if not ref.startswith("J") or ref in ("J7", "J8"):
            continue
        tag = by_ref.get(ref)
        plugs.append(f"<tr><td class=mono>{ref}</td><td>{E(value)}</td><td class=mono>{E(', '.join(pins))}</td>"
                     f"<td>{'<span class=tag>' + E(tag) + '</span>' if tag else '<span class=muted>spare</span>'}</td></tr>")
    cable_rows = "".join(
        f"<tr><td><span class=tag>{E(c['tag'])}</span></td><td>{E(c['what'])}</td><td>{E(c['a_plug'])}</td>"
        f"<td>{E(c['b_desc'])}</td><td class=num>{c['awg']}</td><td class=num>{c['length_mm']}</td></tr>" for c in cs)
    details = []
    for c in cs:
        wires = "".join(f"<tr><td class=mono>{E(s)}</td><td>{E(col)}</td><td class=mono>{E(a)}</td><td>{E(b)}</td></tr>"
                        for s, col, a, b in c["wires"])
        note = f"<p>{E(c['note'])}</p>" if c["note"] else ""
        details.append(f'<details><summary><span class=tag>{E(c["tag"])}</span> {E(c["what"])}'
                       f'<span class="muted"> · {c["length_mm"]} mm, {c["awg"]} AWG</span></summary>{note}'
                       '<div class="scroll"><table><thead><tr><th>Signal</th><th>Colour</th><th>Carrier end</th>'
                       f'<th>Other end</th></tr></thead><tbody>{wires}</tbody></table></div></details>')
    return f'''
<h3>Power path</h3>
<p>Follow the energy the way a fault current would travel. Tags on the arrows are cable tags.</p>
<div class="scroll">{power_svg()}</div>
<ul class="facts">
<li>The <b>fuse</b> protects the wires: 10 A, above the 8.2 A all four motors draw when stalled.</li>
<li><b>Two packs</b> (D-025): a stalled motor can no longer pull the controllers' supply down. Switch both on to drive;
with the motor switch off the robot stays on and refuses to move.</li>
<li>Motor current runs from the MDD3A terminals straight to the motors and never crosses the PCB.</li>
<li>Encoders and sensors run on 3.3 V from the ESP32 board: its pins are damaged by 5 V.</li>
</ul>
<h3>Carrier plug map</h3>
<p>Every carrier plug has its cable tag printed next to it on the board.</p>
<div class="scroll"><table><thead><tr><th>Plug</th><th>Type</th><th>Pins (1 to n)</th><th>Cable</th></tr></thead>
<tbody>{"".join(plugs)}</tbody></table></div>
<h3>Cable set</h3>
<p>{len(cs)} pre-made cables, tagged at both ends. Lengths are calculated along the route in the CAD plus 60 mm.</p>
<div class="scroll"><table><thead><tr><th>Tag</th><th>Cable</th><th>Carrier end</th><th>Other end</th>
<th class=num>AWG</th><th class=num>mm</th></tr></thead><tbody>{cable_rows}</tbody></table></div>
<h3>Wire by wire</h3>
{"".join(details)}
<h3>Order of wiring</h3>
<ol class="steps">
<li><b>End of stage 4:</b> plug the MOT cables into the motors, IMU, BAT and SW; bundle the free ends at the centre.</li>
<li><b>Stage 5:</b> bundle up through the deck's cable hole. <b>Stage 7:</b> through the carrier's round hole.</li>
<li><b>Stage 8:</b> encoder plugs into J9-J12, motor wires into the MDD3A terminals (FL: left M1A/M1B, RL: left
M2A/M2B, FR: right M1A/M1B, RR: right M2A/M2B), PWR-L/R from J3/J4 to VB+/VB-, SIG-L/R from J5/J6 to the input pins
(red tag on M1A), IMU into J13, BAT into J1, SW into J2.</li>
<li><b>FYP Pro:</b> LAS-FL into J15, LAS-F into J17, LAS-FR into J16.</li>
<li>Tie the bundle clear of the wheels and sharp edges.</li>
</ol>'''


CHECKS = [("Every cable tag against the plug name next to it", "all match", "swap the plugs"),
          ("Resistance J3 VB+ to VB- (cells out)", "climbs above 1 kΩ within a few seconds", "a short: find it first"),
          ("Continuity BAT+ at the cable to J2 IN", "under 1 Ω (through the fuse)", "fuse missing or blown"),
          ("MDD3A 5VO pin to GND, SIG cable plugged", "not 0 Ω", "SIG cable turned round: red tag on M1A"),
          ("Regulator OUT+ to OUT-, ESP32 out of its sockets, switch on", "set to 5.2 V (5.1-5.3)",
           "no output: fuse, SW cable, BAT plug"),
          ("ESP32 5V pin, board in its sockets", "4.8-4.9 V", "board the wrong way round (USB to the left)"),
          ("ESP32 3V3 pin", "3.2-3.4 V", "board fault"),
          ("GPIO 1", "battery volts x 0.248 (8.0 V reads 1.98 V)", "divider fault on the carrier")]


def page():
    checks = "".join(f"<tr><td class=num>{i}</td><td>{E(a)}</td><td>{E(b)}</td><td>{E(c)}</td></tr>"
                     for i, (a, b, c) in enumerate(CHECKS, 1))
    return f'''<title>Salbotics Robot Build Manual</title>
<meta name="claude:viewport-fit-sides" content="cover">
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=IBM+Plex+Mono:wght@500&family=IBM+Plex+Sans+Condensed:wght@600;700&family=IBM+Plex+Sans:wght@400;600&display=swap">
<style>
/* Workshop manual: a narrow reading column, stage cards with the CAD picture on a white plate beside the parts. */
:root {{
  --bg: #f3f5f4; --surface: #ffffff; --fg: #18211d; --muted: #5c6b64; --line: #d5ddd9;
  --pcb: #1d5c3a; --pcb-soft: #e3efe8; --warn: #b4530f; --warn-soft: #fbeee3; --plate: #ffffff;
  --display: "IBM Plex Sans Condensed", "Arial Narrow", system-ui, sans-serif;
  --body: "IBM Plex Sans", system-ui, -apple-system, "Segoe UI", sans-serif;
  --mono: "IBM Plex Mono", ui-monospace, "Cascadia Mono", Consolas, monospace;
}}
@media (prefers-color-scheme: dark) {{ :root:not([data-theme="light"]) {{
  --bg: #111614; --surface: #18201c; --fg: #e3ebe7; --muted: #93a39b; --line: #2b3732;
  --pcb: #6cc59a; --pcb-soft: #1d2f26; --warn: #f0a46a; --warn-soft: #33241a; --plate: #f6f7f6; color-scheme: dark }} }}
:root[data-theme="dark"] {{
  --bg: #111614; --surface: #18201c; --fg: #e3ebe7; --muted: #93a39b; --line: #2b3732;
  --pcb: #6cc59a; --pcb-soft: #1d2f26; --warn: #f0a46a; --warn-soft: #33241a; --plate: #f6f7f6; color-scheme: dark }}
body {{ background: var(--bg); color: var(--fg); font: 15px/1.55 var(--body); }}
.wrap {{ max-width: 1040px; margin: 0 auto; padding-block: 28px 64px;
  padding-left: max(16px, env(safe-area-inset-left, 0px)); padding-right: max(16px, env(safe-area-inset-right, 0px)); }}
h1, h2, h3 {{ font-family: var(--display); text-wrap: balance; line-height: 1.15; margin: 0; }}
h1 {{ font-size: clamp(28px, 5vw, 40px); }}
h2 {{ font-size: 26px; margin-top: 48px; padding-top: 12px; border-top: 2px solid var(--fg); }}
h3 {{ font-size: 19px; margin-top: 28px; }}
p, li {{ max-width: 70ch; }}
.lede {{ color: var(--muted); font-size: 16px; margin-top: 10px; }}
.status {{ display: inline-block; margin-top: 14px; padding: 6px 12px; border-radius: 4px; background: var(--warn-soft);
  color: var(--warn); font-weight: 600; font-size: 13px; }}
nav.toc {{ position: sticky; top: env(safe-area-inset-top, 0px); z-index: 5; background: var(--bg); display: flex; gap: 6px 18px;
  flex-wrap: wrap; padding: 10px 0; margin-top: 20px; border-bottom: 1px solid var(--line); font-size: 14px; }}
body::before {{ content: ""; position: fixed; inset: 0 0 auto; height: env(safe-area-inset-top, 0px); z-index: 10; background: var(--bg); }}
nav.toc a {{ color: var(--fg); text-decoration: none; font-weight: 600; }}
nav.toc a:hover, nav.toc a:focus-visible {{ color: var(--pcb); text-decoration: underline; }}
a {{ color: var(--pcb); }}
.rules {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(220px, 1fr)); gap: 12px; margin-top: 18px; }}
.rules div {{ background: var(--surface); border: 1px solid var(--line); border-radius: 6px; padding: 12px 14px; min-width: 0; }}
.rules b {{ display: block; font-family: var(--display); font-size: 15px; }}
.stage {{ margin-top: 22px; background: var(--surface); border: 1px solid var(--line); border-radius: 8px; overflow: hidden; }}
.stage-head {{ display: flex; align-items: baseline; gap: 12px; padding: 12px 16px; background: var(--pcb-soft); }}
.stage-no {{ font-family: var(--mono); font-size: 13px; color: var(--pcb); letter-spacing: .04em; text-transform: uppercase; }}
.stage-head h3 {{ margin: 0; }}
.stage-body {{ display: grid; grid-template-columns: minmax(0, 1.25fr) minmax(0, 1fr); gap: 16px; padding: 16px; }}
@media (max-width: 760px) {{ .stage-body {{ grid-template-columns: 1fr; }} }}
.pics {{ display: grid; gap: 10px; min-width: 0; }}
.plate {{ margin: 0; background: var(--plate); border-radius: 6px; padding: 6px; border: 1px solid var(--line); }}
.plate img {{ display: block; width: 100%; height: auto; }}
.text {{ min-width: 0; }}
.how {{ padding-left: 18px; margin: 0 0 12px; }}
.how li {{ margin-bottom: 6px; }}
.note {{ background: var(--warn-soft); color: var(--fg); border-left: 3px solid var(--warn); padding: 8px 12px; margin: 0 0 12px; border-radius: 0 4px 4px 0; }}
table {{ border-collapse: collapse; width: 100%; font-size: 14px; }}
th, td {{ text-align: left; padding: 6px 8px; border-bottom: 1px solid var(--line); vertical-align: top; }}
th {{ font-family: var(--display); font-size: 13px; letter-spacing: .03em; color: var(--muted); }}
.num {{ text-align: right; font-variant-numeric: tabular-nums; }}
.mono {{ font-family: var(--mono); font-size: 13px; }}
.muted {{ color: var(--muted); }}
.tag {{ font-family: var(--mono); font-size: 12.5px; background: var(--fg); color: var(--bg); padding: 1px 6px; border-radius: 3px; white-space: nowrap; }}
.scroll {{ overflow-x: auto; }}
details {{ border: 1px solid var(--line); border-radius: 6px; background: var(--surface); margin-top: 8px; padding: 8px 12px; }}
details summary {{ cursor: pointer; font-weight: 600; }}
details summary:focus-visible {{ outline: 2px solid var(--pcb); outline-offset: 2px; }}
svg.power {{ width: 100%; min-width: 640px; height: auto; margin-top: 8px; }}
svg.power .box {{ fill: var(--surface); stroke: var(--fg); stroke-width: 1.2; }}
svg.power .bus {{ fill: var(--pcb-soft); stroke: var(--pcb); stroke-width: 1.6; }}
svg.power .t1 {{ fill: var(--fg); font: 600 14px var(--display); text-anchor: middle; }}
svg.power .t2 {{ fill: var(--muted); font: 11px var(--body); text-anchor: middle; }}
svg.power .wire {{ stroke: var(--fg); stroke-width: 1.4; fill: none; }}
svg.power .arrow {{ fill: var(--fg); }}
svg.power .tag {{ fill: var(--pcb); font: 600 11px var(--mono); text-anchor: middle; }}
svg.power .b1 {{ fill: var(--fg); font: 600 12px var(--body); text-anchor: end; }}
svg.power .b2 {{ fill: var(--muted); font: 11px var(--body); text-anchor: end; }}
.facts li, .steps li {{ margin-bottom: 6px; }}
footer {{ margin-top: 56px; color: var(--muted); font-size: 13px; border-top: 1px solid var(--line); padding-top: 14px; }}
</style>
<div class="wrap">
<header>
  <h1>Salbotics robot build manual</h1>
  <p class="lede">Mechanical assembly and wiring for the robot with the carrier PCB: Starter kit, plus the FYP Pro
  sensors. Pictures and part counts come straight from the CAD; the wiring comes from the PCB design.</p>
  <span class="status">Draft: nobody has built one from this yet. The first build (CP-9) checks every step.</span>
  <div class="rules">
    <div><b>Battery out while you build</b>Switch off and cells out until the power-up checks.</div>
    <div><b>Never force a plug</b>JST plugs fit one way. Screw terminals: ferrule in fully, tighten, tug.</div>
    <div><b>Emergency stop</b>Enter on an empty line in the Serial Monitor, or STOP on the phone.</div>
  </div>
</header>
<nav class="toc" aria-label="Sections"><a href="#mechanical">Mechanical assembly</a><a href="#wiring">Wiring</a>
<a href="#checks">Checks</a><a href="#crimp">Crimping lesson</a></nav>
<h2 id="mechanical">Mechanical assembly</h2>
<p>Nine stages. Each leaves spanner room for the next (checked in the CAD with 5 mm around every nut). Tools: two
5.5 mm spanners, a 5 mm spanner for the brass standoffs, a small screwdriver.</p>
{mechanical()}
<h2 id="wiring">Wiring</h2>
{wiring()}
<h2 id="checks">Checks before and at power-up</h2>
<p>In order. Each one checks something that could damage the next part if it were wrong.</p>
<div class="scroll"><table><thead><tr><th class=num>#</th><th>Measure</th><th>Expected</th><th>If not</th></tr></thead>
<tbody>{checks}</tbody></table></div>
<h2 id="crimp">Optional lesson: crimp a JST-XH cable</h2>
<ol class="steps"><li>Strip 2 mm. The bare wire must not reach past the pin's wire barrel.</li>
<li>Crimp the wire barrel and the insulation barrel in one squeeze. Tug test: the pin must not come off.</li>
<li>Push the pin into the housing until it clicks, latch side up. Tug again.</li>
<li>Check every wire end to end with the multimeter's beeper before it goes near the robot.</li></ol>
<p>A crimp that only grips the insulation works on the bench and fails when the motor shakes it: the most common
wiring fault in student robots.</p>
<footer>Made by <span class=mono>product/rover/manual/make_page.py</span> from the CAD hardware list, the step
pictures, the cable list (<span class=mono>wiring.py</span>) and the carrier PCB design (CP-P10, D-023). Numbers
marked Assumption in the source files are checked on the first build.</footer>
</div>
'''


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else OUT
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(page(), encoding="utf-8")
    print(f"wrote {out} ({out.stat().st_size // 1024} KB)")


if __name__ == "__main__":
    main()
