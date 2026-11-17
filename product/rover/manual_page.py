"""Shareable single-file HTML pages for the Explorer 6 and Gecko manuals (drafts), built from their Markdown pages.

    python product/rover/manual_page.py
writes product/rover/manual_e6/out/explorer6_manual.html and product/rover/manual_gecko/out/gecko_manual.html
(build output, not committed). The pictures are embedded, so each page is one file to send or print. A small
Markdown reader (headings, paragraphs, lists, tables, pictures, bold, code, links) keeps it free of extra packages.
"""
from __future__ import annotations

import base64
import html
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
BOOKS = {
    "manual_e6": ("Salbotics Explorer 6", "explorer6_manual.html",
                  ["README.md", "01_build.md", "02_setup_test.md", "fyp_experiments.md"]),
    "manual_gecko": ("Salbotics Gecko", "gecko_manual.html",
                     ["README.md", "01_build_and_test.md", "fyp_experiments.md"]),
}
E = html.escape


def inline(text, folder):
    t = E(text)
    t = re.sub(r"`([^`]+)`", r"<code>\1</code>", t)
    t = re.sub(r"\*\*([^*]+)\*\*", r"<strong>\1</strong>", t)
    t = re.sub(r"\[([^\]]+)\]\(([\w.]+)\.md\)", r'<a href="#\2">\1</a>', t)   # links between the pages
    t = re.sub(r"\[([^\]]+)\]\((https://[^)]+)\)", r'<a href="\2">\1</a>', t)
    return t


def picture(alt, src, folder):
    data = base64.b64encode((folder / src).read_bytes()).decode()
    return f'<figure><img alt="{E(alt)}" src="data:image/png;base64,{data}"><figcaption>{E(alt)}</figcaption></figure>'


def md_to_html(md, folder):
    out, lines, i = [], md.splitlines(), 0
    while i < len(lines):
        ln = lines[i]
        if not ln.strip():
            i += 1
            continue
        m = re.match(r"(#{1,3}) (.*)", ln)
        if m:
            lvl = len(m.group(1)) + 1                         # the page title is the only h1
            out.append(f"<h{lvl}>{inline(m.group(2), folder)}</h{lvl}>")
            i += 1
            continue
        m = re.match(r"!\[([^\]]*)\]\(([^)]+)\)", ln.strip())
        if m:
            out.append(picture(m.group(1), m.group(2), folder))
            i += 1
            continue
        if ln.strip().startswith("|"):                       # a table, also one indented under a list item
            rows = []
            while i < len(lines) and lines[i].strip().startswith("|"):
                cells = [c.strip() for c in lines[i].strip().strip("|").split("|")]
                if not all(re.fullmatch(r"-+", c) for c in cells):
                    rows.append(cells)
                i += 1
            head = "".join(f"<th>{inline(c, folder)}</th>" for c in rows[0])
            body = "".join("<tr>" + "".join(f"<td>{inline(c, folder)}</td>" for c in r) + "</tr>" for r in rows[1:])
            out.append(f'<div class="tw"><table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table></div>')
            continue
        m = re.match(r"(\s*)(- |\d+\. )(.*)", ln)
        if m:
            tag = "ol" if m.group(2)[0].isdigit() else "ul"
            items = []
            while i < len(lines):
                mm = re.match(r"(\s*)(- |\d+\. )(.*)", lines[i])
                if mm and len(mm.group(1)) == len(m.group(1)):
                    items.append(mm.group(3))
                elif lines[i].startswith(m.group(1) + "  ") and lines[i].strip() and items and                         not lines[i].strip().startswith("|"):
                    items[-1] += " " + lines[i].strip().lstrip("- ")   # nested or wrapped lines join the item
                else:
                    break
                i += 1
            out.append(f"<{tag}>" + "".join(f"<li>{inline(t, folder)}</li>" for t in items) + f"</{tag}>")
            continue
        para = []
        while i < len(lines) and lines[i].strip() and not re.match(r"(#|\s*\||!\[|\s*(- |\d+\. ))", lines[i]):
            para.append(lines[i].strip())
            i += 1
        out.append(f"<p>{inline(' '.join(para), folder)}</p>")
    return "\n".join(out)


CSS = """
:root { --bg:#f3f5f4; --surface:#fff; --fg:#18211d; --muted:#5c6b64; --line:#d5ddd9; --accent:#1d5c3a; --warn:#b4530f;
  --warn-soft:#fbeee3; }
@media (prefers-color-scheme: dark) { :root:not([data-theme="light"]) { --bg:#111614; --surface:#18201c; --fg:#e3ebe7;
  --muted:#93a39b; --line:#2b3732; --accent:#6cc59a; --warn:#f0a46a; --warn-soft:#33241a; color-scheme: dark } }
:root[data-theme="dark"] { --bg:#111614; --surface:#18201c; --fg:#e3ebe7; --muted:#93a39b; --line:#2b3732;
  --accent:#6cc59a; --warn:#f0a46a; --warn-soft:#33241a; color-scheme: dark }
body { background: var(--bg); color: var(--fg); font: 15px/1.55 system-ui, -apple-system, "Segoe UI", sans-serif;
  margin: 0; }
.wrap { max-width: 980px; margin: 0 auto; padding: 28px 16px 64px; }
h1 { font-size: clamp(28px, 5vw, 40px); margin: 0; }
h2 { font-size: 24px; margin-top: 44px; padding-top: 10px; border-top: 2px solid var(--fg); }
h3 { font-size: 18px; margin-top: 26px; }
p, li { max-width: 72ch; }
.status { display: inline-block; margin-top: 12px; padding: 6px 12px; border-radius: 4px; background: var(--warn-soft);
  color: var(--warn); font-weight: 600; font-size: 13px; }
.tw { overflow-x: auto; margin: 14px 0; }
table { border-collapse: collapse; background: var(--surface); font-size: 14px; min-width: 60%; }
th, td { border: 1px solid var(--line); padding: 6px 9px; text-align: left; vertical-align: top; }
th { background: var(--bg); }
code { font: 13px ui-monospace, Consolas, monospace; background: var(--surface); border: 1px solid var(--line);
  padding: 0 4px; border-radius: 3px; }
figure { margin: 18px 0; background: #fff; border: 1px solid var(--line); border-radius: 6px; padding: 8px; }
figure img { width: 100%; height: auto; display: block; }
figcaption { color: #5c6b64; font-size: 13px; margin-top: 4px; }
a { color: var(--accent); }
@media print { h2 { break-before: page; } figure { break-inside: avoid; } }
"""


def build(folder_name):
    title, out_name, pages = BOOKS[folder_name]
    folder = HERE / folder_name
    parts = []
    for p in pages:
        anchor = Path(p).stem
        parts.append(f'<section id="{anchor}">{md_to_html((folder / p).read_text(encoding="utf-8"), folder)}</section>')
    doc = (f"<!doctype html><html lang=en><head><meta charset=utf-8><meta name=viewport "
           f'content="width=device-width,initial-scale=1"><title>{E(title)} manual</title><style>{CSS}</style></head>'
           f'<body><div class="wrap"><h1>{E(title)}</h1><div class="status">Draft: not built yet. Every number is '
           f"Calculated or an Assumption until the first build measures it.</div>{''.join(parts)}</div></body></html>")
    out = folder / "out" / out_name
    out.parent.mkdir(exist_ok=True)
    out.write_text(doc, encoding="utf-8")
    return out


def main():
    for name in BOOKS:
        p = build(name)
        print("wrote", p, round(p.stat().st_size / 1e6, 2), "MB")


if __name__ == "__main__":
    main()
