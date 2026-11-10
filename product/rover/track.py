"""Printable line-follower test track for the lesson (CP-10): the same oval the firmware's simulation uses.

    python product/rover/track.py
Writes product/rover/manual/track_oval_a4.pdf:
    page 1     plan with dimensions (lay it with 19 mm black electrical tape on white card, or print the tiles)
    pages 2-   1:1 tiles on A4 landscape, only the ones the tape crosses, each with a 100 mm scale bar
Track: two 600 mm straights joined by half circles of 250 mm radius (centreline), tape 19 mm wide.
"""
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

STRAIGHT, RADIUS, TAPE = 600.0, 250.0, 19.0   # mm; must match firmware/test/test_rover_line
OUT = Path(__file__).resolve().parent / "manual" / "track_oval_a4.pdf"
PAGE_W, PAGE_H = 297.0, 210.0                  # A4 landscape, mm
MARGIN = 12.0                                  # most printers cannot print the last few mm
TILE_W, TILE_H = PAGE_W - 2 * MARGIN, PAGE_H - 2 * MARGIN
MM = 1 / 25.4                                  # inches per mm


def centreline(n=720):
    pts = []
    for i in range(n + 1):  # anticlockwise, starting at the middle of the bottom straight
        s = i / n * (2 * STRAIGHT + 2 * math.pi * RADIUS)
        if s < STRAIGHT / 2:
            pts.append((s, -RADIUS))
        elif s < STRAIGHT / 2 + math.pi * RADIUS:
            a = -math.pi / 2 + (s - STRAIGHT / 2) / RADIUS
            pts.append((STRAIGHT / 2 + RADIUS * math.cos(a), RADIUS * math.sin(a)))
        elif s < 1.5 * STRAIGHT + math.pi * RADIUS:
            pts.append((STRAIGHT / 2 - (s - STRAIGHT / 2 - math.pi * RADIUS), RADIUS))
        elif s < 1.5 * STRAIGHT + 2 * math.pi * RADIUS:
            a = math.pi / 2 + (s - 1.5 * STRAIGHT - math.pi * RADIUS) / RADIUS
            pts.append((-STRAIGHT / 2 + RADIUS * math.cos(a), RADIUS * math.sin(a)))
        else:
            pts.append((-STRAIGHT / 2 + (s - 1.5 * STRAIGHT - 2 * math.pi * RADIUS), -RADIUS))
    return pts


def tape(ax, pts):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color="black", linewidth=TAPE * MM * 72, solid_capstyle="butt", solid_joinstyle="round")


def plan_page(pdf, pts):
    fig = plt.figure(figsize=(PAGE_W * MM, PAGE_H * MM))
    ax = fig.add_axes([0.06, 0.12, 0.88, 0.7])
    ax.set_aspect("equal")
    ax.axis("off")
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color="black", linewidth=4)
    hx, hy = STRAIGHT / 2 + RADIUS, RADIUS
    ax.annotate("", xy=(-STRAIGHT / 2, -hy - 60), xytext=(STRAIGHT / 2, -hy - 60),
                arrowprops=dict(arrowstyle="<->", lw=0.8))
    ax.text(0, -hy - 85, f"straight {STRAIGHT:.0f} mm", ha="center", fontsize=9)
    ax.plot([STRAIGHT / 2, STRAIGHT / 2 + RADIUS], [0, 0], color="#d35400", lw=0.8)
    ax.text(STRAIGHT / 2 + RADIUS / 2, 12, f"R {RADIUS:.0f} mm", ha="center", fontsize=9, color="#d35400")
    ax.annotate("", xy=(hx + 50, -hy), xytext=(hx + 50, hy), arrowprops=dict(arrowstyle="<->", lw=0.8))
    ax.text(hx + 62, 0, f"{2 * RADIUS:.0f} mm\n(centre to centre)", va="center", fontsize=9)
    ax.plot([0, 0], [-hy - 25, -hy + 25], color="#2e7d32", lw=2)
    ax.text(0, -hy + 35, "start", ha="center", fontsize=9, color="#2e7d32")
    ax.annotate("", xy=(120, -hy + 22), xytext=(40, -hy + 22), arrowprops=dict(arrowstyle="-|>", lw=1.2))
    ax.set_xlim(-hx - 40, hx + 170)
    ax.set_ylim(-hy - 100, hy + 40)
    fig.text(0.06, 0.93, "Line follower test track (oval)", fontsize=16, weight="bold")
    fig.text(0.06, 0.885, f"Black line {TAPE:.0f} mm wide on white. Overall about {2 * hx + TAPE:.0f} x "
             f"{2 * hy + TAPE:.0f} mm. Lap length {2 * STRAIGHT + 2 * math.pi * RADIUS:.0f} mm.", fontsize=10)
    fig.text(0.06, 0.05, "Option A: 19 mm black electrical tape on white manila card or a white floor, using these "
             "dimensions. Option B: print the next pages at 100 % (no 'fit to page'), check each 100 mm bar with a "
             "ruler, trim along the grey frame and tape the sheets together by their labels.", fontsize=8.5,
             wrap=True)
    pdf.savefig(fig)
    plt.close(fig)


def tiles(pdf, pts):
    x0 = -(STRAIGHT / 2 + RADIUS + TAPE)
    y0 = -(RADIUS + TAPE)
    cols = math.ceil(-2 * x0 / TILE_W)
    rows = math.ceil(-2 * y0 / TILE_H)
    n = 0
    for r in range(rows):
        for c in range(cols):
            tx0, ty0 = x0 + c * TILE_W, y0 + r * TILE_H
            near = [p for p in pts if tx0 - TAPE <= p[0] <= tx0 + TILE_W + TAPE and ty0 - TAPE <= p[1] <= ty0 + TILE_H + TAPE]
            if not near:
                continue
            fig = plt.figure(figsize=(PAGE_W * MM, PAGE_H * MM))
            ax = fig.add_axes([MARGIN / PAGE_W, MARGIN / PAGE_H, TILE_W / PAGE_W, TILE_H / PAGE_H])
            ax.set_xlim(tx0, tx0 + TILE_W)
            ax.set_ylim(ty0, ty0 + TILE_H)
            ax.axis("off")
            tape(ax, pts)
            ax.plot([tx0, tx0 + TILE_W, tx0 + TILE_W, tx0, tx0], [ty0, ty0, ty0 + TILE_H, ty0 + TILE_H, ty0],
                    color="#9aa3ad", lw=0.4, clip_on=False)
            label = f"{chr(65 + rows - 1 - r)}{c + 1}"
            fig.text(0.5, 1 - 6 / PAGE_H, f"Tile {label}  (row A is the top row; column "
                     f"{c + 1} from the left)", ha="center", fontsize=8, color="#5f6b73")
            bx = MARGIN / PAGE_W
            fig.add_artist(plt.Line2D([bx, bx + 100 / PAGE_W], [5 / PAGE_H, 5 / PAGE_H], color="#d35400", lw=1.5))
            fig.text(bx + 102 / PAGE_W, 4 / PAGE_H, "100 mm: check with a ruler", fontsize=7, color="#d35400")
            pdf.savefig(fig)
            plt.close(fig)
            n += 1
    return n, rows, cols


def main():
    pts = centreline()
    OUT.parent.mkdir(parents=True, exist_ok=True)
    with PdfPages(OUT) as pdf:
        plan_page(pdf, pts)
        n, rows, cols = tiles(pdf, pts)
    print(f"wrote {OUT}: plan + {n} tiles (grid {rows} x {cols})")


if __name__ == "__main__":
    main()
