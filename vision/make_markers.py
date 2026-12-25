"""Print sheet for the 4 ArUco markers: US Letter, true size, vector PDF.

Needs opencv-python and matplotlib. Run: python make_markers.py
Print at 100% ("Actual size"), then check the 100 mm line with a ruler.
"""
from pathlib import Path

import cv2
import matplotlib

matplotlib.use("pdf")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

DICT = cv2.aruco.DICT_4X4_50
MARKER = 50.0  # black square, mm
TILE = 84.0  # cut-out square, mm
PAGE = (215.9, 279.4)  # US Letter, mm
# id: (name, forward mm, left mm) of the marker centre from the pan axis. Targets only: measure the
# real positions once the markers are stuck down, and use those in the code.
MARKERS = {0: ("front left", 296, 180), 1: ("front right", 296, -180),
           2: ("back left", 50, 250), 3: ("back right", 50, -250)}
CENTRES = {0: (61.0, 208.0), 1: (154.9, 208.0), 2: (61.0, 118.0), 3: (154.9, 118.0)}  # on the page


def draw_marker(ax, marker_id, cx, cy):
    bits = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(DICT), marker_id, 6)
    cell = MARKER / 6
    x0, y0 = cx - MARKER / 2, cy + MARKER / 2
    ax.add_patch(Rectangle((x0, y0 - MARKER), MARKER, MARKER, fc="black", ec="none"))
    for r in range(6):
        c = 0
        while c < 6:  # merge neighbouring white cells so no hairline shows between them
            if bits[r, c] < 128:
                c += 1
                continue
            start = c
            while c < 6 and bits[r, c] >= 128:
                c += 1
            above = r > 0 and (bits[r - 1, start:c] >= 128).any()
            pad = 0.02 if above else 0.0
            ax.add_patch(Rectangle((x0 + start * cell, y0 - (r + 1) * cell), (c - start) * cell, cell + pad,
                                   fc="white", ec="none"))


def draw_tile(ax, marker_id):
    name, fwd, left = MARKERS[marker_id]
    cx, cy = CENTRES[marker_id]
    h = TILE / 2
    ax.add_patch(Rectangle((cx - h, cy - h), TILE, TILE, fc="none", ec="0.6", lw=0.5, ls=(0, (4, 4))))
    for dx, dy in ((0, 1), (0, -1), (1, 0), (-1, 0)):  # centre ticks, for lining up with pencil lines
        ax.plot([cx + dx * h, cx + dx * (h - 5)], [cy + dy * h, cy + dy * (h - 5)], color="black", lw=0.5)
    draw_marker(ax, marker_id, cx, cy)
    ax.text(cx + 3, cy + h - 5.5, "↑ FORWARD, away from arm", fontsize=7, va="center", ha="left")
    side = "left" if left > 0 else "right"
    where = f"{fwd} mm forward" if fwd >= 0 else f"{-fwd} mm behind"
    ax.text(cx - h + 3, cy + h - 5.5, f"ID {marker_id}  {name}", fontsize=8, weight="bold", va="center")
    ax.text(cx + 3, cy - h + 5.5, f"{where}, {abs(left)} mm {side}", fontsize=6, va="center", ha="left")


def main():
    fig = plt.figure(figsize=(PAGE[0] / 25.4, PAGE[1] / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, PAGE[0]), ylim=(0, PAGE[1]))
    ax.axis("off")
    ax.text(PAGE[0] / 2, 263, "Talos ArUco markers: DICT_4X4_50, IDs 0 to 3, 50 mm", fontsize=12, weight="bold",
            ha="center")
    ax.text(PAGE[0] / 2, 256, "Print at 100% / Actual size. Do NOT use Fit to page.", fontsize=10, ha="center")
    for marker_id in MARKERS:
        draw_tile(ax, marker_id)
    x0, y = PAGE[0] / 2 - 50, 58
    ax.plot([x0, x0 + 100], [y, y], color="black", lw=0.8)
    for i in range(11):
        t = 4 if i % 5 == 0 else 2.5
        ax.plot([x0 + 10 * i] * 2, [y, y + t], color="black", lw=0.6)
    ax.text(PAGE[0] / 2, y - 6, "Check: this line must measure exactly 100 mm", fontsize=9, ha="center")
    notes = ["1. Cut on the dashed lines. Keep the white border: the camera needs it.",
             "2. Stick each one down flat, with its FORWARD arrow pointing the way the arm faces.",
             "3. Measure from the arm's pan axis (centre of the 4 base bolt holes) to the middle of each marker,",
             "    and write the real numbers down. The printed distances are only targets."]
    for i, line in enumerate(notes):
        ax.text(24, 42 - 6 * i, line, fontsize=9)
    out = Path(__file__).with_name("aruco_markers_letter.pdf")
    fig.savefig(out)
    print(out)


if __name__ == "__main__":
    main()
