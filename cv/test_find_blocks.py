"""Check the block finder with made-up pictures. No phone, arm or window.

    control\\run.bat ..\\cv\\test_find_blocks.py
"""

import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from find_blocks import HEIGHT, SHAPES, find_blocks, placed  # noqa: E402
from find_markers import MarkerFinder, Table  # noqa: E402

fails = []


def check(ok, what):
    print(("  ok   " if ok else "  FAIL ") + what)
    if not ok:
        fails.append(what)


def phone(f):
    """3x4 matrix from arm mm to pixels: 560 mm up and off to the right, held upright, as on the real table."""
    eye, look = np.array([190, -233, 562.0]), np.array([190, -20, 0.0])
    fwd = (look - eye) / np.linalg.norm(look - eye)
    right = np.cross(fwd, [0, 0, 1])
    right /= np.linalg.norm(right)
    R = np.array([right, np.cross(fwd, right), fwd])
    return np.array([[f, 0, 540], [0, f, 960], [0, 0, 1]]) @ np.column_stack([R, -R @ eye])


def picture_of(P, things):
    """A grey table with blocks on it: a lit top and darker sides."""
    img = np.full((1920, 1080, 3), (170, 185, 188), np.uint8)
    for kind, at, turn in things:
        flat = placed(SHAPES[kind][0], np.array(at, float), np.radians(turn))
        base, top = (np.column_stack([flat, np.full(len(flat), z), np.ones(len(flat))]) @ P.T for z in (0, HEIGHT))
        base, top = (q[:, :2] / q[:, 2:] for q in (base, top))
        cv2.fillConvexPoly(img, cv2.convexHull(np.vstack([base, top]).round().astype(np.int32)), (30, 130, 60))
        cv2.fillConvexPoly(img, top.round().astype(np.int32), (40, 210, 95))
    img = cv2.GaussianBlur(img, (0, 0), 1.0).astype(float) + np.random.default_rng(3).normal(0, 4, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


for f, lens in ((1440, "the lens as assumed"), (1290, "a lens 10 % wider"), (1580, "a lens 10 % longer")):
    P = phone(f)
    table, off, turned, right, n = Table(P[:, [0, 1, 3]], {}, 0), [], [], 0, 0
    for kind, (_, same) in SHAPES.items():
        for at in ((180, 0), (210, 60), (220, -90), (150, 110)):
            for turn in (0, 25, 70, 130) if same else (0,):
                found, n = find_blocks(picture_of(P, [(kind, at, turn)]), table), n + 1
                if len(found) != 1 or found[0].kind != kind:
                    continue
                right += 1
                off.append(np.hypot(*(found[0].centre - at)))
                if same:
                    d = (found[0].along - np.radians(turn) + same / 2) % same - same / 2
                    turned.append(abs(np.degrees(d)))
    check(right == n, f"{lens}: the right block every time ({right} of {n})")
    check(max(off) < 2 and max(turned) < 4,
          f"{lens}: its middle within {max(off):.1f} mm, its turn within {max(turned):.1f} deg")

P = phone(1440)
table = Table(P[:, [0, 1, 3]], {}, 0)
check(find_blocks(picture_of(P, []), table) == [], "nothing on an empty table")
picture = picture_of(P, [("cube", (200, 90), 20), ("bar", (150, 0), 60), ("cylinder", (230, -60), 0)])
start = time.perf_counter()
found = find_blocks(picture, table)
took = time.perf_counter() - start
check(sorted(b.kind for b in found) == ["bar", "cube", "cylinder"], "all three at once")
check(took < 0.25, f"in {took * 1000:.0f} ms")

real = sorted((HERE / "pictures").glob("*.png"))        # the creeper on the real table, only on the laptop
finder, seen = MarkerFinder(), []
for path in real:
    img = cv2.imread(str(path))
    table = finder.fit(finder.detect(img))
    seen += find_blocks(img, table) if table else []
if real:
    check(not seen, f"the creeper isn't taken for a block in {len(real)} real pictures")

print(f"\n{len(fails)} FAILED" if fails else "\nAll good.")
sys.exit(1 if fails else 0)
