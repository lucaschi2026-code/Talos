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
from find_blocks import COLOURS, SHAPES, find_blocks  # noqa: E402
from find_markers import MarkerFinder, Table  # noqa: E402
from test_find_blocks_pictures import phone, picture_of  # noqa: E402

fails = []


def check(ok, what):
    print(("  ok   " if ok else "  FAIL ") + what)
    if not ok:
        fails.append(what)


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
    # With the lens 10 % off, a lying cylinder may look like a cube once
    check(right >= n - (f != 1440), f"{lens}: the right block every time ({right} of {n})")
    check(max(off) < 2.5 and max(turned) < 4,
          f"{lens}: its middle within {max(off):.1f} mm, its turn within {max(turned):.1f} deg")

P = phone(1440)
table, wrong = Table(P[:, [0, 1, 3]], {}, 0), []
spots = [(kind, (x, y), turn) for kind in ("cube", "lying cylinder") for x in (150, 190, 226) for y in (-183, -140, -60) for turn in (0, 20, 45, 80, 100, 110)]
for kind, at, turn in spots:
    found = [b.kind for b in find_blocks(picture_of(P, [(kind, at, turn)]), table)]
    if found != [kind]:
        wrong.append((kind, at, turn, found))
check(not wrong, f"cubes and lying cylinders told apart almost straight below the camera ({len(spots) - len(wrong)} of {len(spots)}) {wrong[:3] or ''}")
check(find_blocks(picture_of(P, []), table) == [], "nothing on an empty table")
picture = picture_of(P, [("cube", (200, 90), 20), ("bar", (150, 0), 60), ("cylinder", (230, -60), 0)])
start = time.perf_counter()
found = find_blocks(picture, table)
took = time.perf_counter() - start
check(sorted(b.kind for b in found) == ["bar", "cube", "cylinder"], "all three at once")
check(took < 0.25, f"in {took * 1000:.0f} ms")

# All six at once, and the box
six = [("cube", (200, 100), 20), ("bar", (150, 30), 60), ("cylinder", (240, 40), 0),
       ("cube", (170, -40), 70, "orange"), ("bar", (235, -90), 110, "orange"), ("cylinder", (180, -100), 0, "orange")]
picture, start = picture_of(P, six), time.perf_counter()
found = find_blocks(picture, table, COLOURS)
took = time.perf_counter() - start
want = {f"{c[0] if c else 'green'} {kind}": np.array(at) for kind, at, _, *c in six}
check(sorted(b.name for b in found) == sorted(want) and all(np.hypot(*(b.centre - want[b.name])) < 2 for b in found),
      f"six blocks in two colours, all right, in {took * 1000:.0f} ms")
check(all(b.colour == "green" for b in find_blocks(picture, table)), "asked for green, it leaves the orange ones out")
around = np.array([(120, -170), (260, -170), (260, -70), (120, -70)])
check(sorted(b.name for b in find_blocks(picture, table, COLOURS, skip=around)) ==
      ["green bar", "green cube", "green cylinder", "orange cube"], "nothing is looked for inside the box")
odd = []
close = find_blocks(picture_of(P, [("cube", (200, 0), 0), ("cube", (200, 26), 0)]), table, COLOURS, unclear=odd)
check(len(close) == 1 and close[0].kind == "bar" or odd == ["green"], f"two cubes touching: {[b.name for b in close]}, unclear {odd}")
odd = []
find_blocks(picture_of(P, [("bar", (200, 0), 0), ("bar", (200, 27), 0)]), table, COLOURS, unclear=odd)
check(odd == ["green"], "two bars touching: it says it can't make them out")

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
