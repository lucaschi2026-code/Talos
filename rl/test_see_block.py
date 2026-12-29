"""Check see_block.py: made-up pictures of a block being pushed, and the real ones in cv/grabs if they're there. No arm or phone.

    python rl/test_see_block.py
"""

import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "cv")]
from find_blocks import SHAPES, find_blocks, silhouette  # noqa: E402
from find_markers import MarkerFinder, Table  # noqa: E402
from find_object import camera_position  # noqa: E402
from reach import CantReach, Reach  # noqa: E402
from see_block import Follower, View, edges  # noqa: E402
from test_find_blocks_pictures import phone, picture_of  # noqa: E402

GRABS = HERE.parent / "cv" / "grabs"
RUNS = {"2026-12-28_19-26-01": range(2, 19), "2026-12-27_21-17-34": range(2, 72, 3), "2026-12-27_20-49-11": range(2, 80, 4)}
WRONG = 6.0, np.radians(15)     # mm, rad: further off than this is wrong
fails = []


def check(ok, what):
    print(("  ok   " if ok else "  FAIL ") + what)
    if not ok:
        fails.append(what)


def off(at, true, kind):
    same = SHAPES[kind][1]
    return float(np.hypot(*(at[:2] - true[:2]))), float(abs((at[2] - true[2] + same / 2) % same - same / 2))


cv2.setNumThreads(1)
rng, eye = np.random.default_rng(1), Follower()

camera, view = np.array([169.0, -241, 533]), View.__new__(View)
view.zero = np.array([100.0, 350.0])
ones, worst = view.sums(np.ones((800, 800), np.float32)), 0
for kind in ("cube", "bar"):
    at = np.column_stack([rng.uniform(150, 300, 50), rng.uniform(-200, 50, 50), rng.uniform(-3, 3, 50)])
    want = [cv2.contourArea(silhouette(kind, a[:2], a[2], camera)) for a in at]
    worst = max(worst, np.abs(view.inside(ones, edges(kind, at, camera), 24) - want).max())
check(worst < 1, f"its outlines are as big as find_blocks' (at most {worst:.2f} mm2 off)")

# A block pushed along a curve, with the arm right behind it, really a few mm from where the joints say
P = phone(1440)
table, reach, took = Table(P[:, [0, 1, 3]], {}, 0), Reach(thing="cube", box=(20, 20, 28)), []
for kind, colour, start, way, bend in (("cube", "green", (200, -100, 0.3), 80, -4), ("bar", "orange", (190, 20, 1.2), -70, 5),
                                       ("cube", "orange", (270, -60, 1.0), 200, 3), ("bar", "green", (210, -120, 0.0), 30, 6)):
    true, last, errors, shares, blind, missed = np.array(start, float), np.array(start, float), [], [], 0, 0
    slip = rng.uniform(-5, 5, 2)
    for i in range(14):
        a = np.radians(way + bend * i)
        ahead = np.array([np.cos(a), np.sin(a)])
        true += (*(ahead * 7), np.radians(bend))
        picture = picture_of(P, [(kind, true[:2], np.degrees(true[2]), colour)])
        cam = camera_position(table, picture.shape)
        tip = true[:2] - ahead * (24 if kind == "cube" else 34)
        try:
            joints = reach.at(tip, 7 + float(eye.arm.up(tip) if eye.arm.up else 0), np.arctan2(tip[1], tip[0]) + reach.open0)
        except CantReach:
            continue
        for part in eye.arm.outlines(joints, cam):
            cv2.fillConvexPoly(picture, table.pixel(part.reshape(-1, 2) + slip).round().astype(np.int32), (32, 34, 36))
        t0 = time.perf_counter()
        seen = eye.follow(picture, table, cam, kind, colour, last, joints, far=16 * (1 + missed))
        took.append(time.perf_counter() - t0)
        if seen is None:
            blind, missed = blind + 1, missed + 1
            continue
        last, missed = seen.at, 0
        errors.append(off(seen.at, true, kind))
        shares.append(seen.share)
    mm, turn = np.array(errors).T
    check(mm.max() < 3 and turn.max() < np.radians(10) and len(errors) >= 5,
          f"a pushed {colour} {kind}: {mm.max():.1f} mm and {np.degrees(turn.max()):.0f} deg off at most, {min(shares):.0%} to {max(shares):.0%} "
          f"visible, {blind} times None")
    check(abs(last[2] - true[2]) < np.pi / 4 or missed, "  and its turn didn't jump")
empty = picture_of(P, [])
check(eye.follow(empty, table, cam, "cube", "green", (200, 0, 0), None) is None, "None on an empty table")
check(eye.first(picture_of(P, [("bar", (200, 0), 30)]), table, cam, "bar", "green") is not None
      and eye.first(empty, table, cam, "bar", "green") is None, "it finds the first place by itself, if there is one")
jumped, wrong = 0, 0
for i in range(40):             # moved further than it looks: None, or the right place, but nothing in between
    true, a = np.array([220.0, -60, rng.uniform(0, 1.5)]), rng.uniform(0, 6.28)
    picture = picture_of(P, [("cube", true[:2], np.degrees(true[2]))]) if i % 8 == 0 else picture
    true = true if i % 8 == 0 else kept
    kept, last = true, true + (*(rng.uniform(20, 45) * np.array([np.cos(a), np.sin(a)])), 0)
    seen = eye.follow(picture, table, cam, "cube", "green", last, None)
    jumped += seen is None
    wrong += seen is not None and off(seen.at, true, "cube")[0] > WRONG[0]
check(not wrong, f"moved 20 to 45 mm between two pictures: {jumped} of 40 times None, {wrong} wrong")
check(np.median(took) < 0.03, f"{np.median(took) * 1000:.0f} ms a picture")

# Real ones: the arm comes down over blocks that still lie where they were in the first picture
if not all((GRABS / run / "joints.jsonl").exists() for run in RUNS):
    print("  (no real pictures here, so not checked with those)")
else:
    finder, errors = MarkerFinder(), []
    for run, which in RUNS.items():
        rows = {r["picture"]: r for r in map(json.loads, open(GRABS / run / "joints.jsonl")) if "picture" in r}
        first = cv2.imread(str(GRABS / run / "00001.jpg"))
        table = finder.fit(finder.detect(first))
        cam = camera_position(table, first.shape)
        blocks = [b for b in find_blocks(first, table, ("green", "orange")) if b.kind in ("cube", "bar")]
        for i in which:
            picture = cv2.imread(str(GRABS / run / f"{i:05d}.jpg"))
            if run != "2026-12-28_19-26-01":        # what it has grabbed isn't there any more. In that one it stops halfway
                blocks = [b for b in blocks if b.name not in rows[i]["doing"]]
            for b in blocks:
                true = np.array([*b.centre, b.along])
                seen = eye.follow(picture, table, cam, b.kind, b.colour, true + rng.uniform(-1, 1, 3) * (6, 6, 0.3), rows[i]["angles"])
                if seen is not None:
                    errors.append((*off(seen.at, true, b.kind), seen.share))
    mm, turn, share = np.array(errors).T
    bad = (mm > WRONG[0]) | (turn > WRONG[1])
    check(bad.mean() < 0.02 and np.median(mm) < 1.5,
          f"{len(mm)} times in real pictures: {np.median(mm):.1f} mm and {np.degrees(np.median(turn)):.1f} deg off typically, "
          f"{mm.max():.1f} mm at most, {bad.sum()} wrong; down to {share.min():.0%} visible")
print("\nAll good." if not fails else f"\n{len(fails)} FAILED")
sys.exit(bool(fails))
