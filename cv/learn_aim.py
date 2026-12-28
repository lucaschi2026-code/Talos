"""Learns how far short the arm lands, from the pictures of its own grabs. No arm or phone needed, and it takes a few seconds:
    python cv/learn_aim.py

At each grab it draws the gripper where the joints say it is, and slides that over the picture until it fits the real one.
How far it had to slide is how far off the arm was. That depends on the reach: up close it can be 15 mm short, far out 2.
It's also a few mm off to the side, depending on which way the arm
points: to its left when it points right, and the other way round. Both go to short.json, and pick.py and sort_blocks.py add them to where they aim. Run it again after a few grabs when
something on the arm has changed, or when it takes blocks by their edge.
"""

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime
from pathlib import Path

import cv2
import mujoco
import numpy as np

from find_markers import MarkerFinder
from find_object import camera_position
from pick import SHORT
from reach import JAW, Reach
from table import measured
from touch_markers import Fingertip

HERE = Path(__file__).resolve().parent
GRABS = 30                      # how many of the last grabs it goes by
FEWEST = 8                      # with fewer than this it would be guessing
HELD, STILL, LOW = np.radians([14, 26]), np.radians(0.4), 45.0  # rad, rad, mm: the jaw's angle with something in it, how little it
                                # moves then, and how low the fingertips are: before it's lifted
BLACK = 75                      # brightness, 0 to 255: the gripper is darker than this
BY, UP = (130, 170), 280        # px: how much of the picture round the fingertips it looks at
MOST = 24                       # mm: further off than this can't be right
FITS = 0.4                      # how much darker it must be inside the drawn shape than just outside it, 0 to 1
WIDE = 15.0                     # mm of reach: how much the curve is smoothed
EVERY = 20.0                    # mm of reach between its points


class Gripper:
    """The gripper's shape, drawn as the camera sees it."""

    def __init__(self):
        self.tip = Fingertip()
        m = self.tip.m
        self.parts = [g for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
                      and m.body(m.geom_bodyid[g]).name in ("gripper_link", "moving_jaw")]

    def triangles(self, angles):
        m, d = self.tip.m, self.tip.d
        d.qpos[:] = 0
        d.qpos[self.tip.adr] = angles
        mujoco.mj_kinematics(m, d)
        for g in self.parts:
            k = m.geom_dataid[g]
            points = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]]
            faces = m.mesh_face[m.mesh_faceadr[k]:m.mesh_faceadr[k] + m.mesh_facenum[k]]
            yield ((points @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]) * 1000)[faces]

    def draw(self, triangles, shift, up, table, camera, corner, size):
        """shift: mm on the table. up: how high the joints say the table is there, mm. corner: the picture part's, px."""
        shape = np.zeros(size, np.uint8)
        for t in triangles:
            at = t.reshape(-1, 3) + (*shift, -up)
            on_table = camera[:2] + (at[:, :2] - camera[:2]) * (camera[2] / (camera[2] - at[:, 2]))[:, None]
            for px in (table.pixel(on_table) - corner).round().astype(np.int32).reshape(-1, 3, 2):
                cv2.fillConvexPoly(shape, px, 1)
        return shape


def slide(gripper, triangles, picture, tip, up, table, camera):
    """(how far the gripper really is from where the joints say, mm; how well it fits there)."""
    middle = table.pixel(np.array([tip]))[0]
    corner = np.maximum((middle - BY).astype(int), 0)
    part = picture[corner[1]:corner[1] + UP, corner[0]:corner[0] + 2 * BY[0]]
    dark = (cv2.cvtColor(part, cv2.COLOR_BGR2HSV)[..., 2] < BLACK).astype(np.float32)
    per_mm = np.column_stack([table.pixel(np.array([tip + e]))[0] - middle for e in np.eye(2)]) * 1.1     # it's nearer than the table
    room = int(np.ceil(np.abs(per_mm).sum(axis=1).max() * MOST))
    dark = cv2.copyMakeBorder(dark, room, room, room, room, cv2.BORDER_CONSTANT, value=float(dark.mean()))
    steps = np.array([(a, b) for a in range(-MOST, MOST + 1) for b in range(-MOST, MOST + 1)], float)
    shift, fits = np.zeros(2), 0.0
    for _ in range(3):              # its shape changes a little as it slides, so draw it again there
        shape = gripper.draw(triangles, shift, up, table, camera, corner, part.shape[:2])
        rows = np.nonzero(shape.any(axis=1))[0]
        if not len(rows):
            return shift, 0.0
        rim = cv2.dilate(shape, np.ones((13, 13), np.uint8)) - shape
        rim[:int(rows[0] + 0.35 * np.ptp(rows))] = 0            # the arm is above it there, and that's black too
        inside, outside = (cv2.matchTemplate(dark, s.astype(np.float32), cv2.TM_CCORR) / max(1, s.sum()) for s in (shape, rim))
        score = cv2.GaussianBlur(inside - outside, (3, 3), 0)
        tried = steps[np.abs(shift + steps).max(axis=1) <= MOST]
        px = (tried @ per_mm.T).round().astype(int) + room
        ok = ((px >= 0) & (px < score.shape[::-1])).all(axis=1)
        found = score[px[ok, 1], px[ok, 0]]
        shift, fits = shift + tried[ok][found.argmax()], float(found.max())
    return shift, fits


def grabs(folder):
    """Each grab in a recording: (when, how far out the camera sees it, how much further out the arm has to go, which way it is
    from the arm, how much further to its left the arm has to go). mm and deg, left is more."""
    cv2.setNumThreads(1)
    rows = [json.loads(line) for line in open(folder / "joints.jsonl")]
    rows, out, last = [r for r in rows if "picture" in r], [], -99
    if not rows:
        return out
    finder, reach, gripper, up = MarkerFinder(), Reach(), Gripper(), measured()
    first = cv2.imread(str(folder / f"{rows[0]['picture']:05d}.jpg"))
    table = finder.fit(finder.detect(first)) if first is not None else None
    if table is None:
        return out
    camera = np.asarray(camera_position(table, first.shape), float)
    for i, row in enumerate(rows):
        if i < 2 or i - last <= 25 or not row["doing"].startswith(("Grabbing", "Carrying")):
            continue
        angles, jaw = np.array(row["angles"]), [r["angles"][JAW] for r in rows[i - 2:i + 1]]
        tip = reach.tip(angles)[0]
        if not HELD[0] < jaw[-1] < HELD[1] or np.ptp(jaw) > STILL or tip[2] > LOW:
            continue
        last, picture = i, cv2.imread(str(folder / f"{row['picture']:05d}.jpg"))
        shift, fits = slide(gripper, list(gripper.triangles(angles)), picture, tip[:2], up(tip[:2]), table, camera)
        if fits > FITS and np.abs(shift).max() < MOST:
            really = tip[:2] + shift
            seen, way = float(np.hypot(*really)), np.arctan2(really[1], really[0])
            out.append((folder.name, seen, float(np.hypot(*tip[:2]) - seen), float(np.degrees(way)),
                        float(np.sin(np.arctan2(tip[1], tip[0]) - way) * seen)))
    return out


def curve(seen, short):
    """The misses smoothed, every EVERY mm of reach as far as there were grabs."""
    seen, short = np.asarray(seen), np.asarray(short)
    at = np.arange(np.round(seen.min() / EVERY), np.round(seen.max() / EVERY) + 1) * EVERY
    out = []
    for r in at:
        w = np.sqrt(np.exp(-(seen - r) ** 2 / (2 * WIDE ** 2)) + 1e-3)
        out.append(float(np.linalg.lstsq(np.column_stack([w, w * (seen - r)]), w * short, rcond=None)[0][0]))
    return at, np.array(out)


def sideways(ways, aside):
    """A straight line through the misses to the side: its two ends, ([which way, deg], [mm])."""
    slope, at0 = np.polyfit(ways, aside, 1)
    ends = np.array([min(ways), max(ways)])
    return ends, at0 + slope * ends


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--grabs", type=int, default=GRABS, help="how many of the last grabs to go by")
    ap.add_argument("--look", action="store_true", help="only show what it finds, and keep the curve there is")
    args = ap.parse_args()
    folders = sorted((f.parent for f in (HERE / "grabs").glob("*/joints.jsonl")), reverse=True)[:args.grabs]
    with ProcessPoolExecutor(8) as pool:
        found = [g for many in pool.map(grabs, folders) for g in many][:args.grabs]
    if len(found) < FEWEST:
        raise SystemExit(f"Only {len(found)} grabs to go by. Do a few more first, close by and far out: {FEWEST} at least.")
    _, seen, short, ways, aside = zip(*found)
    at, out = curve(seen, short)
    off = np.array(short) - np.interp(seen, at, out)
    print(f"{len(found)} grabs, {min(seen):.0f} to {max(seen):.0f} mm out, from {found[-1][0]} on:")
    for r, s in zip(at, out):
        print(f"  {r:.0f} mm out: {s:4.1f} mm short")
    print(f"The grabs are {np.abs(off).mean():.1f} mm from that on average, {np.abs(off).max():.1f} at most.")
    ends, by = sideways(ways, aside)
    left = np.array(aside) - np.interp(ways, ends, by)
    print(f"To the side: {by[0]:+.1f} mm at {ends[0]:.0f} deg to {by[1]:+.1f} mm at {ends[1]:.0f} deg, left is +. "
          f"That's {np.abs(aside).mean():.1f} mm off on average without it, and {np.abs(left).mean():.1f} with it.")
    if args.look:
        return
    SHORT.write_text(json.dumps(dict(
        about="learn_aim.py: how far short the arm lands where the camera sees a block seen_mm out, and how much further to its "
              "left it has to go by which way that is (deg, mm), from the pictures of its grabs",
        time=datetime.now().isoformat(timespec="seconds"), grabs=len(found),
        seen_mm=[round(float(v)) for v in at], short_mm=[round(float(v), 1) for v in out],
        aside=[[round(float(v), 1) for v in ends], [round(float(v), 1) for v in by]]), indent=2) + "\n")
    print(f"Saved in {SHORT.name}.")


if __name__ == "__main__":
    main()
