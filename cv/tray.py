"""The box to drop blocks in: where it is, from clicking the 4 top corners of its opening in the picture.

An open lid that stands up is found from one more click, on the middle of its far edge. It turns about one side of the box,
so that edge is straight out from the middle of that side, and there's only one such place on the way the camera looks.

Kept in box.json, so it only has to be clicked again when the box has moved. Its height is measured by
ruler: the camera sees the rim, 48 mm up, further out than it really is, and this takes that off again.
"""

import json
from pathlib import Path

import numpy as np

from find_object import lifted, lower

HERE = Path(__file__).resolve().parent
BOX = HERE / "box.json"
HEIGHT = 48.0               # mm, by ruler. Inside it's 125 x 107
SMALLEST, LONGEST = 70.0, 250.0     # mm: a side of its opening
SQUARE = 12.0               # deg: how far off a right angle a corner may look
SAME = 0.2                  # opposite sides may differ by this much
WALL = 6.0                  # mm round the opening: the walls, and the clicks being a little off
SPARE = 6.0                 # mm above the rim that the arm and what it carries stay
SPREAD = 0.24, 0.2          # of its length and width: blocks go this far from the middle, towards each corner. A block that falls
                            # on another one bounces off at 0.3 m/s or more, sometimes out of the box (2026-12-26, in simulation)
BARS = 0.5                  # bars go only this much of that way, or their ends land on the rim
LID = 40.0, 1.5             # mm, times the box's own size that way: how long a lid can be
INWARDS = 25.0              # mm: how far it may lean over the box
EARS, THICK = 35.0, 10.0    # mm: how far its flaps stick out at both ends, and half of how thick it counts as


class NotABox(Exception):
    """The message says why, for the screen."""


class Tray:
    def __init__(self, corners, height=HEIGHT):
        """corners: of the opening, in order round it, mm as the camera places things."""
        self.corners, self.height = np.asarray(corners, float), height
        sides = np.roll(self.corners, -1, axis=0) - self.corners
        long = 0 if np.hypot(*sides[[0, 2]].T).sum() >= np.hypot(*sides[[1, 3]].T).sum() else 1
        way = sides[long] - sides[long + 2]
        self.centre, self.along = self.corners.mean(axis=0), float(np.arctan2(way[1], way[0]))
        self.size = np.array([np.hypot(*sides[[k, k + 2]].T).mean() for k in (long, 1 - long)])
        self.lid = None             # (which side it's on, how far out its far edge is and how high, mm)

    @classmethod
    def clicked(cls, seen, camera, height=HEIGHT):
        """From where the 4 corners were clicked, mm on the table plane, in any order."""
        p = lower(np.asarray(seen, float), height, camera)
        out = p - p.mean(axis=0)
        p = p[np.argsort(np.arctan2(out[:, 1], out[:, 0]))]
        sides = np.roll(p, -1, axis=0) - p
        long = np.hypot(*sides.T)
        square = [np.degrees(np.arccos(np.clip(a @ b / np.hypot(*a) / np.hypot(*b), -1, 1)))
                  for a, b in zip(sides, np.roll(sides, -1, axis=0)) if np.hypot(*a) > 1 and np.hypot(*b) > 1]
        if len(square) < 4 or long.min() < SMALLEST or long.max() > LONGEST or np.abs(np.array(square) - 90).max() > SQUARE \
                or any(abs(long[k] - long[k + 2]) > SAME * long[k] for k in (0, 1)):
            raise NotABox("Those 4 clicks don't make a box. Click the 4 top corners of its opening again.")
        return cls(p, height)

    @classmethod
    def load(cls, path=BOX):
        if not path or not Path(path).exists():
            return None
        kept = json.loads(Path(path).read_text())
        tray = cls(kept["corners_mm"], kept["height_mm"])
        tray.lid = tuple(kept["lid"]) if kept.get("lid") else None
        return tray

    def save(self, path=BOX):
        Path(path).write_text(json.dumps(dict(
            about="The box sort_blocks.py drops things in: the 4 top corners of its opening, as the camera places things",
            corners_mm=self.corners.round(1).tolist(), height_mm=self.height,
            lid=self.lid and [self.lid[0], *(round(float(v), 1) for v in self.lid[1:])]), indent=2) + "\n")

    def _side(self, k):
        """(middle of side k, straight out from it, how long it is)."""
        a, b = self.corners[k], self.corners[(k + 1) % 4]
        along = (b - a) / np.hypot(*(b - a))
        out = np.array([along[1], -along[0]])
        return (a + b) / 2, out * np.sign(((a + b) / 2 - self.centre) @ out), float(np.hypot(*(b - a)))

    def click_lid(self, seen, camera):
        """From a click on the middle of the lid's far edge, mm on the table plane."""
        camera, found = np.asarray(camera, float), []
        ray = np.array([*seen, 0.0]) - camera
        for k in range(4):
            middle, out, long = self._side(k)
            along = np.array([-out[1], out[0]])
            if abs(ray[:2] @ along) < 1e-6:
                continue
            at = camera + ray * ((middle - camera[:2]) @ along) / (ray[:2] @ along)
            far, deep = (at[:2] - middle) @ out, self._side((k + 1) % 4)[2]
            size = np.hypot(far, at[2] - self.height)
            if far > -INWARDS and at[2] > 0 and LID[0] < size < LID[1] * deep:
                found.append((abs(size - deep), k, float(far), float(at[2])))
        if not found:
            raise NotABox("That doesn't look like the lid. L, then click the middle of its far edge.")
        self.lid = min(found)[1:]

    @property
    def slab(self):
        """The lid as a thin box, for the arm to stay off: (its middle, half its sizes, (which way out is, how steep it is)). mm and
        rad, from the box's middle and turned along with it. The first size goes from the hinge out. None without a lid."""
        if self.lid is None:
            return None
        k, far, high = self.lid
        middle, out, long = self._side(k)
        way = np.array([np.cos(self.along), np.sin(self.along)])
        off, up = middle + out * far / 2 - self.centre, high - self.height
        at = off @ way, off @ (-way[1], way[0]), (self.height + high) / 2
        out = np.arctan2(out @ (-way[1], way[0]), out @ way)
        return at, (np.hypot(far, up) / 2 + THICK, long / 2 + EARS, THICK), (float(out), float(np.arctan2(up, far)))

    def lid_edge(self, camera):
        """The lid's outline as it's seen, on the table plane, mm."""
        k, far, high = self.lid
        middle, out, long = self._side(k)
        along = np.array([-out[1], out[0]]) * long / 2
        return np.vstack([lifted(np.array([middle - along, middle + along]), self.height, camera),
                          lifted(np.array([middle + along, middle - along]) + out * far, high, camera)])

    @property
    def solid(self):
        """(half length, half width, height) to keep the arm off, mm."""
        return *(self.size / 2 + WALL), self.height + SPARE

    def rim(self, camera):
        """Where the opening is seen, on the table plane, mm."""
        return lifted(self.corners, self.height, camera)

    def hides(self, camera):
        """Everything the box covers in the picture, on the table plane: no block is looked for there."""
        out = self.corners - self.centre
        wide = self.corners + out / np.hypot(*out.T)[:, None] * 1.5 * WALL
        return np.vstack([wide, lifted(wide, self.height, camera)])

    def inside(self, seen, camera):
        """Was this click in the box?"""
        way = np.array([np.cos(self.along), np.sin(self.along)])
        off = lower(np.asarray(seen, float), self.height, camera) - self.centre
        return abs(off @ way) < self.size[0] / 2 + WALL and abs(off @ (-way[1], way[0])) < self.size[1] / 2 + WALL

    def drops(self, kind):
        """Where in it blocks of this kind go, one after the other: towards the 4 corners, then the middle."""
        way = np.array([np.cos(self.along), np.sin(self.along)])
        out = self.size * SPREAD * (BARS if "bar" in kind else 1.0)
        a, b = way * out[0], np.array([-way[1], way[0]]) * out[1]
        return [self.centre + at for at in (a + b, -a - b, a - b, b - a, 0 * a)]
