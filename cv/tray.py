"""The box to drop blocks in: where it is, from clicking the 4 top corners of its opening in the picture.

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
        return cls(kept["corners_mm"], kept["height_mm"])

    def save(self, path=BOX):
        Path(path).write_text(json.dumps(dict(
            about="The box sort_blocks.py drops things in: the 4 top corners of its opening, as the camera places things",
            corners_mm=self.corners.round(1).tolist(), height_mm=self.height), indent=2) + "\n")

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
