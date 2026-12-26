"""Find the printed blocks (cv/blocks) on the table: which one, where its middle is, which way it's turned.

Their sizes are known, so each green patch is matched with what a cube, a bar and a cylinder would
look like from where the camera is: the block's base, plus its top pushed away from the camera
because it's 25 mm nearer. The place, turn and shape that overlap the patch best win.
"""

from dataclasses import dataclass

import cv2
import numpy as np

from find_object import GREEN, SCALE, camera_position, lifted, lower, straight_down

HEIGHT = 25.0                   # mm: all of them
ROUND = np.linspace(0, 2 * np.pi, 33)[:-1]
SHAPES = {                      # corners in mm from the middle, and how far it can turn before it looks the same
    "cube": (np.array([(12.5, 12.5), (-12.5, 12.5), (-12.5, -12.5), (12.5, -12.5)]), np.pi / 2),
    "bar": (np.array([(25, 12.5), (-25, 12.5), (-25, -12.5), (25, -12.5)]), np.pi),
    "cylinder": (12.5 * np.column_stack([np.cos(ROUND), np.sin(ROUND)]), 0.0),
}
PATCH = (400, 3000)             # mm2: anything smaller or bigger isn't one block
ALIKE = 0.85                    # overlap over total area. Less than this and it isn't a block


@dataclass
class Block:
    kind: str
    centre: np.ndarray          # mm in the arm's frame: x forward, y left
    along: float                # rad from forward towards left: a bar's length, or one side of a cube
    fit: float                  # how well it matches, 0 to 1
    outline: np.ndarray         # the green patch as seen, on the table plane, mm

    @property
    def grip(self):
        return self.centre

    @property
    def corners(self):
        return placed(SHAPES[self.kind][0], self.centre, self.along)


def placed(shape, centre, turn):
    c, s = np.cos(turn), np.sin(turn)
    return shape @ np.array([[c, s], [-s, c]]) + centre


def silhouette(shape, centre, turn, camera):
    """What the camera sees of a block, on the table plane, mm."""
    base = placed(shape, centre, turn)
    return cv2.convexHull(np.vstack([base, lifted(base, HEIGHT, camera)]).astype(np.float32))


def match(patch, area, kind, start, camera):
    """(overlap, centre, turn) of the best place for this shape."""
    shape, same = SHAPES[kind]

    def overlap(at):
        guess = silhouette(shape, at[:2], at[2], camera)
        both = cv2.intersectConvexConvex(patch, guess)[0]
        return both / (area + cv2.contourArea(guess) - both)

    at = max((np.array([*start, t]) for t in np.arange(0, same or 0.1, np.radians(10))), key=overlap)
    best, step = overlap(at), np.array([3.0, 3.0, np.radians(6) if same else 0.0])
    while step[0] > 0.05:
        moves = [at + step * way for way in np.vstack([np.eye(3), -np.eye(3)])]
        scores = [overlap(m) for m in moves]
        if max(scores) > best:
            best, at = max(scores), moves[int(np.argmax(scores))]
        else:
            step = step / 2
    return best, at[:2], float(at[2] % same) if same else 0.0


def find_blocks(picture, table):
    """Every green block in the pick area. `table` is from MarkerFinder.fit."""
    view, M = straight_down(picture, table)
    mask = cv2.inRange(cv2.cvtColor(view, cv2.COLOR_BGR2HSV), *(np.array(v, np.uint8) for v in GREEN))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    camera, blocks = camera_position(table, picture.shape), []
    for outline in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        if not PATCH[0] < cv2.contourArea(outline) / SCALE ** 2 < PATCH[1]:
            continue
        px = outline.reshape(-1, 2)
        if px.min() <= 0 or px[:, 0].max() >= mask.shape[1] - 1 or px[:, 1].max() >= mask.shape[0] - 1:
            continue            # cut off by the edge of the area
        seen = (np.column_stack([px, np.ones(len(px))]) @ np.linalg.inv(M).T)[:, :2]
        patch = cv2.convexHull(seen.astype(np.float32))
        m = cv2.moments(patch)
        start = lower(np.array([m["m10"], m["m01"]]) / m["m00"], HEIGHT / 2, camera)
        kind, (fit, centre, along) = max(((k, match(patch, cv2.contourArea(patch), k, start, camera)) for k in SHAPES),
                                         key=lambda found: found[1][0])
        if fit >= ALIKE:
            blocks.append(Block(kind, centre, along, fit, seen))
    return blocks
