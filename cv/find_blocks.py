"""Find the printed blocks (cv/blocks) on the table: which one, where its middle is, which way it's turned.

Their sizes are known, so each green or orange patch is matched with what a cube, a bar and a cylinder would
look like from where the camera is: the block's base, plus its top pushed away from the camera
because it's nearer. The place, turn and shape that overlap the patch best win. A cylinder may also lie on its
round side, and a bar may stand on its end.
"""

from dataclasses import dataclass

import cv2
import numpy as np

from find_object import SCALE, camera_position, lifted, lower, straight_down

HEIGHT = 25.0                   # mm: all of them, but for a standing bar
COLOURS = {                     # hue, saturation, value. The table's hue is 11 to 33 and its saturation stays under 110
    "green": ((42, 70, 50), (85, 255, 255)),    # paler than the creeper's: glare washes out the side towards the camera
    "orange": ((2, 130, 70), (22, 255, 255)),
}
ROUND = np.linspace(0, 2 * np.pi, 33)[:-1]
SQUARE = np.array([(12.5, 12.5), (-12.5, 12.5), (-12.5, -12.5), (12.5, -12.5)])
CIRCLE = 12.5 * np.column_stack([np.cos(ROUND), np.sin(ROUND)])
SHAPES = {                      # corners in mm from the middle, and how far it can turn before it looks the same
    "cube": (SQUARE, np.pi / 2),
    "bar": (SQUARE * (2, 1), np.pi),
    "cylinder": (CIRCLE, 0.0),
    "lying cylinder": (SQUARE, np.pi),          # turned by which way its flat ends face
    "standing bar": (SQUARE, np.pi / 2),
}
TALL = {"standing bar": 50.0}   # mm, for the ones that aren't HEIGHT


def solid(kind):
    """Its outermost points: mm from the middle of its base, and up."""
    if kind == "lying cylinder":
        return np.vstack([np.column_stack([np.full(len(CIRCLE), x), CIRCLE[:, 0], CIRCLE[:, 1] + 12.5]) for x in (-12.5, 12.5)])
    flat = SHAPES[kind][0]
    return np.vstack([np.column_stack([flat, np.full(len(flat), z)]) for z in (0.0, TALL.get(kind, HEIGHT))])


SOLIDS = {kind: solid(kind) for kind in SHAPES}
PATCH = (400, 3000)             # mm2: anything smaller or bigger isn't one block
TIE = 0.026                     # a cube has to fit this much better than a lying cylinder. Seen from some sides they look the same. A cube
                                # taken for a lying cylinder is grabbed just as well, but the other way round the jaw may close on
                                # its round side. In made-up pictures a cylinder won by up to 0.017 as a cube, and cubes win by 0.036
ALIKE = 0.85                    # overlap over total area. Less than this and it isn't a block


@dataclass
class Block:
    kind: str
    centre: np.ndarray          # mm in the arm's frame: x forward, y left
    along: float                # rad from forward towards left: a bar's length, or one side of a cube
    fit: float                  # how well it matches, 0 to 1
    outline: np.ndarray         # the patch as seen, on the table plane, mm
    colour: str = "green"

    @property
    def name(self):
        *how, shape = self.kind.split()         # "lying orange cylinder"
        return " ".join([*how, self.colour, shape])

    @property
    def height(self):
        return TALL.get(self.kind, HEIGHT)

    @property
    def grip(self):
        return self.centre

    @property
    def corners(self):
        return placed(SHAPES[self.kind][0], self.centre, self.along)


def placed(shape, centre, turn):
    c, s = np.cos(turn), np.sin(turn)
    return shape @ np.array([[c, s], [-s, c]]) + centre


def silhouette(kind, centre, turn, camera):
    """What the camera sees of a block, on the table plane, mm."""
    points = SOLIDS[kind]
    flat, up = placed(points[:, :2], centre, turn), points[:, 2:]
    return cv2.convexHull((flat + (flat - camera[:2]) * up / (camera[2] - up)).astype(np.float32))


def match(patch, area, kind, start, camera):
    """(overlap, centre, turn) of the best place for this shape."""
    same = SHAPES[kind][1]

    def overlap(at):
        guess = silhouette(kind, at[:2], at[2], camera)
        both = cv2.intersectConvexConvex(patch, guess)[0]
        return both / (area + cv2.contourArea(guess) - both)

    at = max((np.array([*start, t]) for t in np.arange(0, same or 0.1, np.radians(10))), key=overlap)
    best, step = overlap(at), np.array([3.0, 3.0, np.radians(6) if same else 0.0])
    ways = [way for way in np.vstack([np.eye(3), -np.eye(3)]) if same or not way[2]]        # turning a round one does nothing
    while step[0] > 0.05:
        moves = [at + step * way for way in ways]
        scores = [overlap(m) for m in moves]
        if max(scores) > best:
            best, at = max(scores), moves[int(np.argmax(scores))]
        else:
            step = step / 2
    return best, at[:2], float(at[2] % same) if same else 0.0


def find_blocks(picture, table, colours=("green",), skip=None, unclear=None):
    """Every block of these colours in the pick area. `table` is from MarkerFinder.fit.

    skip: corners of a place not to look, mm on the table plane, like the box. unclear: a list that gets the colour of
    every patch that's big enough for a block but doesn't look like one, such as two blocks touching.
    """
    view, M = straight_down(picture, table)
    hsv, camera, blocks = cv2.cvtColor(view, cv2.COLOR_BGR2HSV), camera_position(table, picture.shape), []
    if skip is not None:
        px = np.column_stack([skip, np.ones(len(skip))]) @ M.T
        cv2.fillConvexPoly(hsv, cv2.convexHull(px[:, :2].round().astype(np.int32)), (0, 0, 0))
    for colour in colours:
        blocks += _of_one_colour(hsv, M, camera, colour, unclear if unclear is not None else [])
    return blocks


def _of_one_colour(hsv, M, camera, colour, unclear):
    mask, blocks = cv2.inRange(hsv, *(np.array(v, np.uint8) for v in COLOURS[colour])), []
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    for outline in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        size = cv2.contourArea(outline) / SCALE ** 2
        if not PATCH[0] < size < PATCH[1]:
            if PATCH[1] <= size < 4 * PATCH[1]:
                unclear.append(colour)
            continue
        px = outline.reshape(-1, 2)
        if px.min() <= 0 or px[:, 0].max() >= mask.shape[1] - 1 or px[:, 1].max() >= mask.shape[0] - 1:
            continue            # cut off by the edge of the area
        seen = (np.column_stack([px, np.ones(len(px))]) @ np.linalg.inv(M).T)[:, :2]
        patch = cv2.convexHull(seen.astype(np.float32))
        m = cv2.moments(patch)
        start = lower(np.array([m["m10"], m["m01"]]) / m["m00"], HEIGHT / 2, camera)
        fits = {k: match(patch, cv2.contourArea(patch), k, start, camera) for k in SHAPES}
        kind = max(fits, key=lambda k: fits[k][0])
        if kind == "cube" and fits["lying cylinder"][0] > fits[kind][0] - TIE:
            kind = "lying cylinder"
        fit, centre, along = fits[kind]
        if fit >= ALIKE:
            blocks.append(Block(kind, centre, along, fit, seen, colour))
        else:
            unclear.append(colour)
    return blocks
