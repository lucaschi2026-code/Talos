"""Follows one block while the arm pushes it, also with part of it behind the gripper. cv/find_blocks.py needs to see all of it.

    eye = Follower()
    seen = eye.first(picture, table, camera, "cube", "green")                       # nothing known yet: from find_blocks
    seen = eye.follow(picture, table, camera, "cube", "green", seen.at, angles)     # and then for every picture

Each pixel round the last place is the block's colour, table, or unknown: black, or where the joints say the arm is. The
block's outline goes where it covers the most colour and the least table, not too far from the last place. What's unknown doesn't
count, so there may be several places that fit about as well: how far those are apart is how unsure it is.
"""

import sys
from dataclasses import dataclass
from pathlib import Path

import cv2
import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "cv"))
from find_blocks import COLOURS, HEIGHT, SHAPES, find_blocks, silhouette  # noqa: E402
from table import NotMeasured, measured  # noqa: E402
from touch_markers import Fingertip  # noqa: E402

SCALE = 2.0                     # pixels per mm of the straight-down view, about what the phone sees
FAR = 16.0                      # mm: how far it may have moved since the last place
STEP, TURN = 4.0, np.radians(10)        # mm, rad: how fine it looks at first
MOVES = (8.0, np.radians(15))   # mm, rad: how far it usually moves between two pictures. Decides only when the picture doesn't
BLACK = 75                      # brightness, 0 to 255: the arm is darker than this
PALE, WHITE = 100, 1.3          # the table's saturation stays under that, and its brightness under this many times what's usual
                                # round there. The arm's cables are red and white
GROW = 4.0                      # mm: how far round the drawn arm the arm may still be
MAYBE = 0.5                     # how much a pixel counts that looks like table but is where the arm should be, 0 to 1
DOUBT = 12.0                    # mm2: a place that covers this much less colour is e times less likely
LEAST = 0.2                     # share of the block that has to be visible, or it's None
UNSURE = 3.0                    # mm: more than this and it's None as well
ALIKE = 0.9                     # share of what it can see in the block's outline and just round it that must be right: colour inside,
                                # none outside. Less than this and it isn't there
ROUND = 1.0, 4.0                # mm: where "just round it" starts and ends
ARM = ("forearm_link", "wrist_link", "gripper_link", "moving_jaw")


@dataclass
class Seen:
    at: np.ndarray              # x, y in mm in the arm's frame, turn in rad. The turn goes on past 90 deg, it never jumps
    share: float                # how much of it was visible, 0 to 1
    unsure: float               # mm: how far off it may be, typical
    unsure_turn: float          # rad


class Arm:
    """Where the camera sees the arm, from the joint angles: each part as the outline round its corners."""

    def __init__(self):
        tip = Fingertip()
        self.m, self.d, self.adr, self.parts = tip.m, tip.d, tip.adr, []
        ways = np.random.default_rng(0).normal(size=(100, 3))
        for g in range(self.m.ngeom):
            if self.m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and self.m.body(self.m.geom_bodyid[g]).name in ARM:
                k = self.m.geom_dataid[g]
                p = self.m.mesh_vert[self.m.mesh_vertadr[k]:self.m.mesh_vertadr[k] + self.m.mesh_vertnum[k]]
                self.parts.append((g, p[np.unique((p @ ways.T).argmax(axis=0))].astype(float)))
        try:
            self.up = measured()
        except NotMeasured:
            self.up = None

    def outlines(self, angles, camera):
        """One for each part, on the table plane, mm."""
        self.d.qpos[:] = 0
        self.d.qpos[self.adr] = angles
        mujoco.mj_kinematics(self.m, self.d)
        up = float(self.up(self.d.site("tip").xpos[:2] * 1000)) if self.up else 0.0
        for g, p in self.parts:
            at = (p @ self.d.geom_xmat[g].reshape(3, 3).T + self.d.geom_xpos[g]) * 1000 - (0, 0, up)
            at = at[at[:, 2] < camera[2] - 50]
            if len(at) > 2:
                yield cv2.convexHull((camera[:2] + (at[:, :2] - camera[:2]) * (camera[2] / (camera[2] - at[:, 2]))[:, None]).astype(np.float32))


def edges(kind, at, camera):
    """The outline the camera sees of a cube or bar, for many places (n x 3) at once: where its 12 edges start and end on the table
    plane, and whether each is part of the outline (1, or -1 the other way round) or not (0)."""
    flat = SHAPES[kind][0]
    c, s = np.cos(at[:, 2:]), np.sin(at[:, 2:])
    base = np.stack([flat[:, 0] * c - flat[:, 1] * s, flat[:, 0] * s + flat[:, 1] * c], -1) + at[:, None, :2]
    top = base + (base - camera[:2]) * HEIGHT / (camera[2] - HEIGHT)
    after = np.roll(base, -1, axis=1)
    along, to = after - base, camera[:2] - base
    faces = (along[..., 0] * to[..., 1] - along[..., 1] * to[..., 0] < 0).astype(float)     # does the camera see this side?
    return (np.concatenate([base, top, base], 1), np.concatenate([after, np.roll(top, -1, axis=1), top], 1),
            np.concatenate([faces, 1 - faces, np.roll(faces, 1, axis=1) - faces], 1))


class View:
    """The table round one place, seen from straight above, and quick sums over a block's outline in it."""

    def __init__(self, picture, table, middle, half):
        self.zero = np.array([middle[1] + half, middle[0] + half])      # mm: left and forward of its corner
        n = int(2 * half * SCALE)
        M = np.array([[0, -SCALE, self.zero[0] * SCALE], [-SCALE, 0, self.zero[1] * SCALE], [0, 0, 1.0]])
        self.picture = cv2.warpPerspective(picture, M @ np.linalg.inv(table.to_pixel), (n, n), borderValue=(0, 0, 0))

    def px(self, mm):
        return (self.zero - mm[..., ::-1]) * SCALE

    def split(self, colour, outlines):
        """Which pixels have the colour, and how surely each is table, 0 to 1."""
        hsv = cv2.cvtColor(self.picture, cv2.COLOR_BGR2HSV)
        mine = cv2.inRange(hsv, *(np.array(v, np.uint8) for v in COLOURS[colour]))
        mine = cv2.morphologyEx(mine, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        light = hsv[..., 2]
        table = (mine == 0) & (light > BLACK) & (hsv[..., 1] < PALE)
        usual = np.median(light[table]) if table.any() else 255
        other = ((mine == 0) & ~(table & (light < WHITE * usual))).astype(np.uint8)
        other = cv2.dilate(other, np.ones((3, 3), np.uint8))
        arm = np.zeros_like(mine)
        for outline in outlines:
            px = self.px(outline.reshape(-1, 2)).round().astype(np.int32)
            cv2.fillConvexPoly(arm, px, 1)
            cv2.polylines(arm, [px], True, 1, int(2 * GROW * SCALE) + 1)
        self.mine = mine > 0
        self.table = ((mine == 0) & (other == 0)) * np.where(arm, np.float32(MAYBE), np.float32(1))

    def spilled(self, kind, at, camera):
        """mm2 of the colour just outside the block's outline: then it's really somewhere else, or something else."""
        px = self.px(silhouette(kind, at[:2], at[2], camera).reshape(-1, 2)).round().astype(np.int32)
        rim = np.zeros(self.mine.shape, np.uint8)
        for mm, value in zip(ROUND[::-1], (1, 0)):
            cv2.polylines(rim, [px], True, value, int(2 * mm * SCALE) + 1)
        cv2.fillConvexPoly(rim, px, 0)
        return np.count_nonzero(rim & self.mine) / SCALE ** 2

    def sums(self, weights):
        """For `inside`: the weights added up from the left."""
        return np.pad(np.cumsum(weights, axis=1, dtype=np.float32), ((0, 0), (1, 0))) / SCALE ** 2

    def inside(self, sums, outline, points):
        """mm2 times weight inside each outline from `edges`, by going round it (Green's theorem)."""
        which, edge = np.nonzero(outline[2])                # about half of them
        a, b = (self.px(v[which, edge]).astype(np.float32) for v in outline[:2])
        on, way = outline[2][which, edge], b - a
        k = ((np.arange(points, dtype=np.float32) + 0.5) / points)
        n, flat = len(sums), sums.ravel()
        x = np.minimum(np.maximum(a[:, :1] + way[:, :1] * k + 0.5, 0), n - 0.01)
        y = np.minimum(np.maximum(a[:, 1:] + way[:, 1:] * k + 0.5, 0), n - 0.01).astype(np.int32)
        i = x.astype(np.int32)
        at = y * (n + 1) + i
        left = flat.take(at)
        along = (left + (flat.take(at + 1) - left) * (x - i)).sum(axis=1) / points
        return -np.bincount(which, along * way[:, 1] * on, len(outline[2]))


def grid(*sides):
    return np.stack(np.meshgrid(*sides, indexing="ij"), -1).reshape(-1, len(sides))


NEAR = grid(*[np.arange(-1, 2.0)] * 3)
CLOSE = grid(*[np.arange(-2, 3.0)] * 3)


class Follower:
    def __init__(self):
        self.arm = Arm()

    def first(self, picture, table, camera, kind, colour):
        """With all of it in view. None if there isn't one, or more than one."""
        found = [b for b in find_blocks(picture, table, (colour,)) if b.kind == kind]
        return Seen(np.array([*found[0].centre, found[0].along]), 1.0, 0.5, np.radians(1)) if len(found) == 1 else None

    def follow(self, picture, table, camera, kind, colour, last, angles, far=FAR):
        """last: x, y (mm) and turn (rad) where it was. angles: the 6 joints, rad, or None without an arm in the picture.
        far: mm it may have moved since; more when it wasn't seen for a while (40 takes three times as long)."""
        best = self.fit(picture, table, camera, kind, colour, last, angles, far)
        return best[0] if best[0].share >= LEAST and best[0].unsure <= UNSURE and best[1] >= ALIKE else None

    def fit(self, picture, table, camera, kind, colour, last, angles, far=FAR):
        """(the best place, whether it's any good or not; how much of what it sees there and just round it is right, 0 to 1)."""
        last, camera = np.asarray(last, float), np.asarray(camera, float)
        half = SHAPES[kind][0][0]
        view = View(picture, table, last, np.hypot(*half) + far + 20)
        view.split(colour, self.arm.outlines(angles, camera) if angles is not None else ())
        sums = view.sums(view.mine.astype(np.float32) - view.table)
        moves = np.array([MOVES[0], MOVES[0], MOVES[1]]) * max(1.0, far / FAR)

        def score(at, points):
            return view.inside(sums, edges(kind, at, camera), points) / DOUBT - (((at - last) / moves) ** 2).sum(axis=1) / 2

        most = np.pi / 2 if kind == "bar" and far > FAR else np.pi / 4
        side, turns = np.arange(-far, far + 0.1, STEP), np.arange(-most + TURN / 4, most, TURN)
        at = last + grid(side, side, turns)
        at = at[np.argsort(-score(at, 8))[:6]]
        for size in (0.5, 0.25, 0.125, 0.0625):
            tries = (at[:, None] + NEAR * (STEP * size, STEP * size, TURN * size)).reshape(-1, 3)
            found = score(tries, 12 if size > 0.1 else 24).reshape(-1, len(NEAR))
            at = tries.reshape(-1, len(NEAR), 3)[np.arange(len(at)), found.argmax(axis=1)]
            keep = np.argsort(-found.max(axis=1))[:6 if size > 0.25 else 2]
            at = at[keep]
        # All the places round it, each by how likely it is
        around, sizes = [], []
        for size in (0.7, 2.5):
            tries = at[0] + CLOSE * (size, size, np.radians(1.5) * size)
            w = score(tries, 12)
            w = np.exp(w - w.max())
            around.append(w @ tries / w.sum())
            sizes.append(np.sqrt(w @ (tries - around[-1]) ** 2 / w.sum()))
        wide = int(np.hypot(*sizes[0][:2]) > 1.0)       # the small grid is cut off then
        middle, off = around[wide], sizes[wide]
        outline = edges(kind, middle[None], camera)
        mine, bare, whole = (float(view.inside(view.sums(v), outline, 48)[0]) for v in (view.mine, view.table, np.ones(view.mine.shape)))
        return Seen(middle, mine / whole, float(np.hypot(*off[:2])), float(off[2])), mine / max(mine + bare + view.spilled(kind, middle, camera), 1e-6)
