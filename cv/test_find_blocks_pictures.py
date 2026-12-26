"""Made-up pictures of blocks on the table, for test_find_blocks.py and test_sort_blocks.py."""

import cv2
import numpy as np

from find_blocks import SOLIDS, placed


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
    for kind, at, turn, *colour in things:
        side, lit = ((20, 85, 190), (30, 120, 245)) if colour == ["orange"] else ((30, 130, 60), (40, 210, 95))
        points = SOLIDS[kind]
        flat = placed(points[:, :2], np.array(at, float), np.radians(turn))
        px = np.column_stack([flat, points[:, 2], np.ones(len(flat))]) @ P.T
        px = px[:, :2] / px[:, 2:]
        top = px[points[:, 2] > points[:, 2].max() - (4 if kind == "lying cylinder" else 1)]
        cv2.fillConvexPoly(img, cv2.convexHull(px.round().astype(np.int32)), side)
        cv2.fillConvexPoly(img, cv2.convexHull(top.round().astype(np.int32)), lit)
    img = cv2.GaussianBlur(img, (0, 0), 1.0).astype(float) + np.random.default_rng(3).normal(0, 4, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)
