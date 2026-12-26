"""Find the green creeper on the table, and the narrow place where the gripper should take it.

It lies on its back: 85 x 35 x 35 mm, wide at the head and the feet and narrow between them. The
table is grey, so colour alone finds it. Everything is worked out on the picture turned into a
straight-down view of the table in the arm's millimetres.

An object sticks up towards the camera, so in that view it's pushed away from the spot under the
camera. `lower` undoes that for a given height. It needs the camera's position, which comes from the
markers and an assumed lens (FOCAL). Guessing the lens 15 % wrong moved the grip by about 1 mm on real
pictures, because the camera's height and sideways position shift together.
"""

from dataclasses import dataclass

import cv2
import numpy as np

GREEN = ((35, 120, 50), (85, 255, 255))     # hue, saturation, value. The table's saturation stays under 80
AREA = ((-20, 330), (-240, 260))            # mm: where to look, forward and left, from the arm's base
SCALE = 2                                   # straight-down view: pixels per mm
SMALLEST = 600                              # mm2: anything smaller isn't it
HEIGHT = 35.0                               # mm: how far the creeper sticks up, by ruler
FOCAL = 0.75                                # lens focal length over the picture's long side: a phone's 1x lens
STEP = 2.0                                  # mm: slices along its length
WINDOW = 10.0                               # mm: the grip place is the narrowest stretch this long
NARROW = 7.0                                # mm: up to this much wider still counts as the narrow place
END = 0.2                                   # leave out this much of each end: a tip narrows but can't be gripped


@dataclass
class Found:
    centre: np.ndarray      # mm in the arm's frame: x forward, y left
    grip: np.ndarray        # mm: middle of the narrow place
    along: float            # rad: which way its head points, from forward towards left
    width: float            # mm: across the narrow place
    room: float             # mm: how long the narrow place is, for the fingers to fit in
    length: float           # mm: end to end
    outline: np.ndarray     # its outline as seen, on the table plane, mm


def camera_position(table, shape):
    """The camera in the arm's frame, mm (x, y, height), from how it sees the table."""
    h, w = shape[:2]
    f = FOCAL * max(h, w)
    B = np.linalg.inv(np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]])) @ table.to_pixel
    B *= 2 / (np.linalg.norm(B[:, 0]) + np.linalg.norm(B[:, 1]))
    if B[2, 2] < 0:             # the table is in front of the camera, not behind it
        B = -B
    U, _, V = np.linalg.svd(np.column_stack([B[:, 0], B[:, 1], np.cross(B[:, 0], B[:, 1])]))
    return -(U @ V).T @ B[:, 2]


def lower(points, height, camera):
    """Where points seen on the table plane really are, if they're `height` mm above it."""
    points = np.asarray(points, float)
    return points + (camera[:2] - points) * height / camera[2]


def lifted(points, height, camera):
    """The other way round: where points `height` mm up are seen on the table plane."""
    points = np.asarray(points, float)
    return points + (points - camera[:2]) * height / (camera[2] - height)


def straight_down(picture, table):
    """(the AREA seen from straight above, matrix from arm mm to its pixels). Forward is up, left is left."""
    (x0, x1), (y0, y1) = AREA
    M = np.array([[0, -SCALE, y1 * SCALE], [-SCALE, 0, x1 * SCALE], [0, 0, 1.0]])
    size = (y1 - y0) * SCALE, (x1 - x0) * SCALE
    return cv2.warpPerspective(picture, M @ np.linalg.inv(table.to_pixel), size), M


def find(picture, table, height=HEIGHT):
    """The creeper, or None. `picture` is the camera's, `table` is from MarkerFinder.fit."""
    view, M = straight_down(picture, table)
    mask = cv2.inRange(cv2.cvtColor(view, cv2.COLOR_BGR2HSV), *(np.array(v, np.uint8) for v in GREEN))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    outlines, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not outlines:
        return None
    biggest = max(outlines, key=cv2.contourArea)
    if cv2.contourArea(biggest) < SMALLEST * SCALE ** 2:
        return None
    blob = np.zeros_like(mask)
    cv2.drawContours(blob, [biggest], -1, 255, -1)
    v, u = np.nonzero(blob)
    if u.min() == 0 or v.min() == 0 or u.max() == blob.shape[1] - 1 or v.max() == blob.shape[0] - 1:
        return None             # cut off by the edge of the area: its shape can't be trusted

    def to_mm(px):
        return (np.column_stack([px, np.ones(len(px))]) @ np.linalg.inv(M).T)[:, :2]

    # Its outline runs from its base on the near side to its top on the far side: half height on average
    camera = camera_position(table, picture.shape)
    p = lower(to_mm(np.column_stack([u, v])), height / 2, camera)
    box = cv2.minAreaRect(p.astype(np.float32))
    corners = cv2.boxPoints(box)
    sides = corners[1] - corners[0], corners[2] - corners[1]
    axis = max(sides, key=np.linalg.norm).astype(float)
    axis /= np.linalg.norm(axis)
    if axis[0] < 0:
        axis = -axis
    across = np.array([-axis[1], axis[0]])
    middle = np.array(box[0], float)
    a, b = (p - middle) @ axis, (p - middle) @ across
    length = float(np.ptp(a))
    edges = np.arange(a.min(), a.max(), STEP)
    slices = [b[(a >= e) & (a < e + STEP)] for e in edges]
    widths = np.array([np.ptp(s) + 1 / SCALE if len(s) else 0 for s in slices])
    n = int(round(WINDOW / STEP))
    starts = [k for k in range(len(edges) - n + 1)
              if edges[k] >= a.min() + END * length and edges[k + n - 1] + STEP <= a.max() - END * length]
    if not starts:
        return None
    k = min(starts, key=lambda k: widths[k:k + n].mean())
    # The gripper goes in the middle of the whole narrow stretch, clear of the wide parts at both ends
    limit, first, last = widths[k:k + n].mean() + NARROW, k, k + n - 1
    while first > 0 and widths[first - 1] <= limit:
        first -= 1
    while last < len(edges) - 1 and widths[last + 1] <= limit:
        last += 1
    held = np.concatenate(slices[first:last + 1])
    grip = middle + axis * (edges[first] + edges[last] + STEP) / 2 + across * (held.min() + held.max()) / 2
    if edges[first] - a.min() > a.max() - edges[last] - STEP:       # the head is the longer side of the neck
        axis = -axis
    return Found(p.mean(axis=0), grip, float(np.arctan2(axis[1], axis[0])), float(np.median(widths[first:last + 1])),
                 (last + 1 - first) * STEP, length, to_mm(biggest.reshape(-1, 2)))
